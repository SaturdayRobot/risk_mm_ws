#!/usr/bin/env python3
"""Audit signed hold-torque trials and raw feedback, without a motion interface."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import yaml


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--stage', choices=('control','calibrate_hold','validate_hold'), default='control')
    p.add_argument('--report-dir', type=Path, required=True)
    args = p.parse_args()
    args.report_dir.mkdir(parents=True, exist_ok=False)
    report = {'status': 'failed', 'whole_body_confirmed': False,
              'automatic_switch_permission': False, 'trials': [],
              'scope': 'finite observed recovery; not parameter identification or a disturbance bound'}
    try:
        root = args.root
        protocol = json.loads((root/'protocol.json').read_text())
        acquisition_file = root/(args.stage+'_acquisition.json')
        acquisition = json.loads(acquisition_file.read_text())
        session = json.loads((root/(args.stage+'_session.json')).read_text())
        folder = Path(session['report_dir'])
        assert json.loads((folder/'session.json').read_text())['status'] == 'stopped'
        assert acquisition.get('stop_returncode') == 0
        assert acquisition['protocol_sha256'] == sha(root/'protocol.json')
        assert session['disturbance_plugin']['sha256'] == protocol['force_system_plugin_sha256']
        report['source_acquisition_sha256'] = sha(acquisition_file)
        report['protocol_sha256'] = sha(root/'protocol.json')
        report['session_report_dir'] = str(folder)
        log = folder/'actuator_response.jsonl'
        raw = log.read_bytes()
        assert raw.endswith(b'\n'), 'partial response log'
        records = [json.loads(line) for line in raw.splitlines()]
        report['response_log_sha256'] = sha(log)
        for step in acquisition['steps']:
            trial_report = root/f'{args.stage}_{step["trial"]}_{step["name"]}.log'
            trial = json.loads(trial_report.read_text())
            if 'hold_torque' not in trial:
                continue
            pulse = trial['hold_torque']
            owner = trial['plan_id']
            entry = {'owner': owner, 'trial_status': trial['status'],
                     'trial_report_sha256': sha(trial_report), 'pulse': pulse}
            report['trials'].append(entry)
            assert trial['status'] == 'passed', trial.get('reason')
            execution_file = folder/'arm_first'/owner/'execution.yaml'
            execution = yaml.safe_load(execution_file.read_text())
            entry['execution_report_sha256'] = sha(execution_file)
            assert execution['execution_completed'] and execution['success']
            events = execution['phase_events']
            begin = next(e['ros_s'] for e in events if e['phase'] == 'STOW_HOLD')
            end = next(e['ros_s'] for e in events if e['phase'] == 'TRANSIT_ALIGNING')
            assert begin <= pulse['start_ros_s'] < pulse['unforced_recovery_after_ros_s'] <= end
            hold = [r for r in records if r.get('valid') and r['owner_plan'] == owner
                    and begin <= r['ros_s'] < end]
            before = [r for r in hold if r['ros_s'] < pulse['start_ros_s']]
            recovery = [r for r in hold if r['ros_s'] > pulse['unforced_recovery_after_ros_s']]
            assert before and len(recovery) >= 3, 'insufficient baseline or unforced recovery samples'
            joint = int(pulse['link'].removeprefix('rangermini::xarm6_link'))-1
            baseline = before[-1]['measured_state'][3+joint]
            active_and_recovery = [r for r in hold if r['ros_s'] >= pulse['start_ros_s']]
            peak = max(active_and_recovery, key=lambda r: abs(r['measured_state'][3+joint]-baseline))
            excursion = abs(peak['measured_state'][3+joint]-baseline)
            final = abs(recovery[-1]['measured_state'][3+joint]-baseline)
            stow = yaml.safe_load((folder/'inputs/mm_bringup/config/robot.yaml').read_text())['stow']
            maximum_input_error = max(abs(r['applied_arm'][i]-stow[i]) for r in hold for i in range(6))
            assert max(abs(r['requested_arm'][i]-stow[i]) for r in hold for i in range(6))<1e-9, 'requested hold arm input was not stow'
            settled = next((r['ros_s'] for r in hold if max(abs(r['applied_arm'][i]-stow[i]) for i in range(6))<1e-9),None)
            assert settled is not None and settled+.008<=pulse['start_ros_s'], 'input history did not settle before external torque'
            assert all(max(abs(r['applied_arm'][i]-stow[i]) for i in range(6))<1e-9 for r in hold if r['ros_s']>=settled), 'settled input changed during hold'
            entry.update(baseline_samples=len(before), unforced_recovery_samples=len(recovery),
                         hold_duration_ros_s=end-begin, maximum_stow_input_error_rad=maximum_input_error,
                         input_settled_ros_s=settled,
                         observed_peak_excursion_rad=excursion, peak_ros_s=peak['ros_s'],
                         final_excursion_rad=final, final_ros_s=recovery[-1]['ros_s'],
                         observed_recovery=excursion > .0005 and final < .7*excursion)
            trace = Path(trial['hold_joint_trace'])
            entry['raw_joint_trace_sha256'] = sha(trace)
            joint_rows = [json.loads(line) for line in trace.read_text().splitlines()]
            joint_rows = [r for r in joint_rows if begin <= r['stamp_ros_s'] < end]
            errors, intervals, observed_delta, integrated_delta, sign_conflicts = [], [], 0., 0., 0
            for a, b in zip(joint_rows, joint_rows[1:]):
                dt = b['stamp_ros_s']-a['stamp_ros_s']
                if not 0 < dt <= .004001:
                    continue
                name = f'xarm6_joint{joint+1}'
                i, j = a['names'].index(name), b['names'].index(name)
                delta = b['position'][j]-a['position'][i]
                average = (a['velocity'][i]+b['velocity'][j])/2
                expected = dt*average
                errors.append(delta-expected)
                intervals.append(dt)
                observed_delta += delta
                integrated_delta += expected
                sign_conflicts += delta/dt*average < 0 and min(abs(delta/dt), abs(average)) > .01
            assert errors, 'no adjacent raw joint samples'
            entry['position_velocity_audit'] = {
                'raw_pairs': len(errors), 'minimum_dt_s': min(intervals), 'maximum_dt_s': max(intervals),
                'maximum_trapezoid_increment_residual_rad': max(map(abs, errors)),
                'rms_trapezoid_increment_residual_rad': math.sqrt(sum(e*e for e in errors)/len(errors)),
                'observed_position_increment_sum_rad': observed_delta,
                'trapezoid_velocity_integral_rad': integrated_delta,
                'opposite_sign_pairs_above_01_rad_s': int(sign_conflicts),
                'interpretation': 'sample consistency diagnostic; trapezoidal quadrature is not an exact acceleration model'}
        assert acquisition['status'] == 'passed', acquisition.get('reason')
        expected_steps = protocol['steps'] if args.stage=='control' else protocol[args.stage+'_steps']
        assert len(acquisition['steps']) == len(expected_steps), 'acquisition incomplete'
        assert report['trials'], 'no torque trials'
        report['observed_recovery_trials'] = sum(t['observed_recovery'] for t in report['trials'])
        report['status'] = 'audit_completed'
    except Exception as error:
        report['reason'] = str(error)
    (args.report_dir/'validation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    return 0 if report['status'] == 'audit_completed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
