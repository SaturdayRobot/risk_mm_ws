#!/usr/bin/env python3
"""Audit actual finite retract/hold feedback and explicit simulation pose steps."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, required=True)
    parser.add_argument('--report-dir', type=Path, required=True)
    args = parser.parse_args()
    args.report_dir.mkdir(parents=True, exist_ok=False)
    report = {'status': 'failed', 'whole_body_confirmed': False,
              'online_switching_integrated': False, 'continuous_safety_claim': False,
              'scope': 'finite actual R/H feedback with simulation pose-step disturbances; no physical disturbance bound',
              'trials': []}
    try:
        session = json.loads(args.session.read_text())
        folder = Path(session['report_dir'])
        log = folder/'actuator_response.jsonl'
        raw = log.read_bytes()
        assert raw.endswith(b'\n'), 'response log has partial final row'
        rows = [json.loads(line) for line in raw.splitlines()]
        report['log_sha256'] = hashlib.sha256(raw).hexdigest()
        report['code_identity_sha256'] = hashlib.sha256((folder/'inputs/code_identity.json').read_bytes()).hexdigest()
        report['session'] = str(args.session.resolve())
        signs = set()
        for path in sorted(folder.glob('arm_first_validation_*.json')):
            validation = json.loads(path.read_text())
            jump = validation.get('base_pose_jump')
            if not jump:
                continue
            assert validation['status'] == 'passed' and validation['execution_completed'], str(path)
            assert jump['service_success']
            owner = validation['plan_id']
            execution_path = folder/'arm_first'/owner/'execution.yaml'
            execution = yaml.safe_load(execution_path.read_text())
            assert execution['execution_completed'] and execution['success']
            events = execution['phase_events']
            begin = next(e['ros_s'] for e in events if e['phase'] == 'RETRACTING')
            end = next(e['ros_s'] for e in events if e['phase'] == 'TRANSIT_ALIGNING')
            hold = next(e['ros_s'] for e in events if e['phase'] == 'STOW_HOLD')
            assert end-hold >= .2-1e-8
            reference = validation['initial_state'][:3]
            values = []
            for line, row in enumerate(rows, 1):
                if not row.get('valid') or row['owner_plan'] != owner or not begin <= row['ros_s'] < end:
                    continue
                state = row['measured_state']
                dx, dy = reference[0]-state[0], reference[1]-state[1]
                c, s = math.cos(state[2]), math.sin(state[2])
                values.append({'line': line, 'ros_s': row['ros_s'],
                    'longitudinal_error': c*dx+s*dy, 'lateral_error': -s*dx+c*dy,
                    'xy_error': math.hypot(dx, dy),
                    'yaw_error': math.remainder(reference[2]-state[2], 2*math.pi),
                    'velocity_reference': row['base_velocity_reference'],
                    'yaw_rate_reference': row['base_yaw_rate_reference'],
                    'wheel_reference_max': max(abs(v) for v in row['applied_wheel_velocity'])})
            assert len(values) >= 10, 'insufficient R/H feedback observations'
            assert max(v['xy_error'] for v in values) <= .025, 'base drift gate exceeded'
            assert max(abs(v['yaw_error']) for v in values) <= .03, 'heading drift gate exceeded'
            assert max(v['wheel_reference_max'] for v in values) <= 10.+1e-9
            after = [v for v in values if v['ros_s'] >= jump['status_ros_s_before']]
            peak_position = max(after, key=lambda v: abs(v['longitudinal_error']))
            peak_heading = max(after, key=lambda v: abs(v['yaw_error']))
            final = values[-1]
            assert abs(peak_position['longitudinal_error']) >= .6*abs(jump['requested_longitudinal_m']), 'position disturbance not observed'
            assert abs(peak_heading['yaw_error']) >= .6*abs(jump['requested_yaw_rad']), 'heading disturbance not observed'
            assert abs(final['longitudinal_error']) < .9*abs(peak_position['longitudinal_error']), 'longitudinal error did not decrease before transit'
            assert abs(final['yaw_error']) < .9*abs(peak_heading['yaw_error']), 'heading error did not decrease before transit'
            position_correction = [v for v in after if v['ros_s'] >= peak_position['ros_s']]
            heading_correction = [v for v in after if v['ros_s'] >= peak_heading['ros_s']]
            assert sum(v['velocity_reference']*v['longitudinal_error'] for v in position_correction) > 0, 'position feedback sign incorrect'
            assert sum(v['yaw_rate_reference']*v['yaw_error'] for v in heading_correction) > 0, 'heading feedback sign incorrect'
            assert max(abs(v['velocity_reference']) for v in after) > .005, 'no longitudinal correction'
            assert max(abs(v['yaw_rate_reference']) for v in after) > .002, 'no heading correction'
            signs.add(1 if jump['requested_longitudinal_m'] > 0 else -1)
            report['trials'].append({'plan_id': owner, 'execution_report_sha256': hashlib.sha256(execution_path.read_bytes()).hexdigest(),
                'validation_report': str(path), 'samples': len(values), 'phase_start_ros_s': begin,
                'transit_start_ros_s': end, 'hold_confirmation_ros_s': end-hold,
                'max_base_error_m': max(v['xy_error'] for v in values),
                'max_yaw_error_rad': max(abs(v['yaw_error']) for v in values),
                'peak_position_sample': peak_position, 'peak_heading_sample': peak_heading,
                'final_RH_sample': final,
                'position_error_ratio': abs(final['longitudinal_error']/peak_position['longitudinal_error']),
                'yaw_error_ratio': abs(final['yaw_error']/peak_heading['yaw_error'])})
        assert signs == {-1, 1}, 'both signed pose steps must complete'
        report['status'] = 'passed_finite_feedback_trials'
    except Exception as error:
        report['reason'] = str(error)
    (args.report_dir/'validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'trials'}, ensure_ascii=False, indent=2))
    return 0 if report['status'] == 'passed_finite_feedback_trials' else 1


if __name__ == '__main__':
    raise SystemExit(main())
