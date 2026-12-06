#!/usr/bin/env python3
"""Freeze calibration before collecting an independent response validation run."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time
import yaml


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('calibrate', 'validate'))
    parser.add_argument('--session', type=Path, required=True)
    parser.add_argument('--owners', required=True)
    parser.add_argument('--protocol', type=Path, required=True)
    parser.add_argument('--calibration', type=Path)
    parser.add_argument('--report-dir', type=Path, required=True)
    parser.add_argument('--scope', choices=('all', 'fixed_base', 'phase_hold'), default='all')
    args = parser.parse_args()
    ws = Path(__file__).resolve().parents[2]
    exe = ws/'install/risk_mm_runtime/lib/risk_mm_runtime/memory_identification'
    args.report_dir.mkdir(parents=True, exist_ok=False)
    report = {'status': 'failed', 'operation': args.operation,
              'whole_body_confirmed': False, 'automatic_switch_permission': False}
    started = time.monotonic()
    try:
        protocol = json.loads(args.protocol.read_text())
        report['protocol_file'] = str(args.protocol.resolve())
        report['protocol_sha256'] = sha(args.protocol)
        report['validation_script_sha256'] = sha(Path(__file__).resolve())
        report['executable_sha256'] = sha(exe)
        session = json.loads(args.session.read_text())
        assert session['record_response'], 'response recording missing'
        if 'rmw_implementation' in protocol:
            assert session.get('rmw_implementation') == protocol['rmw_implementation'], 'RMW differs from frozen protocol'
        identity = json.loads(Path(session['code_identity_file']).read_text())
        report['runtime_executables_sha256'] = identity['installed_executables']
        report['rmw_implementation'] = session.get('rmw_implementation', 'unrecorded')
        report['transport_profile'] = session.get('transport_profile', {})
        if 'transport_profile_sha256' in protocol:
            assert report['transport_profile'].get('sha256') == protocol['transport_profile_sha256'], 'transport profile differs from frozen protocol'
        folder = Path(session['report_dir'])
        log = folder/'actuator_response.jsonl'
        report['session'] = str(args.session.resolve())
        report['session_report_dir'] = str(folder)
        report['owners'] = args.owners
        report['scope'] = args.scope
        report['execution_sources_sha256'] = {}
        expected = protocol[args.operation+'_owners']
        assert args.owners.split(',') == expected, 'owners differ from frozen protocol'
        assert protocol['scope'] == args.scope
        for owner in expected:
            locations = [folder/kind/owner/'execution.yaml' for kind in ('coupled', 'arm_first')]
            actual = [p for p in locations if p.exists()]
            assert len(actual) == 1, 'ambiguous execution owner: '+owner
            data = yaml.safe_load(actual[0].read_text())
            assert data.get('execution_completed') and data.get('success'), 'execution incomplete: '+owner
            report['execution_sources_sha256'][str(actual[0])] = sha(actual[0])
        # The caller stops the owned acquisition session before fitting; a
        # changing or partial log is rejected instead of silently truncated.
        raw = log.read_bytes()
        assert raw.endswith(b'\n'), 'response log has an incomplete final row'
        if 'declared_arm_domain' in protocol:
            assert args.scope in ('fixed_base', 'phase_hold'), 'local domain requires phase scoping'
            domain = protocol['declared_arm_domain']
            stow = yaml.safe_load((folder/'inputs/mm_bringup/config/robot.yaml').read_text())['stow']
            events = {owner: yaml.safe_load((folder/'arm_first'/owner/'execution.yaml').read_text())['phase_events']
                      for owner in expected}
            base_references = {owner: yaml.safe_load((folder/'arm_first'/owner/'planning.yaml').read_text())['retract']['start'][:3]
                               for owner in expected} if 'declared_base_domain' in protocol else {}
            rows = [json.loads(line) for line in raw.splitlines()]
            selected = [r for r in rows if r.get('valid') and r['owner_plan'] in expected]
            checked = 0
            for i in range(3, len(selected)-1):
                window = selected[i-3:i+2]
                if len({r['owner_plan'] for r in window}) != 1:
                    continue
                phase = lambda r: [e['phase'] for e in events[r['owner_plan']]
                                   if e['ros_s'] <= r['ros_s']][-1]
                if any(phase(r) not in ('RETRACTING', 'STOW_HOLD') for r in window[-2:]):
                    continue
                if any(abs(b['ros_s']-a['ros_s']-.02) >= .002 or
                       abs(b['joint_stamp_ros_s']-a['joint_stamp_ros_s']-.02) >= .002 or
                       not -1e-8 <= a['ros_s']-a['joint_stamp_ros_s'] <= .04
                       for a, b in zip(window, window[1:])):
                    continue
                for r in window[-3:]:
                    assert max(abs(y-q) for y, q in zip(r['measured_state'][3:], stow)) <= domain['position_halfwidth_rad'], 'measured arm outside declared local domain'
                    if base_references:
                        import math
                        reference = base_references[r['owner_plan']]
                        base = r['measured_state'][:3]
                        limits = protocol['declared_base_domain']
                        assert math.dist(base[:2], reference[:2]) <= limits['position_radius_m'], 'base position outside declared domain'
                        assert abs(math.remainder(base[2]-reference[2], 2*math.pi)) <= limits['yaw_halfwidth_rad'], 'base heading outside declared domain'
                        _, _, z, qx, qy, qz, qw = r['truth_pose_xyzw']
                        roll = math.atan2(2*(qw*qx+qy*qz), 1-2*(qx*qx+qy*qy))
                        pitch = math.asin(max(-1., min(1., 2*(qw*qy-qz*qx))))
                        assert abs(z) <= limits['base_z_abs_max_m'], 'base height outside declared domain'
                        assert max(abs(roll), abs(pitch)) <= limits['roll_pitch_abs_max_rad'], 'base tilt outside declared domain'
                for r in window[:-1]:
                    assert max(abs(u-q) for u, q in zip(r['applied_arm'], stow)) <= domain['command_history_halfwidth_rad'], 'command history outside local domain'
                assert max(abs(y-x) for y, x in zip(window[-2]['measured_state'][3:], window[-3]['measured_state'][3:])) <= domain['increment_abs_max_rad'], 'motion memory outside local domain'
                checked += 1
            report['domain_checked_pairs'] = checked
            assert checked >= 30, 'insufficient local samples'
            report['declared_arm_domain'] = domain
            if base_references:
                report['declared_base_domain'] = protocol['declared_base_domain']
        report['log'] = str(log)
        report['log_sha256'] = hashlib.sha256(raw).hexdigest()
        check = subprocess.run([str(exe), '--self-test'], capture_output=True, text=True, timeout=30)
        (args.report_dir/'self_test.log').write_text(check.stdout+check.stderr)
        assert check.returncode == 0, check.stderr
        report['self_test'] = json.loads(check.stdout)
        output = args.report_dir/'response_model.yaml'
        if args.operation == 'calibrate':
            command = [exe, '--calibrate', log, args.owners, output, args.scope,
                       protocol.get('identification_protocol', 'frozen_v1')]
        else:
            assert args.calibration, '--calibration is required for validation'
            source = json.loads((args.calibration/'validation.json').read_text())
            model = args.calibration/'response_model.yaml'
            assert source['status'] == 'calibrated_empirical'
            assert source['model_sha256'] == sha(model), 'frozen model changed'
            assert source['protocol_sha256'] == report['protocol_sha256'], 'protocol changed'
            assert source['executable_sha256'] == report['executable_sha256'], 'identifier changed'
            assert source['validation_script_sha256'] == report['validation_script_sha256'], 'validation script changed'
            assert source['runtime_executables_sha256'] == report['runtime_executables_sha256'], 'runtime executables changed'
            assert source['rmw_implementation'] == report['rmw_implementation'], 'RMW changed'
            assert source['transport_profile'] == report['transport_profile'], 'transport profile changed'
            assert source['session_report_dir'] != str(folder), 'requires a newly launched holdout session'
            assert float(session['acquisition_started_wall_s']) > float(source['frozen_wall_s']), 'holdout began before model freeze'
            command = [exe, '--validate', model, log, args.owners, output]
            report['frozen_model_sha256'] = sha(model)
        result = subprocess.run([str(v) for v in command], capture_output=True, text=True, timeout=120)
        (args.report_dir/'actual.log').write_text(result.stdout+result.stderr)
        report['exit_code'] = result.returncode
        assert result.returncode in (0, 2), result.stderr
        fitted = yaml.safe_load(output.read_text())
        report['status'] = fitted['status']
        report['model_sha256'] = sha(output)
        report['model_report'] = str(output)
        report['frozen_wall_s'] = time.time()
        assert sha(log) == report['log_sha256'], 'response log changed while fitting'
        for key in ('frozen_box_covered_channels', 'frozen_point_covered_channels',
                    'feedback_not_rejected_channels'):
            if key in fitted:
                report[key] = fitted[key]
    except Exception as error:
        report['status'] = 'failed'
        report['reason'] = str(error)
    report['wall_s'] = time.monotonic()-started
    (args.report_dir/'validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report['status'] in ('calibrated_empirical', 'passed_empirical_outer_coverage') else 2 if report['status'] == 'model_mismatch_detected' else 1


if __name__ == '__main__':
    raise SystemExit(main())
