#!/usr/bin/env python3
"""Freeze and validate the C++ six-joint observed-state response set."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET
import yaml


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('calibrate', 'validate'))
    parser.add_argument('--root', type=Path, required=True)
    args = parser.parse_args()
    root = args.root.resolve()
    output = root/('joint_calibration' if args.operation == 'calibrate' else 'joint_holdout')
    output.mkdir(exist_ok=False)
    ws = Path(__file__).resolve().parents[2]
    exe = ws/'install/risk_mm_runtime/lib/risk_mm_runtime/joint_response_identification'
    begin = time.monotonic()
    report = {'status': 'failed', 'operation': args.operation, 'whole_body_confirmed': False,
              'automatic_switch_permission': False, 'continuous_safety_claim': False,
              'scope': 'six-joint observed q/v/reported-effort empirical closure in constant H; not exact PID internal state'}
    try:
        protocol = json.loads((root/'protocol.json').read_text())
        assert protocol['joint_response_scope'] == 'joint_qv_effort_constant_stow_2ms'
        assert protocol['joint_parameter_prior'] == [-32., 32.]
        assert protocol['joint_bias_prior'] == [-1., 1.]
        assert protocol['joint_physical_noise_floor'] == 1e-5
        assert sha(exe) == protocol['joint_identifier_sha256'], 'joint identifier changed before acquisition'
        assert sha(ws/'install/risk_mm_runtime/lib/risk_mm_runtime/memory_identification') == protocol['baseline_identifier_sha256'], 'baseline identifier changed'
        for name, expected in protocol['validation_scripts_sha256'].items():
            assert sha(ws/'scripts/validation'/name) == expected, 'validator changed: '+name
        for name, expected in protocol['joint_source_sha256'].items():
            assert sha(ws/name) == expected, 'joint model source changed: '+name
        base = root/('calibration' if args.operation == 'calibrate' else 'holdout')
        base_file = base/'validation.json'
        base_report = json.loads(base_file.read_text())
        assert base_report['status'] in ('calibrated_empirical', 'passed_empirical_outer_coverage'), 'base acquisition audit did not pass'
        report['base_validation_sha256'] = sha(base_file)
        report['protocol_sha256'] = sha(root/'protocol.json')
        report['runtime_executables_sha256'] = base_report['runtime_executables_sha256']
        for name, expected in report['runtime_executables_sha256'].items():
            assert sha(ws/name) == expected, 'runtime executable changed after acquisition: '+name
        for key in ('loaded_configuration_sha256', 'rmw_implementation', 'transport_profile', 'disturbance_plugin'):
            report[key] = base_report[key]
        report['identifier_sha256'] = sha(exe)
        report['wrapper_sha256'] = sha(Path(__file__))
        report['joint_source_sha256'] = protocol['joint_source_sha256']
        report['session_report_dir'] = base_report['session_report_dir']
        stage = 'calibrate_hold' if args.operation == 'calibrate' else 'validate_hold'
        acquisition = json.loads((root/(stage+'_acquisition.json')).read_text())
        expected_libraries = {str(Path(name).resolve()): value for name, value in protocol['plant_library_sha256'].items()}
        assert acquisition['plant_library_identity']['observed_libraries'] == expected_libraries, 'actual plant libraries differ'
        for name, expected in protocol['plant_library_sha256'].items():
            assert sha(Path(name)) == expected, 'plant library file changed: '+name
        for name, expected in protocol['plant_package_manifest_sha256'].items():
            assert sha(Path(name)) == expected, 'plant package changed: '+name
        report['plant_library_sha256'] = expected_libraries
        report['plant_package_manifest_sha256'] = protocol['plant_package_manifest_sha256']
        source_manifest = base/'input_manifest.yaml'
        manifest = yaml.safe_load(source_manifest.read_text())
        report['base_input_manifest_sha256'] = sha(source_manifest)
        urdf = Path(report['session_report_dir'])/'inputs/rangermini_description/urdf/rangermini_xarm6.urdf'
        tree = ET.parse(urdf)
        limits = [tree.find(f"joint[@name='xarm6_joint{j}']/limit").attrib for j in range(1,7)]
        manifest.update(scope=protocol['joint_response_scope'],
                        scales=[protocol['position_half_width_rad']]*6+
                        [float(l['velocity']) for l in limits]+[float(l['effort']) for l in limits])
        report['urdf_sha256'] = sha(urdf)
        report['source_files_sha256'] = base_report['source_files_sha256']
        manifest_file = output/'input_manifest.yaml'
        manifest_file.write_text(yaml.safe_dump(manifest, sort_keys=False))
        report['input_manifest_sha256'] = sha(manifest_file)
        destination = output/'response_model.yaml'
        if args.operation == 'calibrate':
            command = [exe, '--calibrate', manifest_file, destination]
        else:
            calibration = json.loads((root/'joint_calibration/validation.json').read_text())
            frozen = root/'joint_calibration/response_model.yaml'
            assert calibration['status'] == 'calibrated_empirical_joint_state'
            assert sha(frozen) == calibration['model_sha256'], 'frozen joint model changed'
            for key in ('protocol_sha256', 'runtime_executables_sha256', 'loaded_configuration_sha256',
                        'rmw_implementation', 'transport_profile', 'disturbance_plugin',
                        'identifier_sha256', 'wrapper_sha256', 'joint_source_sha256', 'urdf_sha256',
                        'plant_library_sha256', 'plant_package_manifest_sha256'):
                assert report[key] == calibration[key], 'joint model identity differs: '+key
            session = json.loads((root/'validate_hold_session.json').read_text())
            assert session['acquisition_started_wall_s'] > calibration['frozen_wall_s'], 'holdout acquisition predates joint model freeze'
            assert report['session_report_dir'] != calibration['session_report_dir']
            report['frozen_model_sha256'] = sha(frozen)
            command = [exe, '--validate', frozen, manifest_file, destination]
        result = subprocess.run([str(v) for v in command], capture_output=True, text=True, timeout=180)
        (output/'actual.log').write_text(result.stdout+result.stderr)
        report['exit_code'] = result.returncode
        assert result.returncode in (0,2), result.stderr or result.stdout
        data = yaml.safe_load(destination.read_text())
        report['status'] = data['status']
        report['accepted_pairs'] = data['training' if args.operation == 'calibrate' else 'holdout']['accepted_pairs']
        report['dimensions'] = data['dimensions']
        report['model_sha256'] = sha(destination)
        report['frozen_wall_s'] = time.time()
        for key in ('point_covered_coordinates', 'outer_covered_coordinates', 'online_outer_set_not_rejected',
                    'nominal_spectral_radius_diagnostic', 'maximum_point_error_over_epsilon'):
            if key in data:
                report[key] = data[key]
        for name, expected in report['source_files_sha256'].items():
            assert sha(Path(name)) == expected, 'raw evidence changed: '+name
    except Exception as error:
        report['status'] = 'failed'
        report['reason'] = str(error)
    report['wall_s'] = time.monotonic()-begin
    (output/'validation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in
                     ('source_files_sha256','runtime_executables_sha256','loaded_configuration_sha256')}, indent=2))
    return 0 if report['status'] in ('calibrated_empirical_joint_state','passed_empirical_joint_state_outer_coverage') else 2 if report['status'] == 'joint_state_model_mismatch' else 1


if __name__ == '__main__':
    raise SystemExit(main())
