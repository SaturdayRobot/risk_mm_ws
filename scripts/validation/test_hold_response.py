#!/usr/bin/env python3
"""Freeze and independently validate the C++ constant-stow 2ms response model."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time

import yaml


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('calibrate','validate'))
    parser.add_argument('--root', type=Path, required=True)
    args = parser.parse_args()
    root = args.root.resolve()
    output = root/('calibration' if args.operation=='calibrate' else 'holdout')
    output.mkdir(parents=True, exist_ok=False)
    ws = Path(__file__).resolve().parents[2]
    exe = ws/'install/risk_mm_runtime/lib/risk_mm_runtime/memory_identification'
    stage = 'calibrate_hold' if args.operation=='calibrate' else 'validate_hold'
    report = {'status':'failed','operation':args.operation,'whole_body_confirmed':False,
              'automatic_switch_permission':False,'scope':'conditional six-arm constant-stow response, empirical noise bound'}
    begin = time.monotonic()
    try:
        protocol_file = root/'protocol.json'
        protocol = json.loads(protocol_file.read_text())
        report['protocol_sha256'] = sha(protocol_file)
        assert protocol['scope']=='constant_stow_2ms'
        assert protocol['sampling_s']==.002
        for name, expected in protocol['validation_scripts_sha256'].items():
            assert sha(ws/'scripts/validation'/name)==expected, 'validation script changed: '+name
        session = json.loads((root/(stage+'_session.json')).read_text())
        folder = Path(session['report_dir'])
        report['session_report_dir'] = str(folder)
        identity = json.loads(Path(session['code_identity_file']).read_text())
        report['runtime_executables_sha256'] = identity['installed_executables']
        report['rmw_implementation'] = session['rmw_implementation']
        report['transport_profile'] = session['transport_profile']
        report['disturbance_plugin'] = session['disturbance_plugin']
        report['identifier_sha256'] = sha(exe)
        report['wrapper_sha256'] = sha(Path(__file__))
        config_folder=folder/'inputs/mm_bringup/config'
        report['loaded_configuration_sha256']={p.name:sha(p) for p in sorted(config_folder.glob('*.yaml'))}
        manual=yaml.safe_load((config_folder/'manual_control.yaml').read_text())
        clock=yaml.safe_load((config_folder/'gazebo.yaml').read_text())['/gazebo']['ros__parameters']['publish_rate']
        for key,actual in (('driver_rate_hz',manual['rate_hz']),('clock_publish_rate_hz',clock),
                           ('automatic_arm_filter_time_s',manual.get('automatic_arm_filter_time_s',0.))):
            if key in protocol:assert protocol[key]==actual,'loaded configuration differs: '+key
        assert session['rmw_implementation']==protocol['rmw_implementation']
        assert session['transport_profile']['sha256']==protocol['transport_profile_sha256']
        assert session['disturbance_plugin']['sha256']==protocol['force_system_plugin_sha256']
        result = subprocess.run(['python3',str(ws/'scripts/validation/audit_hold_restoration.py'),
            '--root',str(root),'--stage',stage,'--report-dir',str(output/'restoration_audit')],
            capture_output=True,text=True,timeout=60)
        (output/'restoration_audit.log').write_text(result.stdout+result.stderr)
        assert result.returncode==0, 'actual restoration input/phase audit failed'
        audit = json.loads((output/'restoration_audit/validation.json').read_text())
        if protocol.get('owner_rule')=='accepted_task_reports':
            acquisition=json.loads((root/(stage+'_acquisition.json')).read_text())
            expected=[]
            for step, specified in zip(acquisition['steps'],protocol[stage+'_steps']):
                assert step['returncode']==0 and step['name']==specified['name']
                assert step['command'][-len(specified['args']):]==specified['args']
                record=json.loads((root/f'{stage}_{step["trial"]}_{step["name"]}.log').read_text())
                assert record['sampled_arm_velocity']['passed']
                assert record['sampled_arm_velocity']['observed_samples']>0
                if specified['script']=='test_arm_first.py':
                    assert record['status']=='passed' and record['execution_completed']
                    expected.append(record['plan_id'])
            assert len(expected)==protocol[args.operation+'_torque_trials']
            assert len(set(expected))==len(expected)
        else:
            expected = protocol[args.operation+'_owners']
        assert [t['owner'] for t in audit['trials']]==expected, 'actual owners differ from protocol'
        stow = yaml.safe_load((folder/'inputs/mm_bringup/config/robot.yaml').read_text())['stow']
        responses = [json.loads(line) for line in (folder/'actuator_response.jsonl').read_text().splitlines()]
        full_reports = {json.loads(p.read_text()).get('plan_id'):p for p in folder.glob('arm_first_validation_*.json')}
        manifest = {'scope':'constant_stow_2ms','sampling_s':.002,'trials':[]}
        source_hashes = {}
        signature = None
        for trial in audit['trials']:
            owner = trial['owner']
            source = full_reports[owner]
            record = json.loads(source.read_text())
            execution_file = folder/'arm_first'/owner/'execution.yaml'
            execution = yaml.safe_load(execution_file.read_text())
            signature = signature or execution['model_signature']
            assert signature==execution['model_signature']
            hold = next(e['ros_s'] for e in execution['phase_events'] if e['phase']=='STOW_HOLD')
            end = next(e['ros_s'] for e in execution['phase_events'] if e['phase']=='TRANSIT_ALIGNING')
            planning_file = folder/'arm_first'/owner/'planning.yaml'
            planning = yaml.safe_load(planning_file.read_text())
            reference = planning['retract']['start'][:3]
            for row in responses:
                if row['owner_plan']!=owner or not hold<=row['ros_s']<end:
                    continue
                assert row['valid'] and row['model_signature']==signature
                assert math.dist(row['measured_state'][:2],reference[:2])<=.025
                assert abs(math.remainder(row['measured_state'][2]-reference[2],2*math.pi))<=.03
                assert max(abs(y-r) for y,r in zip(row['measured_state'][3:],stow))<=.12
                if row['ros_s']>=trial['input_settled_ros_s']:
                    assert max(abs(y-r) for y,r in zip(row['applied_arm'],stow))<1e-9
                assert 0<=row['ros_s']-row['joint_stamp_ros_s']<=.04
                _,_,z,x,y,qz,w=row['truth_pose_xyzw']
                roll=math.atan2(2*(w*x+y*qz),1-2*(x*x+y*y))
                pitch=math.asin(max(-1.,min(1.,2*(w*y-qz*x))))
                assert abs(z)<=.03 and max(abs(roll),abs(pitch))<=.12
            trace = Path(record['hold_joint_trace'])
            assert trace.read_bytes().endswith(b'\n'), 'incomplete raw joint trace'
            assert sha(trace)==trial['raw_joint_trace_sha256']
            manifest['trials'].append({'owner':owner,'raw_joint_trace':str(trace),
                'reference':stow,'unforced_begin_ros_s':max(trial['input_settled_ros_s']+.008,trial['pulse']['unforced_recovery_after_ros_s']),
                'hold_end_ros_s':end})
            for path in (trace,source,execution_file,planning_file):source_hashes[str(path)]=sha(path)
        manifest['model_signature']=signature
        manifest_path = output/'input_manifest.yaml'
        manifest_path.write_text(yaml.safe_dump(manifest,sort_keys=False))
        report['input_manifest_sha256']=sha(manifest_path)
        report['source_files_sha256']=source_hashes
        destination = output/'response_model.yaml'
        if args.operation=='calibrate':
            command=[exe,'--calibrate-hold',manifest_path,destination]
        else:
            calibration=json.loads((root/'calibration/validation.json').read_text())
            model=root/'calibration/response_model.yaml'
            assert calibration['status']=='calibrated_empirical'
            assert calibration['model_sha256']==sha(model), 'frozen model changed'
            for key in ('protocol_sha256','runtime_executables_sha256','rmw_implementation',
                        'transport_profile','disturbance_plugin','identifier_sha256','wrapper_sha256'):
                assert calibration[key]==report[key], 'identity differs: '+key
            assert calibration['loaded_configuration_sha256']==report['loaded_configuration_sha256'], 'loaded configuration changed'
            assert session['acquisition_started_wall_s']>calibration['frozen_wall_s']
            assert str(folder)!=calibration['session_report_dir']
            report['frozen_model_sha256']=sha(model)
            command=[exe,'--validate-hold',model,manifest_path,destination]
        result=subprocess.run([str(v) for v in command],capture_output=True,text=True,timeout=120)
        (output/'actual.log').write_text(result.stdout+result.stderr)
        report['exit_code']=result.returncode
        assert result.returncode in (0,2), result.stderr
        data=yaml.safe_load(destination.read_text())
        report['status']=data['status']
        report['accepted_pairs']=data['training' if args.operation=='calibrate' else 'holdout']['accepted_pairs']
        report['model_sha256']=sha(destination)
        report['frozen_wall_s']=time.time()
        for key in ('frozen_box_covered_channels','frozen_point_covered_channels','feedback_not_rejected_channels'):
            if key in data:report[key]=data[key]
        assert all(sha(Path(path))==value for path,value in source_hashes.items()), 'raw data changed'
    except Exception as error:
        report['status']='failed';report['reason']=str(error)
    report['wall_s']=time.monotonic()-begin
    (output/'validation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('source_files_sha256','runtime_executables_sha256')},indent=2))
    return 0 if report['status'] in ('calibrated_empirical','passed_empirical_outer_coverage') else 2 if report['status']=='model_mismatch_detected' else 1


if __name__=='__main__':
    raise SystemExit(main())
