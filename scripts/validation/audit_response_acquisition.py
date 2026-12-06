#!/usr/bin/env python3
"""Audit a frozen response acquisition without starting ROS or changing data."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import yaml


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def summary(values):
    if not values:
        return {'n': 0}
    values = sorted(values)
    def percentile(fraction):
        index = fraction*(len(values)-1)
        low, high = math.floor(index), math.ceil(index)
        return values[low]+(index-low)*(values[high]-values[low])
    return {'n': len(values), 'p50': percentile(.5), 'p95': percentile(.95),
            'max': values[-1]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--acquisition', type=Path, required=True)
    parser.add_argument('--report-dir', type=Path, required=True)
    args = parser.parse_args()
    args.report_dir.mkdir(parents=True, exist_ok=False)
    report = {'status': 'failed', 'continuous_safety_claim': False,
              'whole_body_confirmed': False, 'automatic_switch_permission': False,
              'scope': 'all recorded acquisition steps and sampled feedback; no continuous rate guarantee'}
    begin = time.monotonic()
    try:
        acquisition = json.loads(args.acquisition.read_text())
        root = args.acquisition.parent
        protocol_file = root/'protocol.json'
        protocol = json.loads(protocol_file.read_text())
        stage = acquisition['stage']
        session_file = root/(stage+'_session.json')
        session = json.loads(session_file.read_text())
        folder = Path(session['report_dir'])
        recorded_session = json.loads((folder/'session.json').read_text())
        assert recorded_session['status'] == 'stopped', 'acquisition session is still active'
        assert recorded_session['pid'] == session['pid'] == acquisition['session_pid']
        assert acquisition['protocol_sha256'] == sha(protocol_file), 'protocol changed'
        assert acquisition.get('stop_returncode') == 0, 'owned shutdown did not complete'
        report.update(acquisition=str(args.acquisition.resolve()),
                      acquisition_sha256=sha(args.acquisition),
                      session_report_dir=str(folder), protocol_sha256=sha(protocol_file),
                      code_identity_sha256=sha(Path(session['code_identity_file'])),
                      acquisition_status=acquisition['status'])
        sequence=protocol.get(stage+'_steps',protocol.get('steps'))
        planned = len(sequence) if sequence is not None else len(protocol[stage+'_trials'])*2
        report['planned_steps'] = planned
        report['attempted_steps'] = len(acquisition['steps'])
        report['successful_steps'] = sum(s['returncode'] == 0 for s in acquisition['steps'])
        report['success_fraction_of_planned'] = report['successful_steps']/planned
        report['failures'] = [{k: s[k] for k in ('trial', 'name', 'returncode')}
                              for s in acquisition['steps'] if s['returncode']]
        report['unattempted_steps'] = planned-len(acquisition['steps'])
        rows = []
        for step in acquisition['steps']:
            trial, name = step['trial'], step['name']
            original = root/f'{stage}_{trial}_{name}.log'
            data = json.loads(original.read_text())
            mode_step='retract' if data.get('plan_id','').startswith('arm_first_') else 'prepare'
            row = {'trial': trial, 'step': mode_step, 'task_name':name, 'status': data['status'],
                   'returncode': step['returncode'], 'script_wall_s': step['wall_s'],
                   'source_report': str(original), 'source_sha256': sha(original)}
            if 'plan_id' in data:
                owner = data['plan_id']
                task_root = folder/('coupled' if mode_step == 'prepare' else 'arm_first')/owner
                for key in ('planning.yaml', 'execution.yaml'):
                    source = task_root/key
                    if source.exists():
                        row[key+'_sha256'] = sha(source)
                row['owner'] = owner
                planning = yaml.safe_load((task_root/'planning.yaml').read_text())
                execution = yaml.safe_load((task_root/'execution.yaml').read_text())
                row['execution_started'] = execution['execution_started']
                row['execution_completed'] = execution['execution_completed']
                row['execution_success'] = execution['success']
                row['execution_ros_s'] = execution['finish_ros_s']-execution['start_ros_s']
                row['planning_wall_s'] = data.get('planning_wall_s', planning.get('planning_wall_s'))
                row['validation_wall_s'] = data.get('validation_wall_s', planning.get('validation_wall_s'))
                if row['planning_wall_s'] is not None and row['validation_wall_s'] is not None:
                    row['planning_validation_wall_s'] = row['planning_wall_s']+row['validation_wall_s']
            if 'stop_observation' in data:
                row['stop_observation'] = data['stop_observation']
            rows.append(row)
        report['steps'] = rows
        report['timing'] = {}
        for name in ('prepare', 'retract'):
            successful = [r for r in rows if r['step'] == name and r['returncode'] == 0]
            report['timing'][name] = {
                key: summary([r[key] for r in successful if r.get(key) is not None])
                for key in ('script_wall_s', 'planning_wall_s', 'validation_wall_s',
                            'planning_validation_wall_s', 'execution_ros_s')}
            complete = [r['planning_validation_wall_s'] for r in successful
                        if r.get('planning_validation_wall_s') is not None]
            report['timing'][name]['successful_complete_responses_below_1s'] = sum(v < 1. for v in complete)
        log = folder/'actuator_response.jsonl'
        raw = log.read_bytes()
        assert raw.endswith(b'\n'), 'incomplete response log'
        feedback = [json.loads(line) for line in raw.splitlines()]
        report['response_log_sha256'] = sha(log)
        report['invalid_response_rows'] = sum(not r['valid'] for r in feedback)
        feedback = [r for r in feedback if r['valid']]
        assert feedback, 'no valid actuator records'
        intervals = Counter()
        for a, b in zip(feedback, feedback[1:]):
            if a['owner_plan'] == b['owner_plan']:
                intervals[round((b['ros_s']-a['ros_s'])*1000, 6)] += 1
        report['control_interval_ms_histogram'] = dict(sorted(intervals.items()))
        report['command_age_s'] = summary([r['ros_s']-r['command_ros_s'] for r in feedback])
        report['command_age_scope']='age of the held source reference; not measured network or physical actuator delay'
        report['joint_age_s'] = summary([r['ros_s']-r['joint_stamp_ros_s'] for r in feedback])
        report['feedback_rows'] = len(feedback)
        urdf = folder/'inputs/rangermini_description/urdf/rangermini_xarm6.urdf'
        limits = {j.attrib['name']: float(j.find('limit').attrib['velocity'])
                  for j in ET.fromstring(urdf.read_text()).findall('joint')
                  if j.find('limit') is not None and 'velocity' in j.find('limit').attrib}
        peaks = []
        for i in range(6):
            winner = max(feedback, key=lambda r: abs(r['measured_velocity'][3+i]))
            value = abs(winner['measured_velocity'][3+i])
            peaks.append({'joint': f'xarm6_joint{i+1}', 'sampled_peak_rad_s': value,
                          'urdf_limit_rad_s': limits[f'xarm6_joint{i+1}'],
                          'sample_exceeds_urdf_limit': value > limits[f'xarm6_joint{i+1}'],
                          'owner': winner['owner_plan'], 'ros_s': winner['ros_s']})
        report['arm_velocity_samples'] = peaks
        report['status'] = 'audit_completed'
        report['interpretation'] = ('Planning/validation fields use reported computation wall time; '
            'script wall time includes communication, waiting and motion. Sampled measured '
            'velocity is separate from reference caps and is not a continuous-time bound.')
    except Exception as error:
        report['reason'] = str(error)
    report['wall_s'] = time.monotonic()-begin
    (args.report_dir/'validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps({k: v for k, v in report.items() if k not in ('steps',)}, ensure_ascii=False, indent=2))
    return 0 if report['status'] == 'audit_completed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
