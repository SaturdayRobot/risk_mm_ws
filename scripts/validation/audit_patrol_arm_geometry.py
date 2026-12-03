#!/usr/bin/env python3
"""Compare measured and fixed-display arms at identical measured base/wheel states.

This is a finite, same-base counterfactual. It does not test alternative fixed-arm
routes, establish continuous clearance, or validate measured joint speeds.
"""
import argparse
from collections import Counter
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import yaml

ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--session', type=Path, required=True)
    p.add_argument('--validation', type=Path, required=True)
    p.add_argument('--report-dir', type=Path, required=True)
    p.add_argument('--sample-period-s', type=float, default=1.)
    p.add_argument('--domain', type=int, default=140)
    args = p.parse_args()
    if not math.isfinite(args.sample_period_s) or args.sample_period_s <= 0.:
        raise ValueError('positive finite sample period required')
    session = json.loads(args.session.read_text())
    folder = Path(session['report_dir']).resolve()
    mission = json.loads(args.validation.read_text())
    if args.validation.resolve().parent != folder or mission.get('status') != 'passed' or not mission.get('execution_completed'):
        raise ValueError('a completed, passed validation from this session is required')
    trace_file = Path(mission['trace_file']).resolve()
    if trace_file.parent != folder:
        raise ValueError('trace belongs to another session')
    trace = [json.loads(line) for line in trace_file.read_text().splitlines()]
    times = [r['ros_s'] for r in trace if r['mission_id'] == mission['mission_id']]
    if not times:
        raise ValueError('actual execution window missing')
    first, last = min(times), max(times)
    robot_file = folder/'inputs/mm_bringup/config/robot.yaml'
    fixed_arm = yaml.safe_load(robot_file.read_text())['display_arm']
    config_file = folder/'inputs/mm_bringup/config/coupled_execution.yaml'
    padding = float(yaml.safe_load(config_file.read_text())['/**']['ros__parameters']['validation.collision_padding'])
    code_file = Path(session['code_identity_file'])
    code = json.loads(code_file.read_text())
    archives = code['static_consumers']['mm_bringup/simulation_runtime']['static_archives_sha256']
    for path, expected in archives.items():
        if sha(ROOT/path) != expected:
            raise ValueError('execution library changed before geometry replay: '+path)
    manifests = sorted((folder/'images').glob('capture_*/frames.jsonl'))
    frames = []
    for manifest in manifests:
        for line in manifest.read_text().splitlines():
            frame = json.loads(line)
            frame['file'] = str(manifest.parent/frame['image'])
            if first <= int(frame['image_stamp_ns'])*1e-9 <= last:
                frames.append(frame)
    frames.sort(key=lambda f: int(f['image_stamp_ns']))
    selected, samples, used_bins, stale = [], [], set(), []
    moving_count = 0
    for frame in frames:
        if not frame['moving'] or frame['capture_stop_requested']:
            continue
        moving_count += 1
        stamp = int(frame['image_stamp_ns'])
        if any(not 0 <= stamp-int(frame[key]) <= 150000000 for key in ('joint_stamp_ns', 'odom_stamp_ns')):
            stale.append(stamp)
            continue
        index = int((stamp*1e-9-first)/args.sample_period_s)
        if index in used_bins:
            continue
        used_bins.add(index)
        if not Path(frame['file']).is_file():
            raise ValueError('recorded image missing')
        x, y, z, w = map(float, frame['base_quaternion_xyzw'])
        if abs(math.sqrt(x*x+y*y+z*z+w*w)-1.) > 1e-3:
            raise ValueError('invalid measured root quaternion')
        roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
        pitch = math.asin(max(-1., min(1., 2*(w*y-z*x))))
        yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        joints = dict(zip(frame['joint_names'], frame['joint_position']))
        state = {'id': f'{len(selected)}_actual',
                 'position': frame['base_xyz'][:2]+[yaw]+frame['arm_position_rad'],
                 'steer': [joints['joint_steer_'+s] for s in ('fl', 'fr', 'rl', 'rr')],
                 'wheel_position': [joints['joint_wheel_'+s] for s in ('fl', 'fr', 'rl', 'rr')],
                 'root_height_roll_pitch': [frame['base_xyz'][2], roll, pitch]}
        fixed = copy.deepcopy(state)
        fixed['id'] = f'{len(selected)}_fixed'
        fixed['position'][3:] = fixed_arm
        samples.extend([state, fixed])
        selected.append({'bin': index, 'image_stamp_ns': stamp, 'image': frame['file']})
    if not samples:
        raise ValueError('no eligible measured samples')
    out = args.report_dir.resolve()
    out.mkdir(parents=True, exist_ok=False)
    data = {'world_file': session['selected_inputs']['world_file'],
            'world_metadata_file': session['selected_inputs']['world_metadata_file'],
            'robot_urdf_file': str(folder/'inputs/rangermini_description/urdf/rangermini_xarm6.urdf'),
            'robot_srdf_file': str(folder/'inputs/rangermini_moveit_config/config/rangermini_xarm6.srdf'),
            'collision_padding': padding, 'batch_workers': 1, 'states': samples}
    (out/'input.yaml').write_text(yaml.safe_dump(data, sort_keys=False))
    probe = ROOT/'install/risk_mm_runtime/lib/risk_mm_runtime/scene_state_probe'
    with (out/'geometry.log').open('w') as log:
        subprocess.run([str(probe), str(out/'input.yaml'), str(out/'geometry.yaml')],
                       env=dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1'),
                       stdout=log, stderr=subprocess.STDOUT, check=True, timeout=240)
    geometry = yaml.safe_load((out/'geometry.yaml').read_text())
    if geometry['status'] != 'completed' or len(geometry['states']) != len(samples):
        raise ValueError('incomplete paired geometry replay')
    pairs = []
    for i, frame in enumerate(selected):
        actual, fixed = geometry['states'][2*i:2*i+2]
        if actual['id'] != f'{i}_actual' or fixed['id'] != f'{i}_fixed':
            raise ValueError('replay sample identity differs')
        pairs.append(dict(frame, actual_valid=actual['valid'], actual_reason=actual['reason'],
                          fixed_valid=fixed['valid'], fixed_reason=fixed['reason']))
    actual_invalid = sum(not r['actual_valid'] for r in pairs)
    paired_rejected = [r for r in pairs if r['actual_valid'] and not r['fixed_valid']]
    result = {'status': 'passed' if actual_invalid == 0 else 'failed', 'scope': __doc__,
              'session': str(args.session), 'mission_validation': str(args.validation),
              'mission_id': mission['mission_id'], 'world_sha256': geometry['world_sha256'],
              'execution_window_ros_s': [first, last], 'recorded_window_frames': len(frames),
              'moving_window_frames': moving_count, 'stale_rejected': stale,
              'sampling': 'first eligible moving frame in each fixed ROS-time bin; no outcome-based selection',
              'sample_period_s': args.sample_period_s, 'paired_samples': len(pairs),
              'actual_rejected': actual_invalid, 'paired_actual_valid_fixed_rejected': len(paired_rejected),
              'paired_fixed_mesh_collisions': sum(r['fixed_reason'].startswith('full-mesh collision') for r in paired_rejected),
              'fixed_reasons': dict(Counter(r['fixed_reason'] for r in paired_rejected)),
              'current_runtime_archives_match_executed': True,
              'runtime_archives_sha256': archives, 'diagnostic_probe_sha256': sha(probe),
              'executed_diagnostic_probe_sha256': code['installed_executables'][str(probe.relative_to(ROOT))],
              'input_sha256': {str(path): sha(path) for path in
                               [args.session, args.validation, trace_file, robot_file, config_file, code_file, *manifests]},
              'continuous_safety_claim': False, 'alternative_fixed_arm_routes_tested': False, 'pairs': pairs}
    (out/'report.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps({k: result[k] for k in ['status', 'paired_samples', 'actual_rejected', 'paired_actual_valid_fixed_rejected', 'paired_fixed_mesh_collisions']}))
    return 0 if result['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
