#!/usr/bin/env python3
"""Independent STL/FK/convex-distance checks of the C++ environment bounds."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation
import yaml
from ament_index_python.packages import get_package_share_directory as share, get_package_prefix


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def transform(element):
    result = np.eye(4)
    if element is not None:
        result[:3, 3] = np.fromstring(element.get('xyz', '0 0 0'), sep=' ')
        result[:3, :3] = Rotation.from_euler('xyz', np.fromstring(element.get('rpy', '0 0 0'), sep=' ')).as_matrix()
    return result


def forward_kinematics(root, sample):
    values = dict(zip([f'xarm6_joint{i}' for i in range(1, 7)], sample['position'][3:]))
    values.update(zip(['joint_steer_'+w for w in ('fl', 'fr', 'rl', 'rr')], sample['steer']))
    values.update(zip(['joint_wheel_'+w for w in ('fl', 'fr', 'rl', 'rr')], sample['wheel_position']))
    base = np.eye(4);base[:2, 3] = sample['position'][:2]
    base[:3, :3] = Rotation.from_euler('z', sample['position'][2]).as_matrix()
    poses = {'base_link': base}
    pending = list(root.findall('joint'))
    while pending:
        remaining = []
        for joint in pending:
            parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
            if parent not in poses:
                remaining.append(joint);continue
            local = transform(joint.find('origin'))
            if joint.get('type') != 'fixed':
                axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
                rotation = np.eye(4)
                rotation[:3, :3] = Rotation.from_rotvec(axis/np.linalg.norm(axis)*values[joint.get('name')]).as_matrix()
                local = local@rotation
            poses[child] = poses[parent]@local
        if len(remaining) == len(pending):
            raise ValueError('unresolved independent kinematic chain')
        pending = remaining
    return poses


def collision_vertices(root):
    inventory = {}
    for link in root.findall('link'):
        for index, collision in enumerate(link.findall('collision')):
            mesh = collision.find('geometry/mesh')
            uri = mesh.get('filename');package, relative = uri.removeprefix('package://').split('/', 1)
            path = Path(share(package))/relative
            raw = path.read_bytes();count = int.from_bytes(raw[80:84], 'little')
            if len(raw) != 84+50*count:
                raise ValueError('unexpected independent STL format')
            dtype = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')])
            vertices = np.frombuffer(raw, dtype=dtype, offset=84, count=count)['v'].reshape(-1, 3).astype(float)
            vertices *= np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
            inventory[link.get('name')+'/'+str(index)] = {
                'link': link.get('name'), 'vertices': vertices, 'origin': transform(collision.find('origin')),
                'mesh_sha256': sha(path), 'mesh_file': str(path)}
    return inventory


def make_world(folder, name, center, size):
    path = folder/(name+'.world')
    path.write_text(f'''<sdf version="1.6"><world name="{name}">
<model name="ground"><static>true</static><link name="body"><collision name="floor"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision></link></model>
<model name="obstacle"><static>true</static><pose>{' '.join(map(str,center))} 0 0 0</pose><link name="body"><collision name="solid"><geometry><box><size>{' '.join(map(str,size))}</size></box></geometry></collision></link></model>
</world></sdf>''')
    metadata = path.with_suffix('.json')
    metadata.write_text(json.dumps({'world_sha256': sha(path), 'map_bounds': [-5, 5, -5, 5, 0, 3],
                                    'collision_boxes': [{'center': center, 'size': size}]}))
    return path, metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report-dir', type=Path, required=True)
    parser.add_argument('--domain', type=int, default=210)
    args = parser.parse_args()
    folder = args.report_dir.resolve();folder.mkdir(parents=True)
    report = {'status': 'failed', 'scope': 'known static environment at explicit nominal states; no uncertainty/tube/controller validation',
              'checks': [], 'runs': [], 'query_wall_s': []}
    start = time.monotonic()

    def check(name, passed, **details):
        report['checks'].append({'name': name, 'passed': bool(passed), **details})

    try:
        urdf = Path(share('rangermini_description'))/'urdf/rangermini_xarm6.urdf'
        srdf = Path(share('rangermini_moveit_config'))/'config/rangermini_xarm6.srdf'
        robot = yaml.safe_load((Path(share('mm_bringup'))/'config/robot.yaml').read_text())
        root = ET.parse(urdf).getroot();inventory = collision_vertices(root)
        report['model_sha256'] = {'urdf': sha(urdf), 'srdf': sha(srdf)}
        report['collision_assets'] = {key: {k: value[k] for k in ('link', 'mesh_sha256', 'mesh_file')} for key, value in inventory.items()}
        probe = Path(get_package_prefix('risk_mm_runtime'))/'lib/risk_mm_runtime/scene_state_probe'
        env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1')

        def run(name, world, states, **overrides):
            path = folder/(name+'_input.yaml');output = folder/(name+'_report.yaml')
            values = {'robot_urdf_file': str(urdf), 'robot_srdf_file': str(srdf), 'collision_padding': .01,
                      'world_file': str(world[0]), 'world_metadata_file': str(world[1]), 'states': states,
                      'compute_constraint_geometry': True, 'required_clearance_m': .01,
                      'normalization_scale_m': .1, 'geometry_numerical_guard_m': 1e-8, **overrides}
            path.write_text(yaml.safe_dump(values, sort_keys=False))
            command = [str(probe), str(path), str(output)]
            with (folder/(name+'.log')).open('w') as log:
                result = subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT, timeout=60.)
            data = yaml.safe_load(output.read_text())
            report['runs'].append({'name': name, 'command': command, 'returncode': result.returncode, 'status': data['status']})
            return data

        states = []
        patterns = [[0.]*4, [.7, -.6, .4, -.8], [math.pi/2]*4, [-math.pi/2]*4]
        for arm_name in ('display_arm', 'stow'):
            for i, steer in enumerate(patterns):
                for yaw in (0., .47):
                    states.append({'id': f'{arm_name}_{i}_{yaw}', 'position': [.1, -.1, yaw]+robot[arm_name],
                                   'steer': steer, 'wheel_position': [.3, -.8, 1.2, -2.4]})
        far_center, far_size = [3.8, 3.7, 1.5], [.2, .3, .4]
        far = make_world(folder, 'far_world', far_center, far_size)
        data = run('pose_matrix', far, states)
        check('matrix_completed', data['status'] == 'completed')
        check('all_input_states_reported', len(data['constraint_states']) == len(states))
        definitions = {item['id']: item for item in data['collision_envelopes']}
        check('all_collision_instances_present', set(definitions) == set(inventory), expected=len(inventory), actual=len(definitions))
        expected_supports = {'wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr'}
        check('only_four_tires_exempt_floor', {v['link'] for v in definitions.values() if v['support_contact']} == expected_supports)
        maximum_pose_error = 0.;minimum_slack = float('inf');qp_checks = 0;max_lower_violation = -float('inf')
        for source, row in zip(states, data['constraint_states']):
            poses = forward_kinematics(root, source)
            constraints = row['constraints'];report['query_wall_s'].append(row['wall_s'])
            check('open_environment_'+source['id'], row['environment_confirmed'])
            check('all_constraint_signs_'+source['id'], row['environment_confirmed'] == all(v['margin_m'] >= 0 for v in constraints))
            check('normalization_preserves_boundary_'+source['id'], all(abs(v['normalized_margin']*.1-v['margin_m']) < 1e-12 for v in constraints))
            for box in row['posed_envelopes']:
                raw = inventory[box['id']];vertices = raw['vertices'];low, high = vertices.min(axis=0), vertices.max(axis=0)
                centered = np.eye(4);centered[:3, 3] = (low+high)/2
                expected = poses[raw['link']]@raw['origin']@centered
                actual = np.array(box['world_from_box_row_major']).reshape(4, 4);half = np.array(box['half_size'])
                maximum_pose_error = max(maximum_pose_error, float(np.max(abs(expected-actual))))
                # All triangle vertices are in this convex box, hence so is
                # every triangle and the enclosed bounded solid.
                minimum_slack = min(minimum_slack, float(np.min(half-abs(vertices-(low+high)/2))))
                if qp_checks < 40:
                    a = np.c_[actual[:3, :3]@np.diag(half), -np.diag(np.array(far_size)/2)]
                    delta = np.array(far_center)-actual[:3, 3]
                    solution = lsq_linear(a, delta, bounds=(-1., 1.), method='bvls', tol=1e-12, max_iter=200)
                    if not solution.success:
                        raise RuntimeError('independent convex-distance solve failed')
                    distance = float(np.linalg.norm(a@solution.x-delta))
                    lower = next(v['lower_m'] for v in constraints if v['part'] == box['id'] and v['kind'] == 'obstacle')
                    max_lower_violation = max(max_lower_violation, lower-distance)
                    qp_checks += 1
        check('independent_full_joint_fk', maximum_pose_error < 1e-7, max_error=maximum_pose_error)
        check('whole_mesh_and_solid_outer_bounds', minimum_slack >= -1e-8, minimum_vertex_slack_m=minimum_slack)
        check('lower_bound_vs_independent_convex_distance', max_lower_violation <= 1e-7, pairs=qp_checks, max_violation_m=max_lower_violation)

        # This surface point was independently located on base collision face
        # 65040 in S0; its old 40 mm sphere union left a 67.7 mm gap.
        base_point = [-.0003020833246407299, .07992187369382009, .23600000143051147]
        zero = {'id': 'base_surface', 'position': [0., 0., 0.]+robot['display_arm'], 'steer': [0.]*4, 'wheel_position': [0.]*4}
        occupied = run('base_surface_obstacle', make_world(folder, 'base_surface_world', base_point, [.008]*3), [zero])
        check('old_base_surface_gap_detected', not occupied['constraint_states'][0]['environment_confirmed'] and not occupied['states'][0]['valid'])
        wheel_state = dict(states[3], id='wheel_surface')
        wheel_raw = inventory['wheel_fl/0'];fk = forward_kinematics(root, wheel_state)
        wheel_pose = fk['wheel_fl']@wheel_raw['origin']
        vertices = wheel_raw['vertices']@wheel_pose[:3, :3].T+wheel_pose[:3, 3]
        wheel_point = vertices[int(np.argmax(vertices[:, 1]))].tolist()
        occupied = run('wheel_surface_obstacle', make_world(folder, 'wheel_surface_world', wheel_point, [.008]*3), [wheel_state])
        wheel_constraints = occupied['constraint_states'][0]['constraints']
        check('moving_wheel_obstacle_detected', any(v['part'] == 'wheel_fl/0' and v['kind'] == 'obstacle' and v['margin_m'] < 0 for v in wheel_constraints) and not occupied['states'][0]['valid'])
        boundary = dict(zero, id='outside', position=[5., 0., 0.]+robot['display_arm'])
        outside = run('outside_map', far, [boundary])
        check('known_region_gate', not outside['constraint_states'][0]['environment_confirmed'] and not outside['states'][0]['valid'])
        lower_metadata = folder/'higher_known_lower_bound.json'
        meta = json.loads(far[1].read_text());meta['map_bounds'][4] = .5
        lower_metadata.write_text(json.dumps(meta))
        outside = run('unknown_lower_region', (far[0], lower_metadata), [zero])
        check('unknown_lower_region_rejected', not outside['constraint_states'][0]['environment_confirmed'])
        check('changed_known_region_changes_identity', outside['constraint_geometry_signature'] != data['constraint_geometry_signature'])
        invalid = run('zero_scale', far, [zero], normalization_scale_m=0.)
        check('zero_scale_rejected', invalid['status'] == 'failed')
        missing = dict(zero);missing.pop('steer')
        invalid = run('unknown_wheel_state', far, [missing])
        check('unknown_wheel_state_rejected', invalid['status'] == 'failed')
        invalid = dict(zero, steer=[float('nan'), 0., 0., 0.])
        invalid = run('nonfinite_wheel_state', far, [invalid])
        check('nonfinite_wheel_state_rejected', invalid['status'] == 'failed')
        wrong_metadata = folder/'wrong_world_identity.json'
        meta = json.loads(far[1].read_text());meta['world_sha256'] = '0'*64
        wrong_metadata.write_text(json.dumps(meta))
        invalid = run('wrong_world_identity', (far[0], wrong_metadata), [zero])
        check('wrong_world_identity_rejected', invalid['status'] == 'failed')
        report['status'] = 'passed' if all(v['passed'] for v in report['checks']) else 'failed'
        report['matrix_states'] = len(states)
        report['full_mesh_valid_states'] = sum(v['valid'] for v in data['states'])
    except Exception as error:
        report['reason'] = str(error)
    report['wall_s'] = time.monotonic()-start
    (folder/'validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'collision_assets'}, ensure_ascii=False, indent=2))
    return 0 if report['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
