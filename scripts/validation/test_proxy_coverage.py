#!/usr/bin/env python3
"""Bound collision-mesh surface coverage by current source spheres, without motion."""
import argparse
import hashlib
import heapq
import itertools
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree
import yaml


def surface_bounds(triangles, centers, radius, tolerance, max_refinements, guard):
    """For g(p)=min_j |p-c_j|-r, use g(c)+max_vertex|v-c| on each face.

    g is 1-Lipschitz; every point in a triangle is within the stated radius
    of its centroid. Longest-edge subdivision tightens the maximum bound.
    All arithmetic is floating point with an explicit numerical guard.
    """
    if (len(triangles) == 0 or len(centers) == 0 or radius <= 0 or tolerance <= 0 or
            guard <= 0 or not np.isfinite(triangles).all() or not np.isfinite(centers).all()):
        raise ValueError('finite nonempty geometry and positive bounds required')
    tree = cKDTree(centers)

    def evaluate(faces):
        samples = faces.mean(axis=1)
        distance = tree.query(samples, workers=1)[0]-radius
        span = np.linalg.norm(faces-samples[:, None, :], axis=2).max(axis=1)
        return samples, distance-guard, distance+span+guard

    samples, lower, upper = evaluate(triangles)
    index = int(np.argmax(lower))
    best_lower = float(lower[index])
    witness = samples[index].tolist()
    serial = itertools.count()
    heap = [(-float(u), next(serial), face) for u, face in zip(upper, triangles)]
    heapq.heapify(heap)
    refinements = 0
    while (-heap[0][0] > 0 and -heap[0][0]-best_lower > tolerance and
           refinements < max_refinements):
        _, _, face = heapq.heappop(heap)
        lengths = [np.linalg.norm(face[a]-face[b]) for a, b in ((0, 1), (1, 2), (2, 0))]
        a, b = ((0, 1), (1, 2), (2, 0))[int(np.argmax(lengths))]
        c = 3-a-b
        middle = (face[a]+face[b])/2
        children = np.array([[face[a], middle, face[c]], [middle, face[b], face[c]]])
        points, lo, hi = evaluate(children)
        index = int(np.argmax(lo))
        if lo[index] > best_lower:
            best_lower = float(lo[index])
            witness = points[index].tolist()
        for u, child in zip(hi, children):
            heapq.heappush(heap, (-float(u), next(serial), child))
        refinements += 1
    best_upper = -heap[0][0]
    conclusion = ('surface_bound_nonpositive' if best_upper <= 0 else
                  'uncovered_surface_witness' if best_lower > 0 else 'unconfirmed')
    return {'conclusion': conclusion, 'max_surface_gap_lower_m': best_lower,
            'max_surface_gap_upper_m': best_upper, 'witness_in_group_frame_m': witness,
            'additional_radius_upper_m': max(0., best_upper), 'refinements': refinements,
            'remaining_bound_width_m': best_upper-best_lower,
            'tolerance_reached': best_upper-best_lower <= tolerance,
            'stopped_at_budget': refinements == max_refinements and best_upper > 0 and best_upper-best_lower > tolerance}


def analytic_checks():
    face = np.array([[[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]])
    covered = surface_bounds(face, np.array([[0., 0., 0.]]), 2., .001, 100, 1e-10)
    # Every vertex has a sphere; the interior nevertheless has a positive gap.
    gap = surface_bounds(face, face[0], .1, .001, 2000, 1e-10)
    limited = surface_bounds(face, face[0], .55, .001, 0, 1e-10)
    return [{'name': 'single_sphere_contains_triangle', 'passed': covered['max_surface_gap_upper_m'] <= 0},
            {'name': 'covered_vertices_do_not_imply_covered_face', 'passed': gap['max_surface_gap_lower_m'] > .3},
            {'name': 'budget_limit_does_not_assert_coverage', 'passed': limited['conclusion'] == 'unconfirmed'}]


def binary_stl(path):
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError('short binary STL: '+str(path))
    count = int.from_bytes(data[80:84], 'little')
    if len(data) != 84+count*50:
        raise ValueError('unsupported or incomplete STL: '+str(path))
    dtype = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])
    return np.frombuffer(data, dtype=dtype, offset=84, count=count)['vertices'].astype(float)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report-dir', type=Path, required=True)
    parser.add_argument('--tolerance-m', type=float, default=.001)
    parser.add_argument('--max-refinements', type=int, default=20000)
    parser.add_argument('--numerical-guard-m', type=float, default=1e-9)
    args = parser.parse_args()
    if (not math.isfinite(args.tolerance_m) or args.tolerance_m <= 0 or
            not math.isfinite(args.numerical_guard_m) or args.numerical_guard_m <= 0 or args.max_refinements < 0):
        parser.error('positive finite tolerance/guard and nonnegative refinement budget required')
    folder = args.report_dir.resolve()
    folder.mkdir(parents=True)
    report = {'status': 'failed', 'scope': 'collision mesh surfaces in assigned rigid groups; not solid-volume or full-robot safety certification',
              'arithmetic': 'float64 Lipschitz bounds with declared guard; not interval-arithmetic verification',
              'tolerance_m': args.tolerance_m, 'numerical_guard_m': args.numerical_guard_m,
              'max_refinements_per_group': args.max_refinements,
              'parts': [], 'unassigned_moving_parts': [], 'assets': {}}
    begin = time.monotonic()
    try:
        report['analytic_checks'] = analytic_checks()
        if not all(c['passed'] for c in report['analytic_checks']):
            raise RuntimeError('analytic coverage regression failed')
        from ament_index_python.packages import get_package_share_directory as share
        from mm_model import description
        urdf = Path(share('rangermini_description'))/'urdf/rangermini_xarm6.urdf'
        model = description.load_model(urdf)
        exported = yaml.safe_dump(model, sort_keys=True)
        (folder/'source_geometry.yaml').write_text(exported)
        report.update(urdf_file=str(urdf), urdf_sha256=hashlib.sha256(urdf.read_bytes()).hexdigest(),
                      geometry_export_sha256=hashlib.sha256(exported.encode()).hexdigest(),
                      exporter_file=description.__file__,
                      exporter_sha256=hashlib.sha256(Path(description.__file__).read_bytes()).hexdigest())
        root = ET.parse(urdf).getroot()
        parents = {j.find('child').get('link'): j for j in root.findall('joint')}
        joints = {j.get('name'): j for j in root.findall('joint')}
        groups = {'base_link': (np.array(model['mm.base_collision_points']).reshape(-1, 3),
                                model['mm.mobile_base_check_radius'])}
        for i, name in enumerate(model['mm.arm_joint_names']):
            groups[joints[name].find('child').get('link')] = (
                np.array(model[f'mm.arm_collision_points_{i}']).reshape(-1, 3), model['mm.manipulator_thickness'])
        faces = {name: [] for name in groups}
        inventory = {name: [] for name in groups}
        for link in root.findall('link'):
            name = link.get('name')
            group = name
            fixed = np.eye(4)
            while group not in groups and group in parents:
                joint = parents[group]
                if joint.get('type') != 'fixed':
                    break
                fixed = description.origin(joint)@fixed
                group = joint.find('parent').get('link')
            for index, collision in enumerate(link.findall('collision')):
                mesh = collision.find('geometry/mesh')
                if mesh is None:
                    raise ValueError('unsupported nonmesh collision in '+name)
                path = description.mesh_path(mesh.get('filename'))
                report['assets'][str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
                if group not in groups:
                    report['unassigned_moving_parts'].append({'link': name, 'collision_index': index,
                        'mesh': str(path), 'reason': 'no independently assigned source sphere group; wheel/steering sweep needs separate bounds'})
                    continue
                triangles = binary_stl(path)
                scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
                if len(scale) != 3 or not np.isfinite(scale).all() or (scale <= 0).any():
                    raise ValueError('invalid mesh scale')
                transform = fixed@description.origin(collision)
                triangles = (triangles*scale)@transform[:3, :3].T+transform[:3, 3]
                faces[group].append(triangles)
                inventory[group].append({'link': name, 'collision_index': index, 'triangles': len(triangles), 'mesh': str(path)})
        for name, (centers, radius) in groups.items():
            if not faces[name]:
                raise ValueError('missing collision surface in source group '+name)
            triangles = np.concatenate(faces[name])
            started = time.monotonic()
            bounds = surface_bounds(triangles, centers, radius, args.tolerance_m,
                                    args.max_refinements, args.numerical_guard_m)
            part = {'group': name, 'sphere_count': len(centers), 'sphere_radius_m': radius,
                    'input_triangles': len(triangles), 'collisions': inventory[name],
                    'wall_s': time.monotonic()-started, **bounds}
            report['parts'].append(part)
            print(name, bounds['conclusion'], bounds['max_surface_gap_lower_m'], bounds['max_surface_gap_upper_m'], flush=True)
        report['assigned_surfaces_bound_nonpositive'] = all(p['max_surface_gap_upper_m'] <= 0 for p in report['parts'])
        report['full_robot_coverage_established'] = False
        report['status'] = 'completed'
    except Exception as error:
        report['reason'] = str(error)
    report['wall_s'] = time.monotonic()-begin
    (folder/'validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print(json.dumps({k: v for k, v in report.items() if k not in ('parts', 'assets')}, ensure_ascii=False, indent=2))
    return 0 if report['status'] == 'completed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
