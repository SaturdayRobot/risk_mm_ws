#!/usr/bin/env python3
"""Check DART fixture provenance and frozen pre-change scene equivalence; no ROS."""
import argparse
import copy
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from test_coupled_cooperation import physics_reference, scene_fixture, sha, xml_signature


def nonphysics_signature(path):
    root = ET.parse(path).getroot()
    world = root.find('world')
    for tag in ('physics', 'gravity'):
        for child in world.findall(tag):
            world.remove(child)
    return xml_signature(root)


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report-dir', type=Path, required=True)
    parser.add_argument('--reference-worlds', type=Path, required=True,
                        help='frozen legacy worlds named <case_id>.world, read only')
    parser.add_argument('--physics-world', type=Path,
                        default=root/'src/mm_bringup/worlds/s6_factory_inspection_v1.world')
    args = parser.parse_args()
    folder = args.report_dir.resolve()
    folder.mkdir(parents=True)
    report = {'status': 'failed', 'scope': 'SDF physics/provenance and unchanged scene regression; no dynamics or motion',
              'cases': [], 'negative_checks': []}
    try:
        physics_world = folder/'physics_reference.world'
        physics_world.write_bytes(args.physics_world.read_bytes())
        _, _, identity = physics_reference(physics_world)
        report.update(physics_reference=identity,
                      physics_origin_file=str(args.physics_world.resolve()),
                      reference_worlds=str(args.reference_worlds.resolve()))
        for spec_name in ('coupled_cooperation.yaml', 'coupled_cooperation_side.yaml'):
            spec_path = root/'scripts/validation/fixtures'/spec_name
            spec = yaml.safe_load(spec_path.read_text())
            for case in spec['cases']:
                target = folder/case['id']
                target.mkdir()
                world_path, metadata_path = scene_fixture(case, spec['map_bounds'], target, physics_world)
                legacy = args.reference_worlds/(case['id']+'.world')
                original = ET.parse(legacy).getroot().find('world')
                world = ET.parse(world_path).getroot().find('world')
                metadata = json.loads(metadata_path.read_text())
                checks = {
                    'complete_physics_equal': xml_signature(world.find('physics')) == identity['physics_sha256'],
                    'gravity_equal': xml_signature(world.find('gravity')) == identity['gravity_sha256'],
                    'all_nonphysics_elements_equal': nonphysics_signature(world_path) == nonphysics_signature(legacy),
                    'world_identity_correct': metadata['world_sha256'] == sha(world_path),
                    'world_identity_changed': sha(legacy) != sha(world_path),
                    'metadata_version_new': metadata['version'] == case['id']+'_dart_v2',
                    'metadata_bounds_equal': metadata['map_bounds'] == spec['map_bounds'],
                    'metadata_physics_equal': metadata['physics_reference'] == identity,
                    'legacy_engine_is_ode': original.find('physics').get('type') == 'ode',
                }
                report['cases'].append({'id': case['id'], 'fixture_sha256': sha(spec_path),
                                        'legacy_world_sha256': sha(legacy), 'world_sha256': sha(world_path),
                                        'checks': checks})
        source = ET.parse(physics_world).getroot()
        for kind in ('missing_physics', 'ode', 'nonfinite_step', 'missing_solver', 'duplicate_physics'):
            modified = copy.deepcopy(source)
            world = modified.find('world')
            physics = world.find('physics')
            if kind == 'missing_physics':
                world.remove(physics)
            elif kind == 'ode':
                physics.set('type', 'ode')
            elif kind == 'nonfinite_step':
                physics.find('max_step_size').text = 'nan'
            elif kind == 'missing_solver':
                physics.find('dart').remove(physics.find('dart/solver'))
            else:
                world.append(copy.deepcopy(physics))
            path = folder/(kind+'.world')
            ET.ElementTree(modified).write(path, encoding='unicode')
            try:
                physics_reference(path)
                rejected = False
                reason = 'accepted invalid physics reference'
            except ValueError as error:
                rejected = True
                reason = str(error)
            report['negative_checks'].append({'case': kind, 'rejected': rejected, 'reason': reason})
        if (len(report['cases']) == 8 and
                all(all(c['checks'].values()) for c in report['cases']) and
                all(c['rejected'] for c in report['negative_checks'])):
            report['status'] = 'passed'
    except Exception as error:
        report['reason'] = str(error)
    (folder/'validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
