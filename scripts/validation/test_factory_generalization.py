#!/usr/bin/env python3
"""Freeze and run a factory generalization suite using existing C++ validation."""
import argparse
import hashlib
import importlib.util
import json
import math
import os
import signal
from pathlib import Path
import statistics
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def world_helpers():
    spec = importlib.util.spec_from_file_location('factory_geometry', ROOT/'scripts/worlds/upgrade_factory.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def offset(element, delta):
    if element is None:
        raise ValueError('unknown explicitly named workshop part')
    pose = element.find('pose')
    if pose is None:
        pose = ET.SubElement(element, 'pose')
        pose.text = '0 0 0 0 0 0'
    values = list(map(float, pose.text.split()))
    pose.text = ' '.join(f'{v + (delta[i] if i < 3 else 0):.12g}' for i,v in enumerate(values))


def state(base, arm):
    return [float(base[0]), float(base[1]), math.remainder(base[2]-math.pi, 2*math.pi)] + list(arm)


def prepare(folder, spec_path):
    spec = yaml.safe_load(spec_path.read_text())
    world = ROOT/spec['base_world']
    metadata = ROOT/spec['base_metadata']
    if sha(world) != json.loads(metadata.read_text())['world_sha256']:
        raise ValueError('factory source and metadata identity mismatch')
    folder.mkdir(parents=True, exist_ok=False)
    (folder/'suite.yaml').write_bytes(spec_path.read_bytes())
    geometry = world_helpers()
    layouts = {}
    for name, settings in spec['layouts'].items():
        out = folder/'layouts'/name
        out.mkdir(parents=True)
        tree = ET.parse(world)
        w = tree.getroot().find('world')
        for model, delta in settings.get('model_offsets', {}).items():
            offset(w.find(f"model[@name='{model}']"), delta)
        for path, delta in settings.get('part_offsets', {}).items():
            model, part = path.split('/')
            candidates = [x for x in w.find(f"model[@name='{model}']").iter() if x.get('name') == part]
            if len(candidates) != 1:
                raise ValueError('ambiguous part: '+path)
            offset(candidates[0], delta)
        ET.indent(tree)
        wf = out/'factory.world'
        tree.write(wf,encoding='unicode',xml_declaration=True)
        meta = json.loads(metadata.read_text())
        meta.update(world_sha256=sha(wf), parent_world_sha256=sha(world),
                    version=meta['version']+'_'+name, layout_changes=settings,
                    collision_boxes=geometry.collision_boxes(w))
        mf = out/'factory.json'
        mf.write_text(json.dumps(meta,indent=2)+'\n')
        layouts[name] = {'world':str(wf.resolve()),'metadata':str(mf.resolve()),'sha256':sha(wf)}
    robot = yaml.safe_load((ROOT/'src/mm_bringup/config/robot.yaml').read_text())
    tasks = []
    for case in spec['cases']:
        out = folder/'tasks'/case['id']
        out.mkdir(parents=True)
        start = state(case['start_base'],case.get('start_arm',robot['display_arm']))
        goal = state(case['goal_base'],case.get('goal_arm',robot['display_arm']))
        (out/'start.json').write_text(json.dumps({'state':start,'steer':[0.]*4,'wheel_position':[0.]*4,
            'source':'declared synthetic benchmark state; not measured Gazebo state'},indent=2)+'\n')
        (out/'goal.json').write_text(json.dumps({'goal':goal},indent=2)+'\n')
        tasks.append({**case,'start_file':str((out/'start.json').resolve()),'goal_file':str((out/'goal.json').resolve()),'start_sha256':sha(out/'start.json'),'goal_sha256':sha(out/'goal.json')})
    frozen = {'schema_version':1,'scope':spec['scope'],'spec_sha256':sha(spec_path),
        'source_world_sha256':sha(world),'configuration':spec['configuration'],'layouts':layouts,'tasks':tasks,
        'development_seeds':spec['development_seeds'],'holdout_seeds':spec['holdout_seeds'],
        'generator_sha256':sha(Path(__file__)),'prepared_before_planning':True}
    (folder/'frozen_suite.json').write_text(json.dumps(frozen,indent=2)+'\n')
    return frozen


def run(folder, label, split, domain):
    frozen_file = folder/'frozen_suite.json'
    frozen = json.loads(frozen_file.read_text())
    out = folder/'runs'/label
    out.mkdir(parents=True,exist_ok=False)
    config = frozen['configuration']
    from start_gazebo import check_static_consumers
    identity = check_static_consumers(ROOT,[('risk_mm_runtime',['coupled_probe'])])
    (out/'code_identity.json').write_text(json.dumps(identity,indent=2)+'\n')
    report = {'scope':frozen['scope'],'frozen_suite_sha256':sha(frozen_file),'label':label,
        'split':split,'configuration':config,'attempts':[], 'evaluation_is_heldout':split=='holdout'}
    tasks = [x for x in frozen['tasks'] if x['split'] == split]
    if not tasks:
        raise ValueError('empty split')
    seeds = frozen['holdout_seeds'] if split=='holdout' else frozen['development_seeds']
    if split=='negative':
        seeds = [42]
    for task in tasks:
        layout = frozen['layouts'][task['layout']]
        if sha(task['start_file'])!=task['start_sha256'] or sha(task['goal_file'])!=task['goal_sha256']:
            raise ValueError('frozen task states changed')
        if sha(layout['world']) != layout['sha256']:
            raise ValueError('frozen layout changed')
        for seed in seeds:
            target = out/(task['id']+'_seed'+str(seed))
            command = [sys.executable,str(ROOT/'scripts/validation/test_coupled_planning.py'),
                '--world-file',layout['world'],'--world-metadata-file',layout['metadata'],
                '--start-file',task['start_file'],'--goal-file',task['goal_file'],
                '--report-dir',str(target),'--no-update-latest','--domain',str(domain),
                '--timeout-s',str(config['process_timeout_s']-10.),
                '--speeds',*[str(x) for x in config['speeds']],
                '--optimizer-budget-ms',str(config['optimizer_budget_ms']),
                '--search-seed',str(seed),'--time-profile','local','--stop-at-goal',
                '--external-four-wheel-validation','--arm-sampling','reachable',
                '--arm-extension-fraction',str(config['arm_extension_fraction']),
                '--arm-search-budget-ms',str(config['arm_search_budget_ms']),
                '--arm-soft-margin-m',str(config['arm_soft_margin_m'])]
            begin = time.monotonic()
            attempt = {'case':task['id'],'layout':task['layout'],'seed':seed,
                'expected_success':task.get('expected_success',True),'command':command}
            try:
                with (out/(target.name+'.log')).open('x') as log:
                    process = subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,
                        env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1'),start_new_session=True)
                    try:
                        returncode=process.wait(timeout=config['process_timeout_s'])
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid,signal.SIGTERM)
                        process.wait(timeout=5.)
                        raise
                attempt['returncode'] = returncode
                data_path = target/'validation.json'
                data = json.loads(data_path.read_text()) if data_path.exists() else {}
                for key in ('status','reason','candidate_generated','validation_passed','planning_validation_wall_s',
                            'search_wall_s','optimization_wall_s','source_check_wall_s','validation_wall_s'):
                    attempt[key] = data.get(key)
                attempt['status'] = attempt['status'] or 'failed_without_report'
                attempt['report_file'] = str(data_path)
            except subprocess.TimeoutExpired:
                attempt.update(status='timeout',reason='declared process timeout; retained partial output')
            attempt['process_wall_s'] = time.monotonic()-begin
            success = attempt.get('validation_passed') is True and attempt['status']=='passed'
            attempt['expectation_met'] = success if attempt['expected_success'] else (
                not success and 'collision' in (attempt.get('reason') or ''))
            report['attempts'].append(attempt)
            save_summary(out, report)
            print(json.dumps({k:attempt.get(k) for k in ('case','seed','status','reason','planning_validation_wall_s')}),flush=True)
    return report


def preflight(folder, domain):
    from ament_index_python.packages import get_package_share_directory as share, get_package_prefix
    frozen = json.loads((folder/'frozen_suite.json').read_text())
    out = folder/'geometry_preflight'
    out.mkdir(exist_ok=False)
    aggregate = []
    for name,layout in frozen['layouts'].items():
        states = []
        for task in frozen['tasks']:
            if task['layout'] != name:
                continue
            start=json.loads(Path(task['start_file']).read_text())['state']
            goal=json.loads(Path(task['goal_file']).read_text())['goal']
            states.extend([{'id':task['id']+'_start','position':start,'steer':[0.]*4,'wheel_position':[0.]*4},
                           {'id':task['id']+'_goal','position':goal,'steer':[0.]*4,'wheel_position':[0.]*4}])
        if not states:
            continue
        inputs={'world_file':layout['world'],'world_metadata_file':layout['metadata'],
            'robot_urdf_file':str(Path(share('rangermini_description'))/'urdf/rangermini_xarm6.urdf'),
            'robot_srdf_file':str(Path(share('rangermini_moveit_config'))/'config/rangermini_xarm6.srdf'),
            'collision_padding':.01,'batch_workers':4,'states':states}
        source=out/(name+'_input.yaml');target=out/(name+'_report.yaml')
        source.write_text(yaml.safe_dump(inputs))
        executable=Path(get_package_prefix('risk_mm_runtime'))/'lib/risk_mm_runtime/scene_state_probe'
        result=subprocess.run([str(executable),str(source),str(target)],
            env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1'),capture_output=True,text=True,timeout=30.)
        (out/(name+'.log')).write_text(result.stdout+result.stderr)
        report=yaml.safe_load(target.read_text())
        aggregate.append({'layout':name,'returncode':result.returncode,'report':str(target),'states':report.get('states',[])})
    (out/'summary.json').write_text(json.dumps(aggregate,indent=2)+'\n')
    print(json.dumps(aggregate,indent=2))


def save_summary(out, report):
    attempts = report['attempts']
    report['attempt_count'] = len(attempts)
    report['public_successes'] = sum(x.get('validation_passed') is True and x['status']=='passed' for x in attempts)
    report['expectations_met'] = sum(x['expectation_met'] for x in attempts)
    values = sorted(x['planning_validation_wall_s'] for x in attempts if x.get('validation_passed') is True and
                    x['status']=='passed' and x.get('planning_validation_wall_s') is not None)
    report['successful_response_s'] = {'n':len(values),'median':statistics.median(values) if values else None,
        'p95':values[max(0,math.ceil(.95*len(values))-1)] if values else None,'max':max(values) if values else None}
    report['status'] = 'passed' if report['expectations_met']==len(attempts) else 'incomplete_success'
    (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--suite-dir',type=Path,required=True)
    parser.add_argument('--prepare',action='store_true')
    parser.add_argument('--spec',type=Path,default=Path(__file__).with_name('fixtures')/'factory_generalization.yaml')
    parser.add_argument('--run-label')
    parser.add_argument('--geometry-only',action='store_true')
    parser.add_argument('--split',choices=['development','holdout','negative'],default='development')
    parser.add_argument('--domain',type=int,default=196)
    args = parser.parse_args()
    exit_code = 0
    if args.prepare:
        frozen = prepare(args.suite_dir.resolve(),args.spec.resolve())
        print(json.dumps({'prepared_tasks':len(frozen['tasks']),'layouts':len(frozen['layouts'])}))
    if args.run_label:
        result = run(args.suite_dir.resolve(),args.run_label,args.split,args.domain)
        exit_code = 0 if result['status'] == 'passed' else 1
    if args.geometry_only:
        preflight(args.suite_dir.resolve(),args.domain)
    if not args.prepare and not args.run_label and not args.geometry_only:
        parser.error('choose --prepare, --geometry-only or --run-label')
    return exit_code


if __name__=='__main__':
    raise SystemExit(main())
