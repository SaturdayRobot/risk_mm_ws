#!/usr/bin/env python3
"""Freeze and validate the tobacco-workshop scene and ordered patrol."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import yaml
ROOT=Path(__file__).resolve().parents[2]

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text())
def state(base,arm):return [float(base[0]),float(base[1]),math.remainder(base[2]-math.pi,2*math.pi),*arm]

def prepare(out):
    out.mkdir(parents=True,exist_ok=False);inputs=out/'inputs';inputs.mkdir()
    for source in [ROOT/'src/mm_bringup/worlds/s8_factory_hall_v1.world',ROOT/'src/mm_bringup/worlds/s8_factory_hall_v1.json',ROOT/'src/mm_bringup/config/patrol_factory_hall.yaml',ROOT/'src/mm_bringup/config/robot.yaml']:
        shutil.copy2(source,inputs/source.name)
    world=inputs/'s8_factory_hall_v1.world';metadata=world.with_suffix('.json');meta=read(metadata)
    patrol=yaml.safe_load((inputs/'patrol_factory_hall.yaml').read_text());robot=yaml.safe_load((inputs/'robot.yaml').read_text());arm=robot['display_arm']
    if meta['world_sha256']!=sha(world) or patrol['world_sha256']!=sha(world):raise ValueError('world and task mismatch')
    origin=state(meta['patrol_origin_control'],arm);start=out/'origin.json';start.write_text(json.dumps({'state':origin,'steer':[0.]*4,'wheel_position':[0.]*4,'source':'declared start for offline validation; online return captures actual measured origin'},indent=2)+'\n')
    states=[{'id':'origin','position':origin,'steer':[0.]*4,'wheel_position':[0.]*4}]
    for goal in patrol['goals']:states.append({'id':goal['id'],'position':state(goal['base'],goal['arm']),'steer':[0.]*4,'wheel_position':[0.]*4})
    tasks=[]
    for task in meta['evaluation_tasks']:
        target=out/'tasks'/task['id'];target.mkdir(parents=True)
        s=state(task['start'],arm);g=state(task['goal'],arm)
        (target/'start.json').write_text(json.dumps({'state':s,'steer':[0.]*4,'wheel_position':[0.]*4},indent=2)+'\n');(target/'goal.json').write_text(json.dumps({'goal':g},indent=2)+'\n')
        tasks.append({**task,'start_file':str(target/'start.json'),'goal_file':str(target/'goal.json')})
        for suffix,p in [('start',s),('goal',g)]:states.append({'id':task['id']+'_'+suffix,'position':p,'steer':[0.]*4,'wheel_position':[0.]*4})
    geometry={'world_file':str(world),'world_metadata_file':str(metadata),'robot_urdf_file':str(ROOT/'src/description/rangermini_description/urdf/rangermini_xarm6.urdf'),'robot_srdf_file':str(ROOT/'src/rangermini_moveit_config/config/rangermini_xarm6.srdf'),'collision_padding':.01,'batch_workers':4,'states':states}
    (out/'geometry_input.yaml').write_text(yaml.safe_dump(geometry))
    frozen={'scope':'user-layout tobacco utility hall and full ordered patrol; engineering scale, known static world','world':str(world),'metadata':str(metadata),'patrol':str(inputs/'patrol_factory_hall.yaml'),'origin':str(start),'tasks':tasks,'speeds':[1.,1.8,2.],'search_seed':42,'optimizer_budget_ms':float(patrol['optimizer_budget_ms']),'arm_search_ms':12000.,'arm_fraction':.6,'arm_soft_margin':.08,'source_sha256':{str(p.relative_to(out)):sha(p) for p in inputs.iterdir()},'frozen_before_robot_tests':True}
    (out/'manifest.json').write_text(json.dumps(frozen,indent=2)+'\n');print(json.dumps({'frozen':str(out),'patrol_points':len(patrol['goals']),'geometry_states':len(states)}))

def guard(out):
    d=read(out/'manifest.json')
    for p,digest in d['source_sha256'].items():
        if sha(out/p)!=digest:raise ValueError('frozen input changed: '+p)
    from start_gazebo import check_static_consumers
    return d,check_static_consumers(ROOT)

def run_geometry(out,domain):
    d,code=guard(out);(out/'code_identity.json').write_text(json.dumps(code,indent=2)+'\n')
    result=subprocess.run([str(ROOT/'install/risk_mm_runtime/lib/risk_mm_runtime/scene_state_probe'),str(out/'geometry_input.yaml'),str(out/'geometry_report.yaml')],env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1'),capture_output=True,text=True,timeout=90)
    (out/'geometry.log').write_text(result.stdout+result.stderr)
    report=yaml.safe_load((out/'geometry_report.yaml').read_text());valid=report['status']=='completed' and report.get('rejected_states')==0
    print(json.dumps({'all_states_valid':valid,'accepted':report.get('accepted_states'),'rejected':report.get('rejected_states'),'invalid':[x for x in report.get('states',[]) if not x['valid']]}));return 0 if valid else 1

def run_route(out,label,domain):
    d,_=guard(out)
    segments=len(yaml.safe_load(Path(d['patrol']).read_text())['goals'])+1
    if not 0<=domain<=233-segments:raise ValueError('domain base must leave space for every serial route segment')
    target=out/label
    if target.exists():raise ValueError('retain earlier route attempt; choose new --label')
    command=[sys.executable,str(ROOT/'scripts/validation/test_patrol_offline.py'),'--start-file',d['origin'],'--patrol-file',d['patrol'],'--world-file',d['world'],'--world-metadata-file',d['metadata'],'--report-dir',str(target),'--domain-base',str(domain),'--speeds',*[str(x) for x in d['speeds']],'--search-seed',str(d['search_seed']),'--arm-sampling','reachable','--arm-extension-fraction',str(d['arm_fraction']),'--arm-soft-margin-m',str(d['arm_soft_margin']),'--arm-search-budget-ms',str(d['arm_search_ms']),'--timeout-s','120']
    with (out/(label+'.log')).open('x') as log:return subprocess.run(command,stdout=log,stderr=subprocess.STDOUT).returncode

def run_tasks(out,label,domain):
    d,_=guard(out);target=out/label;target.mkdir(exist_ok=False);rows=[]
    for task in d['tasks']:
        sub=target/task['id'];command=[sys.executable,str(ROOT/'scripts/validation/test_coupled_planning.py'),'--world-file',d['world'],'--world-metadata-file',d['metadata'],'--start-file',task['start_file'],'--goal-file',task['goal_file'],'--report-dir',str(sub),'--no-update-latest','--domain',str(domain),'--speeds',*[str(x) for x in d['speeds']],'--search-seed',str(d['search_seed']),'--optimizer-budget-ms',str(d.get('optimizer_budget_ms',5000.)),'--arm-sampling','reachable','--arm-extension-fraction',str(d['arm_fraction']),'--arm-soft-margin-m',str(d['arm_soft_margin']),'--arm-search-budget-ms',str(d['arm_search_ms']),'--stop-at-goal','--skip-time-scaling-regression','--external-four-wheel-validation','--time-profile','local','--timeout-s','120']
        with (target/(task['id']+'.log')).open('x') as log:r=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=140)
        report=read(sub/'validation.json');row={'id':task['id'],'returncode':r.returncode,**{k:report.get(k) for k in ['status','reason','candidate_generated','validation_passed','planning_validation_wall_s']}};rows.append(row);(target/'summary.json').write_text(json.dumps(rows,indent=2)+'\n');print(json.dumps(row),flush=True)
    return 0 if all(r['validation_passed'] and r['status']=='passed' for r in rows) else 1

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--report-dir',type=Path,required=True);parser.add_argument('--stage',choices=['prepare','geometry','route','tasks'],required=True);parser.add_argument('--label',default='attempt_1');parser.add_argument('--domain',type=int,default=130);a=parser.parse_args();out=a.report_dir.resolve()
    if a.stage=='prepare':prepare(out);return 0
    if a.stage=='geometry':return run_geometry(out,a.domain)
    if a.stage=='route':return run_route(out,a.label,a.domain)
    return run_tasks(out,a.label,a.domain)
if __name__=='__main__':raise SystemExit(main())
