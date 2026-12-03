#!/usr/bin/env python3
"""Compile inspection states with the C++ camera solver and original geometry gate.

This is offline task preparation. No motion commands are published. Feasible
states do not establish that the robot can enter or leave a work area.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import yaml
from ament_index_python.packages import get_package_share_directory as share
from mm_model.description import load_model

ROOT=Path(__file__).resolve().parents[2]

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def source_check(states,spec,out,domain):
    out.mkdir(parents=True)
    bringup=Path(share('mm_bringup'))
    params=yaml.safe_load((bringup/'config/remani.yaml').read_text())['/**']['ros__parameters']
    params.update(yaml.safe_load((bringup/'config/coupled_execution.yaml').read_text())['/**']['ros__parameters'])
    params.update(load_model(Path(spec['robot_urdf_file'])))
    params['mm.planning_frame_yaw_in_base_rad']=math.pi
    for key in ('world_file','world_metadata_file','robot_urdf_file','robot_srdf_file'):params[key]=spec[key]
    params.update({'grid_map.external_snapshots':True,'probe.source_states_file':str((out/'states.yaml').resolve()),'report_file':str((out/'report.yaml').resolve())})
    (out/'states.yaml').write_text(yaml.safe_dump({'world_sha256':sha(Path(spec['world_file'])),
        'urdf_sha256':sha(Path(spec['robot_urdf_file'])),'states':states},sort_keys=False))
    (out/'params.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
    with (out/'probe.log').open('w') as log:
        subprocess.run(['ros2','run','risk_mm_runtime','coupled_probe','--ros-args','--params-file',str(out/'params.yaml')],
            env=dict(os.environ,ROS_DOMAIN_ID=str(domain)),stdout=log,stderr=subprocess.STDOUT,check=True,timeout=120)
    result=yaml.safe_load((out/'report.yaml').read_text())
    if result['status']!='completed' or len(result['states'])!=len(states):raise RuntimeError('incomplete source gate report')
    return result

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--spec',type=Path,default=ROOT/'src/mm_bringup/config/observations_factory_constraints.yaml')
    p.add_argument('--goals-report',type=Path,help='reuse a frozen C++ report instead of solving again')
    p.add_argument('--report-dir',type=Path,required=True);p.add_argument('--domain',type=int,default=203)
    args=p.parse_args();out=args.report_dir.resolve();out.mkdir(parents=True,exist_ok=False)
    spec=yaml.safe_load(args.spec.read_text());(out/'spec.yaml').write_text(yaml.safe_dump(spec,sort_keys=False))
    goals=out/'camera_goals.yaml'
    if args.goals_report:goals.write_bytes(args.goals_report.read_bytes())
    else:
        with (out/'camera_solver.log').open('w') as log:
            subprocess.run(['ros2','run','risk_mm_runtime','observation_goal_probe',str(args.spec.resolve()),str(goals)],
                env=dict(os.environ,ROS_DOMAIN_ID=str(args.domain)),stdout=log,stderr=subprocess.STDOUT,check=True,timeout=180)
    data=yaml.safe_load(goals.read_text())
    if data.get('spec_sha256')!=sha(args.spec):raise RuntimeError('camera report observation specification mismatch')
    if data['world_sha256']!=sha(Path(spec['world_file'])) or data['urdf_sha256']!=sha(Path(spec['robot_urdf_file'])):
        raise RuntimeError('camera report world/URDF identity mismatch')
    if [t['id'] for t in data['observations']]!=[t['id'] for t in spec['observations']]:raise RuntimeError('observation task order mismatch')
    states=[];candidates={}
    for task in data['observations']:
        for i,c in enumerate(task.get('candidates') or []):
            key=f"{task['id']}__{i}";b=c['base_control']
            states.append({'id':key,'position':b[:2]+[math.remainder(b[2]-math.pi,2*math.pi)]+c['arm']});candidates[key]=c
    gate=source_check(states,spec,out/'source_gate',args.domain)
    selected=[];counts={t['id']:0 for t in spec['observations']}
    for check in gate['states']:
        if check['valid']:counts[check['id'].split('__')[0]]+=1
    for task in spec['observations']:
        legal=[candidates[c['id']] for c in gate['states'] if c['valid'] and c['id'].split('__')[0]==task['id']]
        if legal:
            nominal=task['base_control']
            # Prefer the declared central viewing region; deterministic offline
            # selection among physically verified goals, not planner fallback.
            c=min(legal,key=lambda c:sum((c['base_control'][j]-nominal[j])**2 for j in range(3)))
            selected.append(dict(c,id=task['id'],target=task['target'],normal=task['normal'],source_valid=True))
    result={'status':'passed' if len(selected)==len(spec['observations']) else 'failed',
        'scope':'offline observation goals; no trajectory or execution claim','world_sha256':data['world_sha256'],
        'urdf_sha256':data['urdf_sha256'],'spec_sha256':sha(args.spec),'valid_candidates':counts,'observations':selected}
    (out/'selected_observations.yaml').write_text(yaml.safe_dump(result,sort_keys=False))
    print(json.dumps({k:v for k,v in result.items() if k!='observations'}));return 0 if result['status']=='passed' else 1

if __name__=='__main__':raise SystemExit(main())
