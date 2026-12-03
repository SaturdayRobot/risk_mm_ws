#!/usr/bin/env python3
"""Combine verified physical observation goals with the retained factory route.

Output is a frozen task specification; route feasibility needs separate planning.
Transit targets carry the preceding observation arm state rather than cycling
unrelated joint presets. No ARM_FIRST posture or runtime fallback is created.
"""
import argparse
import copy
import json
import math
import os
import subprocess
from pathlib import Path
import yaml
from compile_factory_observations import ROOT,sha,source_check


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--observations',type=Path,required=True)
    p.add_argument('--spec',type=Path,default=ROOT/'src/mm_bringup/config/observations_factory_constraints.yaml')
    p.add_argument('--publish',action='store_true',help='publish state-checked tasks; path/execution status remains separate')
    p.add_argument('--report-dir',type=Path,required=True);p.add_argument('--domain',type=int,default=203)
    a=p.parse_args();out=a.report_dir.resolve();out.mkdir(parents=True)
    spec=yaml.safe_load(a.spec.read_text());obs=yaml.safe_load(a.observations.read_text())
    if obs['status']!='passed' or obs['spec_sha256']!=sha(a.spec) or obs['world_sha256']!=sha(Path(spec['world_file'])):
        raise ValueError('only all-passed same-world/same-spec observation goals may form a patrol')
    by={g['id']:g for g in obs['observations']};display=yaml.safe_load((ROOT/'src/mm_bringup/config/robot.yaml').read_text())['display_arm']
    base=yaml.safe_load((ROOT/'src/mm_bringup/config/patrol_factory_hall.yaml').read_text())
    def goal(name,xy,arm):return {'id':name,'base':[float(x) for x in xy],'arm':[float(q) for q in arm],
        'label':name,'description':'约束驱动移动巡检，采图不触发停车。'}
    def observation(name):return dict(goal(name,by[name]['base_control'],by[name]['arm']),observation_id=name)
    lower=[goal('lower_approach',[-1.5,-9.4,-math.pi/2],by['lower_valve']['arm']),
        observation('lower_valve'),observation('under_tray_gauge'),observation('lower_rear_panel'),
        goal('lower_exit',[-13.,-10.3,math.pi],by['lower_rear_panel']['arm'])]
    duct=[goal('duct_entry',[12.,-4.8,0.],by['duct_low_gauge']['arm']),
        observation('duct_low_gauge'),observation('duct_upper_instrument'),
        goal('duct_exit',[18.,-4.8,0.],by['duct_upper_instrument']['arm'])]
    upper=[goal('upper_entry',[-10.3,4.55,0.],by['upper_low_gauge']['arm']),
        observation('upper_low_gauge'),observation('upper_device_panel'),
        goal('upper_exit',[-4.3,4.65,0.],by['upper_device_panel']['arm'])]
    route=[];carry=list(display)
    inserts={'row4_west_approach':[goal('lower_transfer',[-13.,-10.3,0.],carry)]+lower,
             'row4_gap_6':duct,'row2_gap_4':upper+[
                 goal('upper_main_aisle_merge',[-2.,10.2,0.],by['upper_device_panel']['arm'])]}
    for old in base['goals']:
        if old['id'] in inserts:
            route.extend(inserts[old['id']]);carry=route[-1]['arm']
        route.append(goal(old['id'],old['base'],carry))
    origins={'full':[26.,-17.8,math.pi],'lower':[-13.,-10.3,0.],'duct':[11.,-4.8,0.],'upper':[-10.3,4.55,0.]}
    # The local upper mission begins with a through target ahead of its origin.
    missions={'full':route,'lower':lower[:-1]+[goal('lower_exit',[-15.,-10.3,math.pi],by['lower_rear_panel']['arm'])],
        'duct':duct[1:-1]+[goal('duct_exit',[18.5,-4.8,0.],by['duct_upper_instrument']['arm']),
            goal('duct_return_east',[20.,-3.,math.pi/2],by['duct_upper_instrument']['arm']),
            goal('duct_return_north',[18.,-2.6,math.pi],by['duct_upper_instrument']['arm']),
            goal('duct_return_west',[9.6,-2.6,math.pi],by['duct_upper_instrument']['arm']),
            goal('duct_return_prepare',[5.,-2.6,math.pi],display),
            goal('duct_return_turn',[1.,-3.7,-math.pi/2],display),
            goal('duct_return_entry',[5.,-4.8,0.],display)],
        'upper':upper[1:]+[goal('upper_return_turn',[0.,3.4,-math.pi/2],by['upper_device_panel']['arm']),
            goal('upper_return_east',[-3.,2.3,math.pi],by['upper_device_panel']['arm']),
            goal('upper_return_west',[-11.5,2.3,math.pi],by['upper_device_panel']['arm']),
            goal('upper_return_prepare',[-15.,2.3,math.pi],display),
            goal('upper_return_west_turn',[-19.,3.4,math.pi/2],display),
            goal('upper_return_entry',[-15.,4.55,0.],display)]}
    states=[]
    for name,goals in missions.items():
        for g in goals:
            b=g['base'];states.append({'id':name+'__'+g['id'],'position':b[:2]+[math.remainder(b[2]-math.pi,2*math.pi)]+g['arm']})
        b=origins[name];states.append({'id':name+'__origin','position':b[:2]+[math.remainder(b[2]-math.pi,2*math.pi)]+display})
    checks=source_check(states,spec,out/'source_gate',a.domain)
    probes=[{'id':s['id'],'base_model':s['position'][:3],'arm':s['position'][3:]} for s in states]
    mesh_spec={**spec,'probes':probes};mesh_spec.pop('observations',None)
    (out/'mesh_input.yaml').write_text(yaml.safe_dump(mesh_spec,sort_keys=False))
    with (out/'mesh.log').open('w') as log:
        subprocess.run(['ros2','run','risk_mm_runtime','observation_goal_probe',str(out/'mesh_input.yaml'),str(out/'mesh_report.yaml')],
            env=dict(os.environ,ROS_DOMAIN_ID=str(a.domain)),stdout=log,stderr=subprocess.STDOUT,check=True,timeout=120)
    mesh=yaml.safe_load((out/'mesh_report.yaml').read_text())
    if mesh['status']!='completed' or len(mesh['probes'])!=len(states):raise RuntimeError('incomplete mesh state audit')
    rejected=[dict(c,gate='source') for c in checks['states'] if not c['valid']]
    rejected.extend(dict(c,gate='mesh') for c in mesh['probes'] if not c['mesh_valid'])
    result={'status':'failed' if rejected else 'task_states_passed','scope':'offline task targets; no path/execution claim',
            'rejected':rejected,'world_sha256':obs['world_sha256'],'missions':{k:len(v) for k,v in missions.items()}}
    # Retain candidates on rejection; never replace an accepted task file.
    for name,goals in missions.items():
        task={k:copy.deepcopy(v) for k,v in base.items() if k!='goals'}
        task.update(world=Path(spec['world_file']).stem,world_sha256=obs['world_sha256'],goals=goals,
            observation_spec_sha256=sha(a.spec),nominal_origin_control=origins[name])
        (out/f'patrol_{name}.yaml').write_text(yaml.safe_dump(task,sort_keys=False,allow_unicode=True))
        b=origins[name];(out/f'start_{name}.json').write_text(json.dumps({'state':b[:2]+[math.remainder(b[2]-math.pi,2*math.pi)]+display,
            'steer':[0.]*4,'wheel_position':[0.]*4},indent=2)+'\n')
    if a.publish and not rejected:
        for name in missions:
            suffix='' if name=='full' else '_'+name
            destination=ROOT/f'src/mm_bringup/config/patrol_factory_constraints{suffix}.yaml'
            destination.write_bytes((out/f'patrol_{name}.yaml').read_bytes())
        metadata_file=Path(spec['world_metadata_file']);meta=json.loads(metadata_file.read_text())
        full=ROOT/'src/mm_bringup/config/patrol_factory_constraints.yaml'
        meta.update(patrol_waypoints_control=route,patrol_origin_control=origins['full'],
            constraint_patrol_status='task states checked; trajectories and execution checked separately',patrol_file_sha256=sha(full))
        metadata_file.write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n')
        result['published_task_files']=True
    (out/'report.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');print(json.dumps(result,ensure_ascii=False))
    return 1 if rejected else 0

if __name__=='__main__':raise SystemExit(main())
