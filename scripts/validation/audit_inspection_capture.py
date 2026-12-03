#!/usr/bin/env python3
"""Verify actual moving images against calibrated physical observation tasks.

The C++ geometry evaluator checks camera pose, complete mesh, calibrated field
of view and five visibility rays. This does not evaluate defect recognition or
prove visibility of every pixel in a continuous image patch.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import subprocess
import yaml
from compile_factory_observations import ROOT,sha


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--session',type=Path,required=True)
    p.add_argument('--spec',type=Path,default=ROOT/'src/mm_bringup/config/observations_factory_constraints.yaml')
    p.add_argument('--compare-display-arm',action='store_true',help='paired fixed-display-arm counterfactual at the same measured base and wheel states')
    p.add_argument('--tasks',nargs='+',help='explicit subset; default is every observation declared by this patrol');
    p.add_argument('--mission-validation',type=Path,help='completed actual patrol validation; default is the latest numbered attempt in this session');p.add_argument('--report-dir',type=Path,required=True)
    p.add_argument('--domain',type=int,default=203);a=p.parse_args()
    session=json.loads(a.session.read_text());folder=Path(session['report_dir']);out=a.report_dir.resolve();out.mkdir(parents=True)
    spec=yaml.safe_load(a.spec.read_text());selected=session['selected_inputs']
    if sha(Path(selected['world_file']))!=sha(Path(spec['world_file'])):raise ValueError('actual session and observation world differ')
    tasks={t['id']:t for t in spec['observations']}
    patrol=yaml.safe_load(Path(selected['patrol_file']).read_text())
    declared=list(dict.fromkeys(g['observation_id'] for g in patrol['goals'] if 'observation_id' in g))
    if a.tasks is None:a.tasks=declared
    if not a.tasks or any(t not in declared for t in a.tasks):raise ValueError('observations must be declared by the selected patrol')
    attempts=list(folder.glob('patrol_validation_*.json'))
    validation=a.mission_validation or (max(attempts,key=lambda p:int(p.stem.rsplit('_',1)[1])) if attempts else None)
    if validation is None:raise ValueError('actual patrol validation and measured trace required for mission association')
    mission=json.loads(validation.read_text())
    if mission.get('status')!='passed' or not mission.get('execution_started') or not mission.get('execution_completed'):
        raise ValueError('a completed actual patrol is required; failed attempts are not replaced with earlier successes')
    trace=[json.loads(line) for line in Path(mission['trace_file']).read_text().splitlines()]
    times=[r['ros_s'] for r in trace if r['mission_id']==mission['mission_id']]
    if not times:raise ValueError('missing measured execution window for the specified mission')
    first,last=min(times),max(times)
    if any(t not in tasks for t in a.tasks):raise ValueError('unknown observation task')
    frames=[]
    for manifest in sorted((folder/'images').glob('capture_*/frames.jsonl')):
        for line in manifest.read_text().splitlines():
            r=json.loads(line);r['file']=str(manifest.parent/r['image']);frames.append(r)
    session_frames=frames
    frames=[f for f in session_frames if first<=int(f['image_stamp_ns'])*1e-9<=last]
    evaluations=[];references={};rejected=0
    for task_id in a.tasks:
        task=tasks[task_id];nominal=task['base_control'];extent=task['base_region_half_width_m']
        # All recorded frames in the viewing region are considered; do not
        # choose images by a post-hoc visual impression or enlarge view limits.
        for index,frame in enumerate(frames):
            xyz=frame['base_xyz']
            if abs(xyz[0]-nominal[0])>extent[0]+.02 or abs(xyz[1]-nominal[1])>extent[1]+.02:continue
            if not frame['moving'] or frame['capture_stop_requested']:continue
            image_ns=int(frame['image_stamp_ns'])
            if any(not 0<=image_ns-int(frame[k])<=150000000 for k in ('joint_stamp_ns','odom_stamp_ns')):
                rejected+=1;continue
            if not Path(frame['file']).is_file():raise ValueError('manifest image missing')
            x,y,z,w=map(float,frame['base_quaternion_xyzw']);norm=math.sqrt(x*x+y*y+z*z+w*w)
            if abs(norm-1)>1e-3:raise ValueError('invalid actual root quaternion')
            roll=math.atan2(2*(w*x+y*z),1-2*(x*x+y*y));pitch=math.asin(max(-1.,min(1.,2*(w*y-z*x))))
            yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
            joints=dict(zip(frame['joint_names'],frame['joint_position']))
            steer=[joints['joint_steer_'+s] for s in ('fl','fr','rl','rr')]
            wheels=[joints['joint_wheel_'+s] for s in ('fl','fr','rl','rr')]
            key=f'{task_id}__{index}';references[key]=frame
            evaluations.append({'id':key,'observation_id':task_id,'task':task,'base_model':xyz[:2]+[yaw],
                'root_height_roll_pitch':[xyz[2],roll,pitch],'arm':frame['arm_position_rad'],'steer':steer,'wheels':wheels})
    original_count=len(evaluations)
    if a.compare_display_arm:
        display=yaml.safe_load((folder/'inputs/mm_bringup/config/robot.yaml').read_text())['display_arm']
        for sample in list(evaluations):
            fixed=copy.deepcopy(sample);fixed['id']+='__fixed';fixed['arm']=display
            references[fixed['id']]=references[sample['id']];evaluations.append(fixed)
    data={k:v for k,v in spec.items() if k!='observations'};data.update(evaluations=evaluations)
    (out/'input.yaml').write_text(yaml.safe_dump(data,sort_keys=False))
    with (out/'geometry.log').open('w') as log:
        subprocess.run(['ros2','run','risk_mm_runtime','observation_goal_probe',str(out/'input.yaml'),str(out/'geometry.yaml')],
            env=dict(os.environ,ROS_DOMAIN_ID=str(a.domain)),stdout=log,stderr=subprocess.STDOUT,check=True,timeout=180)
    checked=yaml.safe_load((out/'geometry.yaml').read_text())
    if checked['status']!='completed' or len(checked.get('evaluations') or [])!=len(evaluations):raise RuntimeError('incomplete image geometry evaluation')
    passed={t:[] for t in a.tasks}
    fixed_counts={t:{'checked':0,'valid':0,'reasons':{}} for t in a.tasks}
    for r in checked.get('evaluations') or []:
        if r['id'].endswith('__fixed'):
            c=fixed_counts[r['observation_id']];c['checked']+=1;c['valid']+=bool(r['valid'])
            if not r['valid']:c['reasons'][r['reason']]=c['reasons'].get(r['reason'],0)+1
            continue
        if r['valid']:
            f=references[r['id']];passed[r['observation_id']].append({'image':f['file'],'image_stamp_ns':f['image_stamp_ns'],
                'linear_speed_m_s':f['linear_speed_m_s'],'yaw_rate_rad_s':f['yaw_rate_rad_s'],
                'range_m':r['range_m'],'incidence_rad':r['incidence_rad']})
    result={'status':'passed' if all(passed.values()) else 'failed','scope':__doc__,
        'world_sha256':sha(Path(spec['world_file'])),'spec_sha256':sha(a.spec),'session':str(a.session),
        'recorded_frames':len(session_frames),'execution_window_frames':len(frames),
        'mission_validation':str(validation),'mission_id':mission['mission_id'],'execution_window_ros_s':[first,last],
        'moving_frames_in_execution_window':sum(bool(f['moving']) for f in frames),
        'past_state_association_max_age_ms':{key: max([0.]+[(int(f['image_stamp_ns'])-int(f[key]))/1e6 for f in frames]) for key in ('odom_stamp_ns','joint_stamp_ns')},
        'association_scope':'bounded-age past states; no image-time interpolation or uncertainty certificate',
        'candidate_moving_frames':original_count,'stale_rejected':rejected,
        'valid_moving_observations':passed,'capture_stop_requested':any(f['capture_stop_requested'] for f in frames)}
    if a.compare_display_arm:
        result['fixed_display_arm_comparison']={'scope':'same actual base/attitude/wheel states; not infeasibility of every fixed-arm base route',
            'tasks':fixed_counts}
    (out/'report.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'status':result['status'],'valid_moving_frames':{k:len(v) for k,v in passed.items()}}))
    return 0 if result['status']=='passed' else 1

if __name__=='__main__':raise SystemExit(main())
