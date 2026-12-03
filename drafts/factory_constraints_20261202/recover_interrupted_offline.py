"""Recover only on-disk passed stages; never synthesize missing timing or success."""
from pathlib import Path
import json,yaml,hashlib,math
root=Path('/home/ubuntu/risk_mm_ws')
r=root/'reports/factory_constraints_20261202_01/offline_full_head_hull'
f=yaml.safe_load((r/'frozen_route_input.yaml').read_text())
start=json.loads((root/f['reference_start_file']).read_text())
report={k:v for k,v in f.items() if k not in ('reference_start_file','reference_first_goal_file','goals_in_base_link_heading','goal_order')}
report.update(status='interrupted_validated_prefix',origin=start['state'],segments=[],route_wall_s=None,
 recovery_scope='recovered from frozen inputs and original validation files; outer process elapsed time unavailable; not complete')
evidence=[]
boundary=start
for i,(name,goal) in enumerate(zip(f['goal_order'],f['goals_in_base_link_heading'])):
 d=r/f'{i+1:02d}_{name}';p=d/'run/validation.json'
 if not p.exists():break
 v=json.loads(p.read_text());actual_start=json.loads((d/'start.json').read_text());actual_goal=json.loads((d/'goal.json').read_text())['goal']
 assert v['status']=='passed' and v['validation_passed'] and v['returncode']==0
 assert actual_start==boundary and actual_goal==goal and v['task_start']==boundary['state'] and v['task_goal']==goal
 errors={}
 for key,label,limit in [('position','state',1e-6),('velocity','start_velocity',1e-6),('acceleration','start_acceleration',1e-5)]:
  errors['start_'+key+'_error_max']=max(abs(a-b) for a,b in zip(v['points'][0][key],boundary.get(label,[0.]*9)))
  assert errors['start_'+key+'_error_max']<=limit
 stage={k:val for k,val in v.items() if k in ('status','reason','planning_wall_s','search_wall_s','optimization_wall_s','source_check_wall_s','planning_validation_wall_s','planning_validation_timing_scope','validation_passed','validation_reason','validation_wall_s','validation_samples','terminal_position','terminal_velocity','terminal_acceleration','end_steer','end_wheel_position')}
 stage.update(index=i,name=name,moving_start=i>0,stop_at_goal=i==len(f['goal_order'])-1,
  wall_s=None,returncode=0,start=actual_start,goal=goal,report=str(p.relative_to(root)),**errors)
 report['segments'].append(stage)
 for src in [p,d/'start.json',d/'goal.json']:
  evidence.append({'path':str(src.relative_to(root)),'sha256':hashlib.sha256(src.read_bytes()).hexdigest()})
 boundary={'state':v['terminal_position'],'steer':v['end_steer'],'wheel_position':v['end_wheel_position'],
  'start_velocity':v['terminal_velocity'],'start_acceleration':v['terminal_acceleration'],'start_jerk':[0.]*9}
assert len(report['segments'])==33
out=r/'recovered_prefix.json';out.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
(r/'recovered_prefix_evidence.json').write_text(json.dumps({'status':'passed','stages':33,'files':evidence},indent=2)+'\n')
print('Recovered 33 passed stages; outer wall time remains null; final task not complete.')
