from pathlib import Path
import argparse, json, yaml, math, subprocess
p=argparse.ArgumentParser();p.add_argument('--route',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
a.output.mkdir(parents=True)
r=Path('/home/ubuntu/risk_mm_ws');origin=json.loads((r/'reports/active_world_speed_20261129_01/reference_start.json').read_text())['state'];fixture=yaml.safe_load((r/'reports/active_world_speed_20261129_01/endpoint_input.yaml').read_text());fixture['states']=[];metrics=[]
for folder in sorted(a.route.glob('[0-9][0-9]_*')):
 path=folder/'run/validation.json'
 if not path.exists():continue
 data=json.loads(path.read_text())
 if data.get('status')!='passed':continue
 points=data['points'];count=0
 for k,point in enumerate(points):
  if k%3 and k!=len(points)-1:continue
  original=point['position'];variants={'coordinated':original,'fixed_arm':original[:3]+origin[3:],'q1_only':original[:4]+origin[4:]}
  for name,state in variants.items():
   fixture['states'].append(dict(id=f'{folder.name}:{k}:{name}',position=state,steer=[0.]*4,wheel_position=[0.]*4))
  count+=1
 ranges=[max(v['position'][j] for v in points)-min(v['position'][j] for v in points) for j in range(3,9)]
 metrics.append(dict(segment=folder.name,comparison_samples=count,duration_s=data['duration_s'],planning_validation_ms=1000*data['planning_validation_wall_s'],joint_range_rad=ranges,max_base_speed_m_s=max(math.hypot(v['velocity'][0],v['velocity'][1]) for v in points),max_yaw_rad_s=max(abs(v['velocity'][2]) for v in points),max_arm_speed_rad_s=max(abs(v['velocity'][j]) for v in points for j in range(3,9))))
(a.output/'paired_input.yaml').write_text(yaml.safe_dump(fixture,sort_keys=False))
subprocess.run([str(r/'install/risk_mm_runtime/lib/risk_mm_runtime/scene_state_probe'),str(a.output/'paired_input.yaml'),str(a.output/'paired_result.yaml')],check=True)
rows=yaml.safe_load((a.output/'paired_result.yaml').read_text())['states'];groups={}
for row in rows:
 segment,idx,variant=row['id'].split(':');groups.setdefault((segment,idx),{})[variant]=row
summary={'scope':'discrete same-base comparison; zero wheel/steer assumption for all variants; no universal path impossibility or continuous-safety claim','segments':metrics,'paired_states':len(groups),'coordinated_collisions':0,'fixed_arm_collisions':0,'q1_only_collisions':0,'collision_reasons':{}}
for key,group in groups.items():
 for variant in ('coordinated','fixed_arm','q1_only'):
  if not group[variant]['valid']:
   counter={'coordinated':'coordinated_collisions','fixed_arm':'fixed_arm_collisions','q1_only':'q1_only_collisions'}[variant];summary[counter]+=1
   reason=group[variant]['reason'];summary['collision_reasons'][reason]=summary['collision_reasons'].get(reason,0)+1
(a.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
