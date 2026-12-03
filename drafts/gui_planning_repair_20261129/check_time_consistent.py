from pathlib import Path
import subprocess,yaml,json,time,os
r=Path('/home/ubuntu/risk_mm_ws');d=r/'reports/gui_planning_repair_20261129_01';rows=[]
cases=[('time_consistent_live80','north_live_v2_replay',None),('time_consistent_frozen80','north_path_consistent',None),('time_consistent_south80','south_path_consistent',None),('time_consistent_short80','short_path_consistent',None),('time_consistent_blocked80','blocked_goal_path_consistent',None),('time_consistent_standard80','north_live_v2_replay',r/'reports/gazebo_headless_20261129_163914/coupled/coupled_1/request.yaml')]
for name,source,request in cases:
 out=d/name;out.mkdir();p=yaml.safe_load((d/source/'params.yaml').read_text());v=p['/**']['ros__parameters'];v['search.manipulator_task_bias_probability']=0.;v['search.manipulator_task_window_rad']=.5;v['report_file']=str(out/'candidate.yaml')
 if request:
  z=yaml.safe_load(request.read_text());v['task_start']=z['start']['state'];v['task_start_steer']=z['start']['steer'];v['task_start_wheel_position']=z['start']['wheel_position']
 (out/'params.yaml').write_text(yaml.safe_dump(p));begin=time.monotonic()
 with (out/'planning.log').open('x') as log: result=subprocess.run([str(r/'scripts/in_env'),str(r/'build/risk_mm_runtime/coupled_probe'),'--ros-args','--params-file',str(out/'params.yaml')],env=dict(os.environ,ROS_DOMAIN_ID='197',ROS_LOCALHOST_ONLY='1'),stdout=log,stderr=subprocess.STDOUT,timeout=180)
 row={'name':name,'returncode':result.returncode,'runner_wall_s':time.monotonic()-begin,'scope':'isolated newly built probe, production consumers not yet rebuilt'}
 if (out/'candidate.yaml').exists():
  z=yaml.safe_load((out/'candidate.yaml').read_text());row.update({k:z.get(k) for k in ['status','reason','source_validation','planning_validation_wall_s','validation_passed','validation_reason','time_scale','maximum_local_time_scale','optimization_budget_hit']})
 rows.append(row);(d/'time_consistent_checks.json').write_text(json.dumps(rows,indent=2)+'\n');print(json.dumps(row),flush=True)
