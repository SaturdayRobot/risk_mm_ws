from pathlib import Path
import subprocess,yaml,json,time,os
r=Path('/home/ubuntu/risk_mm_ws');d=r/'reports/gui_planning_repair_20261129_01';rows=[]
for name,weight in [('retained_live_penalty10000',200000000.)]:
 out=d/name;out.mkdir();p=yaml.safe_load((d/'north_live_v2_search200/params.yaml').read_text());v=p['/**']['ros__parameters'];v['optimization.weight_obstacle']=weight;v['optimization.solve_budget_ms']=1000.;
 for key in ['optimization.weight_base_feasibility','optimization.weight_manipulator_self','optimization.weight_manipulator_feasibility']:v[key]*=10000.
 v['report_file']=str(out/'candidate.yaml');(out/'params.yaml').write_text(yaml.safe_dump(p));begin=time.monotonic()
 with (out/'planning.log').open('x') as log: result=subprocess.run([str(r/'scripts/in_env'),str(r/'build/risk_mm_runtime/coupled_probe'),'--ros-args','--params-file',str(out/'params.yaml')],env=dict(os.environ,ROS_DOMAIN_ID='197',ROS_LOCALHOST_ONLY='1'),stdout=log,stderr=subprocess.STDOUT,timeout=180)
 row={'name':name,'weight':weight,'returncode':result.returncode,'runner_wall_s':time.monotonic()-begin}
 if (out/'candidate.yaml').exists():
  z=yaml.safe_load((out/'candidate.yaml').read_text());row.update({k:z.get(k) for k in ['status','reason','source_validation','planning_validation_wall_s','validation_passed','validation_reason','time_scale','maximum_local_time_scale','optimization_budget_hit']})
 rows.append(row);(d/'retained_penalty_checks.json').write_text(json.dumps(rows,indent=2)+'\n');print(json.dumps(row),flush=True)
