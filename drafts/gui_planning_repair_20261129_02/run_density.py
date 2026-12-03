import subprocess,yaml,json,time,os
from pathlib import Path
r=Path('/home/ubuntu/risk_mm_ws');d=r/'reports/gui_planning_repair_20261129_02';rows=[]
for name,source in [('dense_actual','l1_actual'),('dense_previous','l1_previous_actual')]:
 out=d/name;out.mkdir();p=yaml.safe_load((d/source/'params.yaml').read_text());v=p['/**']['ros__parameters'];v['report_file']=str(out/'candidate.yaml');v['optimization.constrain_points_perPiece']=32;(out/'params.yaml').write_text(yaml.safe_dump(p));begin=time.monotonic()
 with (out/'planning.log').open('x') as log:result=subprocess.run([str(r/'scripts/in_env'),str(r/'build/risk_mm_runtime/coupled_probe'),'--ros-args','--params-file',str(out/'params.yaml')],env=dict(os.environ,ROS_DOMAIN_ID='197',ROS_LOCALHOST_ONLY='1'),stdout=log,stderr=subprocess.STDOUT,timeout=180)
 row={'case':name,'returncode':result.returncode,'runner_wall_s':time.monotonic()-begin}
 if (out/'candidate.yaml').exists():
  z=yaml.safe_load((out/'candidate.yaml').read_text());row.update({k:z.get(k) for k in ['status','reason','source_validation','planning_validation_wall_s','validation_passed','validation_reason','time_scale','maximum_local_time_scale','optimization_budget_hit','duration_s']})
 rows.append(row);(d/'density_matrix.json').write_text(json.dumps(rows,indent=2)+'\n');print(json.dumps(row),flush=True)
