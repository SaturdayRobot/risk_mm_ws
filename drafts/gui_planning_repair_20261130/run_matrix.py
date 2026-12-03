import subprocess,yaml,json,time,os,sys,re
from pathlib import Path
r=Path('/home/ubuntu/risk_mm_ws');d=r/'reports/gui_planning_repair_20261130_01';prior=r/'reports/gui_planning_repair_20261129_02';old=r/'reports/gui_planning_repair_20261129_01';sys.path.insert(0,str(r/'scripts/validation'))
from start_gazebo import check_static_consumers
check_static_consumers(r,[('risk_mm_runtime',['coupled_probe'])])
loader=getattr(yaml,'CSafeLoader',yaml.SafeLoader);label=sys.argv[1];budget=float(sys.argv[2]);rows=[];overrides=json.loads(sys.argv[3]) if len(sys.argv)>3 else {}
cases=[('actual',prior/'baseline_params.yaml',True),('previous_actual',prior/'edges_abi_previous_actual/params.yaml',True),('frozen',old/'retained_time_frozen200/params.yaml',True),('south',old/'retained_time_south200/params.yaml',True),('short',old/'retained_time_short80/params.yaml',True),('blocked',old/'retained_time_blocked80/params.yaml',False)]
cases.sort(key=lambda row:row[0]!='frozen')
for case,source,positive in cases:
 out=d/(label+'_'+case);out.mkdir();p=yaml.load(source.read_text(),Loader=loader);v=p['/**']['ros__parameters'];v['search.max_mani_search_time']=budget/1000.;v.update(overrides);v['report_file']=str(out/'candidate.yaml');(out/'params.yaml').write_text(yaml.safe_dump(p));begin=time.monotonic()
 try:
  with (out/'planning.log').open('x') as log:z=subprocess.run([str(r/'scripts/in_env'),str(r/'install/risk_mm_runtime/lib/risk_mm_runtime/coupled_probe'),'--ros-args','--params-file',str(out/'params.yaml')],env=dict(os.environ,ROS_DOMAIN_ID='197',ROS_LOCALHOST_ONLY='1'),stdout=log,stderr=subprocess.STDOUT,timeout=180)
  row={'case':case,'expected_success':positive,'returncode':z.returncode,'runner_wall_s':time.monotonic()-begin,'arm_search_budget_ms':budget}
  if (out/'candidate.yaml').exists():
   c=yaml.load((out/'candidate.yaml').read_text(),Loader=loader);row.update({k:c.get(k) for k in ['status','reason','source_validation','planning_wall_s','search_wall_s','optimization_wall_s','source_check_wall_s','cost_evaluations','validation_wall_s','planning_validation_wall_s','validation_passed','validation_reason','time_scale','maximum_local_time_scale','optimization_budget_hit','duration_s']})
  else:row.update(status='crashed' if z.returncode<0 else 'failed',reason='no candidate report; see planning.log')
 except subprocess.TimeoutExpired:row={'case':case,'status':'timeout','expected_success':positive,'runner_wall_s':time.monotonic()-begin,'arm_search_budget_ms':budget}
 row['expectation_met']=(row.get('status')=='passed' and row.get('validation_passed') is True) if positive else (row.get('status')=='failed' and 'goal' in row.get('reason','') and 'collision' in row.get('reason',''))
 rows.append(row);(d/(label+'_matrix.json')).write_text(json.dumps(rows,indent=2)+'\n');print(json.dumps(row),flush=True)
