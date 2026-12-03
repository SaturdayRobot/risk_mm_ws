import subprocess,yaml,json,time,os,sys,re
from pathlib import Path
r=Path('/home/ubuntu/risk_mm_ws');d=r/'reports/gui_planning_repair_20261129_02';old=r/'reports/gui_planning_repair_20261129_01';label=sys.argv[1];rows=[]
cases=[('actual','baseline_params.yaml'),('frozen',old/'retained_time_frozen200/params.yaml'),('previous_actual',old/'retained_time_live200/params.yaml'),('south',old/'retained_time_south200/params.yaml'),('short',old/'retained_time_short80/params.yaml'),('blocked',old/'retained_time_blocked80/params.yaml')]
if '--actual-only' in sys.argv:cases=cases[:1]+cases[2:3]
for case,source in cases:
 out=d/(label+'_'+case);out.mkdir();p=yaml.safe_load((d/source if isinstance(source,str) else source).read_text());v=p['/**']['ros__parameters'];v['report_file']=str(out/'candidate.yaml');v['search.max_mani_search_time']=.2
 v['optimization.solve_budget_ms']=100. if '--budget100' in sys.argv else (2000. if '--budget2s' in sys.argv else 0.)
 (out/'params.yaml').write_text(yaml.safe_dump(p));begin=time.monotonic()
 try:
  with (out/'planning.log').open('x') as log:result=subprocess.run([str(r/'scripts/in_env'),str(r/'build/risk_mm_runtime/coupled_probe'),'--ros-args','--params-file',str(out/'params.yaml')],env=dict(os.environ,ROS_DOMAIN_ID='197',ROS_LOCALHOST_ONLY='1'),stdout=log,stderr=subprocess.STDOUT,timeout=180)
 except subprocess.TimeoutExpired:
  row={'case':case,'status':'timeout','runner_wall_s':time.monotonic()-begin,'expected_success':case!='blocked','expectation_met':False};rows.append(row);(d/(label+'_matrix.json')).write_text(json.dumps(rows,indent=2)+'\n');print(json.dumps(row),flush=True);continue
 row={'case':case,'returncode':result.returncode,'runner_wall_s':time.monotonic()-begin,'expected_success':case!='blocked'}
 if (out/'candidate.yaml').exists():
  z=yaml.safe_load((out/'candidate.yaml').read_text());row.update({k:z.get(k) for k in ['status','reason','source_validation','planning_wall_s','search_wall_s','optimization_wall_s','planning_validation_wall_s','validation_passed','validation_reason','time_scale','maximum_local_time_scale','optimization_budget_hit','duration_s']})
 row['refinement_stages']=[{'stage':int(a),'geometry_passed':b=='1','cost_evaluations':int(c),'optimization_cumulative_ms':float(t)} for a,b,c,t in re.findall(r'constraint refinement stage=(\d+) geometry_passed=(\d+) evaluations=(\d+) solve_ms=([\d.]+)',(out/'planning.log').read_text())]
 row['expectation_met']=(row.get('status')=='passed' and row.get('validation_passed') is True) if case!='blocked' else (row.get('status')=='failed' and 'goal' in row.get('reason','') and 'collision' in row.get('reason',''))
 rows.append(row);(d/(label+'_matrix.json')).write_text(json.dumps(rows,indent=2)+'\n');print(json.dumps(row),flush=True)
