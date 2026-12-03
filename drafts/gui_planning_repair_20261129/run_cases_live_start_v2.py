from pathlib import Path
import json,subprocess,time
r=Path('/home/ubuntu/risk_mm_ws');d=r/'reports/gui_planning_repair_20261129_01';world=r/'reports/gazebo_20261129_154012/inputs/selected_world';cases=[('north_live_v2_replay','north_exit_gui_goal.json',True),('north_live_v2_search200','north_exit_gui_goal.json',True),('north_live_v2_extension03','north_exit_gui_goal.json',True)]
summary={'scope':'frozen GUI-like stopped single-goal requests; offline full source/mesh/four-wheel validation only','cases':[]}
for name,goal,expected in cases:
 out=d/name
 command=[str(r/'scripts/in_env'),'python3',str(r/'scripts/validation/test_coupled_planning.py'),'--world-file',str(world/'s7_active_inspection_v1.world'),'--world-metadata-file',str(world/'s7_active_inspection_v1.json'),'--start-file',str(d/'live_start_full.json'),'--goal-file',str(d/goal),'--speeds','1','1.8','2','--arm-sampling','reachable','--arm-extension-fraction','.6','--arm-soft-margin-m','.08','--arm-search-budget-ms','80','--external-four-wheel-validation','--capture-diagnostics','--time-profile','local','--max-time-scale','8','--no-update-latest','--domain','197','--report-dir',str(out)]
 if 'search200' in name:command[command.index('--arm-search-budget-ms')+1]='200'
 if 'extension03' in name:command[command.index('--arm-extension-fraction')+1]='.3'
 begin=time.monotonic()
 with (d/(name+'.log')).open('x') as log:
  result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=195)
 row={'name':name,'expected_success':expected,'returncode':result.returncode,'runner_wall_s':time.monotonic()-begin,'command':command}
 p=out/'validation.json'
 if p.exists():
  data=json.loads(p.read_text())
  for key in ['status','reason','source_validation','validation_passed','validation_reason','raw_validation_reason','planning_wall_s','validation_wall_s','planning_validation_wall_s','duration_s','time_scale','maximum_local_time_scale','first_violation_constraint','candidate_generated','optimization_budget_hit']:
   row[key]=data.get(key)
 row['expectation_met']=(row.get('status')=='passed' and row.get('validation_passed') is True) if expected else (row.get('status')=='failed' and 'goal' in row.get('reason','') and 'collision' in row.get('reason',''))
 summary['cases'].append(row);(d/'matrix_live_start_full.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n');print(json.dumps(row,ensure_ascii=False),flush=True)
summary['status']='passed' if all(x['expectation_met'] for x in summary['cases']) else 'failed';(d/'matrix_live_start_full.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
