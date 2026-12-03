from pathlib import Path
import sys,yaml,json
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/validation'))
from compile_factory_observations import source_check
r=ROOT/'reports/factory_constraints_20261202_01';out=r/'arm_refined_states';out.mkdir(exist_ok=False)
spec=yaml.safe_load((ROOT/'src/mm_bringup/config/observations_factory_constraints.yaml').read_text())
refs=[r/'full_under_tray_geometry',r/'lower_proxy_refined']
states=[];expected={}
for ref in refs:
 data=yaml.safe_load((ref/'source/states.yaml').read_text())
 states.extend(data['states'])
 mesh=yaml.safe_load((ref/('mesh.yaml' if ref.name=='full_under_tray_geometry' else 'mesh_report.yaml')).read_text())
 expected.update({x['id']:x for x in mesh['probes']})
actual=source_check(states,spec,out/'source',140)
rows=[]
for row in actual['states']:
 rows.append(dict(row,mesh_valid=expected[row['id']]['mesh_valid']))
old_source={}
for ref in refs:
 old=yaml.safe_load((ref/'source/report.yaml').read_text());old_source.update({x['id']:x for x in old['states']})
for row in rows:
 old=old_source[row['id']]
 if not old['valid'] and old.get('collision_type') in (2,3):assert not row['valid'],row
optimized=[x for x in rows if x['id'].startswith('optimized_')]
result={'status':'passed','scope':'same frozen nominal states, unchanged independent mesh reference; no continuous/path/execution claim',
 'count':len(rows),'source_valid_mesh_invalid':sum(x['valid'] and not x['mesh_valid'] for x in rows),
 'source_reject':sum(not x['valid'] for x in rows),'optimized_source_reject':sum(not x['valid'] for x in optimized),
 'optimized_mesh_reject':sum(not x['mesh_valid'] for x in optimized),'source_arm_refinement_queries':actual['source_arm_refinement_queries'],
 'source_arm_refinement_clearances':actual['source_arm_refinement_clearances'],'rows':rows}
result['checks']={'arm_refinement_consumed':result['source_arm_refinement_queries']>0,'optimized_frozen_states_clear':result['optimized_source_reject']==0,'mesh_collision_negative_states_preserved':result['source_valid_mesh_invalid']==0}
result['status']='passed' if all(result['checks'].values()) else 'failed'
(out/'report.json').write_text(json.dumps(result,indent=2)+'\n')
print({k:v for k,v in result.items() if k!='rows'})

raise SystemExit(0 if result["status"]=="passed" else 1)
