"""Rebuild evidence summary from explicit frozen reports; never infer completion."""
from pathlib import Path
from datetime import datetime
from zoneinfo import ZoneInfo
import json
import statistics
import hashlib
import argparse

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'reports/factory_constraints_20261202_01'
def read(path):
    return json.loads(Path(path).read_text())
def evidence(name):
    return str((OUT/name).relative_to(ROOT))
def summary_stats(values):
    v=sorted(values);p=.95*(len(v)-1);i=int(p)
    return {'count':len(v),'p50':statistics.median(v),'p95':v[i]+(p-i)*(v[min(i+1,len(v)-1)]-v[i]),
            'max':max(v),'below_1s':sum(x<1. for x in v)}

parser=argparse.ArgumentParser()
parser.add_argument('--session',default='actual_full_main_merge_session.json')
parser.add_argument('--offline',default='offline_full_main_merge/route_validation.json')
parser.add_argument('--capture',default='capture_full_main_merge/report.json')
parser.add_argument('--consistency',default='main_merge_install_consistency.json')
parser.add_argument('--cleanup',default='full_main_merge_cleanup.json')
parser.add_argument('--arm-geometry')
args=parser.parse_args()
session=read(OUT/args.session)
folder=Path(session['report_dir'])
actual_path=folder/'patrol_validation_1.json'
if not actual_path.exists():
    raise SystemExit('Actual verification still pending; no final summary written.')
actual=read(actual_path)
capture_path=OUT/args.capture
capture=read(capture_path) if capture_path.exists() else None
geometry=read(OUT/'geometry_main_merge/geometry.json')
installation=read(OUT/args.consistency)
offline=read(OUT/args.offline)
states=read(OUT/'arm_refined_states/report.json')
arm_geometry=read(OUT/args.arm_geometry) if args.arm_geometry else None
engineering_ok=(actual.get('status')=='passed' and actual.get('execution_completed') and
                capture is not None and capture['status']=='passed' and geometry['status']=='passed' and
                installation['status']=='passed' and offline['status']=='all_segments_offline_validated')
offline_first=read(ROOT/offline['segments'][0]['report'])
actual_signatures=sorted(set(v['task_model_signature'] for v in actual.get('mission',{}).get('segments',[])))
identity_match=actual_signatures==[offline_first['model_signature']]
engineering_ok=engineering_ok and identity_match
if arm_geometry:
    engineering_ok=engineering_ok and arm_geometry['status']=='passed' and Path(arm_geometry['mission_validation']).resolve()==actual_path.resolve()
result={
 'updated_at':datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(timespec='seconds'),
 'status':'partial_research_implementation',
 'engineering_validation_status':'passed' if engineering_ok else 'not_complete',
 'scope':'current static-world COUPLED engineering baseline; not complete chapter-3 adaptive predictive switching',
 'world':{k:geometry[k] for k in ['world_sha256','collision_boxes','models','task_count','observation_tasks','parent_boxes_preserved','declared_parent_changes','added_collision_boxes']},
 'current_source_install_evidence':evidence(args.consistency),
 'geometry_audit':evidence('geometry_main_merge/geometry.json'),
 'geometry_metadata_equivalence':evidence('main_merge_metadata_equivalence.json'),
 'state_refinement':{k:v for k,v in states.items() if k not in ('rows',)},
 'state_refinement_evidence':evidence('arm_refined_states/report.json'),
 'offline':{'status':offline['status'],'segments':len(offline['segments']),
            'reused_prefix_segments':offline.get('reused_prefix_segments',0),
            'timing_seconds':summary_stats([x['planning_validation_wall_s'] for x in offline['segments']]),
            'scope':offline['scope'],
            'report':evidence(args.offline)},
 'actual':{'status':actual['status'],'execution_started':actual.get('execution_started',False),
           'execution_completed':actual.get('execution_completed',False),'reason':actual.get('reason'),
           'scope':actual['scope'],'report':str(actual_path.relative_to(ROOT)),
           'planning_validation_ms':actual.get('planning_validation_ms'),
           'measured_summary':actual.get('measured_summary')},
 'moving_observation':{'status':capture['status'] if capture else 'not_audited',
                       'report':evidence(args.capture) if capture else None},
 'identity_alignment':{'offline':offline_first['model_signature'],'actual':actual_signatures,'matched':identity_match},
 'contact_mesh_assets':session.get('contact_mesh_assets',{}),
 'actual_code_identity_file':session['code_identity_file'],
 'head_contact_geometry_evidence':[evidence('head_hull_contact_fixture_press/report.json'),evidence('head_contact_model_checks/report.json')],
 'steering_stop_evidence':[evidence('steering_reserve_model_checks/report.json'),evidence('steering_reserve_bounds_checks/report.yaml')],
 'continuous_safety_claim':False,
 'complete_chapter3_controller_implemented':False,
 'remaining_work':[
  'complete C++ ARM_FIRST with measured phase confirmation',
  'actuator-response identification and bounded state/parameter estimation',
  'robust self-collision and inter-sample path coverage for conversion',
  'nonempty whole-robot holding and continuation sets with valid feedback',
  'predictive mode/timing choice, fixed completion deadline and actual adaptive feedback',
  'author chapter-4 complexity scheduling provenance, implementation and controlled ablations',
  'include geometry-affecting metadata in scene identity',
  'same-version GUI clicks/STOP, repeated runs and preregistered held-out layouts',
  'joint-speed feedback/position-difference consistency'],
 'thesis_mapping':str((ROOT/'docs/references/论文方法与程序仿真对应及后续实施方案.md').relative_to(ROOT)),
 'failures_preserved':[
  evidence('offline_lower_1/route_validation.json'),
  evidence('offline_full_equipment/route_validation.json'),
  evidence('offline_full_arm_equipment/route_validation.json'),
  evidence('offline_full_arm_resume/route_validation.json'),
  evidence('offline_lower_head_hull/route_validation.json'),
  str((ROOT/'reports/gazebo_headless_20261202_121421/patrol_validation_1.json').relative_to(ROOT)),
  str((ROOT/'reports/gazebo_headless_20261202_153903/patrol_validation_1.json').relative_to(ROOT)),
  evidence('head_hull_contact_fixture/report.json')],
 'source_files_sha256':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
    for p in [ROOT/'src/description/mm_config/src/mm_config.cpp',
              ROOT/'src/description/mm_config/include/mm_config/mm_config.hpp',
              ROOT/'src/runtime/risk_mm_runtime/src/coupled_probe.cpp',
              ROOT/'scripts/validation/test_coupled_planning.py',
              ROOT/'scripts/validation/test_patrol_offline.py',
              ROOT/'src/runtime/risk_mm_runtime/src/validation.cpp',
              ROOT/'src/runtime/risk_mm_runtime/src/scene_state_probe.cpp',
              ROOT/'src/mm_bringup/src/sim_model.cpp',
              ROOT/'src/mm_bringup/config/simulation_collision.yaml',
              ROOT/'scripts/validation/audit_patrol_arm_geometry.py',
              ROOT/'scripts/validation/compile_factory_patrol.py']}}
if arm_geometry:
    result['measured_same_base_arm_comparison']={key:arm_geometry[key] for key in [
        'status','scope','sample_period_s','paired_samples','actual_rejected',
        'paired_actual_valid_fixed_rejected','paired_fixed_mesh_collisions','fixed_reasons',
        'current_runtime_archives_match_executed','alternative_fixed_arm_routes_tested']}
    result['measured_same_base_arm_comparison']['report']=evidence(args.arm_geometry)
mission=actual.get('mission')
if mission:
    result['actual'].update({k:mission.get(k) for k in ['success','visited','inspection_points','planning_stops','return_error_m']})
    visits=mission.get('visits',[])
    if visits:
        result['actual']['max_visit_position_error_m']=max(v['position_error_m'] for v in visits)
        result['actual']['max_visit_arm_error_rad']=max(v['arm_error_rad'] for v in visits)
        result['actual']['min_visit_speed_m_s']=min(v['measured_speed_m_s'] for v in visits)
if capture:
    result['moving_observation'].update({k:capture[k] for k in ['execution_window_frames','moving_frames_in_execution_window','capture_stop_requested','past_state_association_max_age_ms']})
    result['moving_observation']['valid_moving_frames_by_task']={k:len(v) for k,v in capture['valid_moving_observations'].items()}
cleanup=OUT/args.cleanup
result['service_cleanup']=read(cleanup) if cleanup.exists() else {'status':'not_recorded'}
(OUT/'acceptance_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:result[k] for k in ['status','engineering_validation_status','actual','moving_observation']},ensure_ascii=False))
