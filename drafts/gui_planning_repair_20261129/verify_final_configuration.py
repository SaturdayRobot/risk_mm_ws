from pathlib import Path
import yaml,json,hashlib
r=Path('/home/ubuntu/risk_mm_ws');d=r/'reports/gui_planning_repair_20261129_01';b=r/'src/mm_bringup/config';i=r/'install/mm_bringup/share/mm_bringup/config'
files={name:{'identical':(b/name).read_bytes()==(i/name).read_bytes(),'sha256':hashlib.sha256((b/name).read_bytes()).hexdigest()} for name in ['manual_control.yaml','remani.yaml','coupled_execution.yaml','robot.yaml','patrol_active_v1.yaml']}
assert all(x['identical'] for x in files.values())
m=yaml.safe_load((b/'manual_control.yaml').read_text());p=yaml.safe_load((b/'remani.yaml').read_text())['/**']['ros__parameters'];v=yaml.safe_load((b/'coupled_execution.yaml').read_text())['/**']['ros__parameters']
assert [m[k] for k in ['default_base_speed_m_s','default_base_yaw_rad_s','default_arm_speed_rad_s']]==[1.,1.8,2.]
assert m['arm_rate_rad_s']==v['validation.arm_velocity']==p['mm.manipulator_max_vel']==2.
expected={'search.max_mani_search_time':.2,'optimization.weight_obstacle':20000.,'optimization.weight_base_feasibility':100.,'optimization.weight_manipulator_self':1000.,'optimization.weight_manipulator_feasibility':150.,'optimization.constrain_points_perPiece':8}
assert all(p[k]==value for k,value in expected.items())
assert v['coupled_time_scaling.max_scale']==8.
assert not any('manipulator_task_bias' in k or 'manipulator_task_window' in k for k in p)
old=yaml.safe_load((d/'remani.yaml_before_task_bias').read_text())['/**']['ros__parameters'];diff={k:{'before':old.get(k),'after':p.get(k)} for k in set(old)|set(p) if old.get(k)!=p.get(k)}
assert set(diff)=={'search.max_mani_search_time'},diff
out={'status':'passed','source_install':files,'default_requested_limits':[1.,1.8,2.],'source_parameter_changes_since_frozen_gui':diff,'unchanged_optimizer_controls':expected,'public_limits':v,'urdf_sha256':hashlib.sha256((r/'src/description/rangermini_description/urdf/rangermini_xarm6.urdf').read_bytes()).hexdigest(),'scope':'installed configuration consistency, not dynamic execution'}
(d/'final_configuration_identity.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n');print(json.dumps(out,ensure_ascii=False,indent=2))
