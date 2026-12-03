from pathlib import Path
import json, math, hashlib, yaml, subprocess
root=Path('/home/ubuntu/risk_mm_ws')
report=root/'reports/active_world_speed_20261129_01'
bringup=root/'install/mm_bringup/share/mm_bringup'
route=yaml.safe_load((bringup/'config/patrol_active_v1.yaml').read_text())
origin=json.loads((root/'reports/ch34_geometry_20261127_02/complex_patrol/01_south_exit/start.json').read_text())
start=dict(origin,source='frozen historical input; not a new measured state')
(report/'reference_start.json').write_text(json.dumps(start,indent=2)+'\n')
states=[dict(id='reference_origin',position=start['state'],steer=start['steer'],wheel_position=start['wheel_position'])]
for g in route['goals']:
    base=list(g['base']);base[2]=math.remainder(base[2]-math.pi,2*math.pi)
    states.append(dict(id=g['id'],position=base+g['arm'],steer=[0.]*4,wheel_position=[0.]*4))
fixture=dict(world_file=str(bringup/'worlds/s7_active_inspection_v1.world'),world_metadata_file=str(bringup/'worlds/s7_active_inspection_v1.json'),robot_urdf_file=str(root/'install/rangermini_description/share/rangermini_description/urdf/rangermini_xarm6.urdf'),robot_srdf_file=str(root/'install/rangermini_moveit_config/share/rangermini_moveit_config/config/rangermini_xarm6.srdf'),collision_padding=.01,batch_workers=4,states=states)
path=report/'endpoint_input.yaml';path.write_text(yaml.safe_dump(fixture,sort_keys=False))
result=subprocess.run([str(root/'install/risk_mm_runtime/lib/risk_mm_runtime/scene_state_probe'),str(path),str(report/'endpoint_result.yaml')],check=False)
if result.returncode:raise SystemExit(result.returncode)
data=yaml.safe_load((report/'endpoint_result.yaml').read_text());print(json.dumps(data,ensure_ascii=False))
files={}
for name in ('manual_control.yaml','coupled_execution.yaml','remani.yaml','patrol.yaml','patrol_active_v1.yaml'):
    a=root/'src/mm_bringup/config'/name;b=bringup/'config'/name
    files[name]={'source_sha256':hashlib.sha256(a.read_bytes()).hexdigest(),'installed_sha256':hashlib.sha256(b.read_bytes()).hexdigest(),'equal':a.read_bytes()==b.read_bytes()}
for name in ('s7_active_inspection_v1.world','s7_active_inspection_v1.json'):
    a=root/'src/mm_bringup/worlds'/name;b=bringup/'worlds'/name
    files[name]={'equal':a.read_bytes()==b.read_bytes(),'sha256':hashlib.sha256(a.read_bytes()).hexdigest()}
files['moveit_joint_limits_equal']=(root/'src/rangermini_moveit_config/config/joint_limits.yaml').read_bytes()==(root/'install/rangermini_moveit_config/share/rangermini_moveit_config/config/joint_limits.yaml').read_bytes()
(report/'source_install_identity.json').write_text(json.dumps(files,indent=2)+'\n')
assert all(v['equal'] if isinstance(v,dict) else v for v in files.values())
