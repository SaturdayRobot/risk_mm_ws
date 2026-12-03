from pathlib import Path
import json,sys,xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from scipy.optimize import minimize
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'scripts/validation'))
from test_constraint_geometry import forward_kinematics,collision_vertices
R=ROOT/'reports/factory_constraints_20261202_01';root=ET.parse(R/'actual_proxy_contact/prepared.urdf').getroot();original=ET.parse(ROOT/'src/description/rangermini_description/urdf/rangermini_xarm6.urdf').getroot();data=collision_vertices(original)['head_link/0'];local=data['vertices'];local=local[ConvexHull(local).vertices];local=(np.c_[local,np.ones(len(local))]@data['origin'].T)[:,:3]
meta=json.loads((ROOT/'src/mm_bringup/worlds/s9_factory_constraints_v1.json').read_text());b=next(x for x in meta['collision_boxes'] if x['model']=='constraint_lower_service_furniture' and x['part']=='ind_left_service_cabinet_collision');c=np.array(b['center']);a=np.array(b['size'])/2
trace=[json.loads(x) for x in (ROOT/'reports/gazebo_headless_20261202_121421/patrol_trace_1.jsonl').read_text().splitlines()];rows=[]
for x in trace:
 if not 264.2<=x['ros_s']<=264.8:continue
 js=dict(zip(x['joint_names'],x['joint_position']));yaw=Rotation.from_quat(x['base_quaternion_xyzw']).as_euler('xyz')[2];sample={'position':x['base_xyz'][:2]+[yaw]+[js['xarm6_joint'+str(i)] for i in range(1,7)],'steer':[js['joint_steer_'+w] for w in ['fl','fr','rl','rr']],'wheel_position':[js['joint_wheel_'+w] for w in ['fl','fr','rl','rr']]};poses=forward_kinematics(root,sample);base=np.eye(4);base[:3,3]=x['base_xyz'];base[:3,:3]=Rotation.from_quat(x['base_quaternion_xyzw']).as_matrix();T=base@np.linalg.inv(poses['base_link'])@poses['head_link'];v=local@T[:3,:3].T+T[:3,3]
 def objective(w):
  p=w@v;d=p-np.clip(p,c-a,c+a);return .5*(d@d),v@d
 opt=minimize(lambda w:objective(w)[0],np.full(len(v),1/len(v)),jac=lambda w:objective(w)[1],bounds=[(0,1)]*len(v),constraints=[{'type':'eq','fun':lambda w:sum(w)-1,'jac':lambda w:np.ones_like(w)}],method='SLSQP',options={'ftol':1e-13,'maxiter':1000})
 p=opt.x@v;delta=p-np.clip(p,c-a,c+a);distance=float(np.linalg.norm(delta));n=delta/distance if distance>1e-12 else np.zeros(3);lower=float(np.min((v-c)@n)-a@np.abs(n));rows.append({'ros_s':x['ros_s'],'solver_success':bool(opt.success),'primal_distance_upper_m':distance,'separating_plane_lower_m':lower,'support_gap_m':distance-lower})
result={'status':'completed','scope':'convex hull contains original head collision mesh; explicit separating-plane lower bound, not contact-force data','vertices':len(local),'rows':rows};(R/'actual_proxy_contact/head_hull_separation.json').write_text(json.dumps(result,indent=2)+'\n');print(result)
