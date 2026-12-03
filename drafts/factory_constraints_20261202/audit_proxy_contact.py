from pathlib import Path
import json,sys,xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/validation'))
from test_constraint_geometry import forward_kinematics,transform
R=ROOT/'reports/factory_constraints_20261202_01';OUT=R/'actual_proxy_contact'
root=ET.parse(OUT/'prepared.urdf').getroot();local=[]
for link in root.findall('link'):
 for i,c in enumerate(link.findall('collision')):
  b=c.find('geometry/box')
  if b is not None:local.append((link.get('name'),i,transform(c.find('origin')),np.fromstring(b.get('size'),sep=' ')/2))
meta=json.loads((ROOT/'src/mm_bringup/worlds/s9_factory_constraints_v1.json').read_text());obstacles=meta['collision_boxes']
centres=np.array([b['center'] for b in obstacles]);half=np.array([b['size'] for b in obstacles])/2
ref=json.loads((R/'actual_rear_panel_replay/run/validation.json').read_text());times=np.array([x['time_s'] for x in ref['points']]);positions=np.array([x['position'] for x in ref['points']])
trace=[json.loads(x) for x in (ROOT/'reports/gazebo_headless_20261202_121421/patrol_trace_1.jsonl').read_text().splitlines()]
def evaluate(poses):
 out=[]
 for link,i,origin,a in local:
  T=poses[link]@origin;c=T[:3,3];rot=T[:3,:3]
  near=np.flatnonzero(np.max(np.abs(centres-c)-half-np.abs(rot)@a,axis=1)<.15)
  for j in near:
   axes=[*rot.T,*np.eye(3)]
   axes.extend(np.cross(x,y) for x in rot.T for y in np.eye(3))
   best=-1e9
   for n in axes:
    norm=np.linalg.norm(n)
    if norm<1e-12:continue
    n=n/norm;gap=abs(n@(c-centres[j]))-abs(rot.T@n)@a-abs(n)@half[j];best=max(best,float(gap))
   out.append({'link':link,'collision':i,'obstacle':obstacles[j]['model']+'/'+obstacles[j]['part'],'separation_lower_m':best,'boxes_overlap':best<0})
 return sorted(out,key=lambda x:x['separation_lower_m'])[:4]
rows=[]
for x in trace:
 if not 262.0<=x['ros_s']<=264.8:continue
 js=dict(zip(x['joint_names'],x['joint_position']));yaw=Rotation.from_quat(x['base_quaternion_xyzw']).as_euler('xyz')[2]
 sample={'position':x['base_xyz'][:2]+[yaw]+[js['xarm6_joint'+str(i)] for i in range(1,7)],'steer':[js['joint_steer_'+w] for w in ['fl','fr','rl','rr']],'wheel_position':[js['joint_wheel_'+w] for w in ['fl','fr','rl','rr']]}
 poses=forward_kinematics(root,sample);actual=np.eye(4);actual[:3,3]=x['base_xyz'];actual[:3,:3]=Rotation.from_quat(x['base_quaternion_xyzw']).as_matrix();correction=actual@np.linalg.inv(poses['base_link']);actual_poses={k:correction@v for k,v in poses.items()}
 sample['position']=[float(np.interp(x['elapsed_ros_s'],times,positions[:,i])) for i in range(9)];reference_poses=forward_kinematics(root,sample)
 rows.append({'ros_s':x['ros_s'],'joint_stamp_s':x['joint_stamp_s'],'odom_stamp_s':x['odom_stamp_s'],'elapsed_ros_s':x['elapsed_ros_s'],'actual_proxy_pairs':evaluate(actual_poses),'replayed_reference_proxy_pairs':evaluate(reference_poses)})
result={'status':'completed','scope':'SAT for box contact proxies exported by the frozen Gazebo generator; actual root/joint stamps retained, tire cylinders excluded; proxy overlap is geometric evidence, not a recorded contact-force measurement','rows':rows}
(OUT/'report.json').write_text(json.dumps(result,indent=2)+'\n')
print('box proxies',len(local),'rows',len(rows))
for x in rows[-10:]:print(x['ros_s'],x['actual_proxy_pairs'][:1],x['replayed_reference_proxy_pairs'][:1])
