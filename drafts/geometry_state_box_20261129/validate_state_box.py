from pathlib import Path
import sys,json,subprocess,os,itertools,copy
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
root=Path('/home/ubuntu/risk_mm_ws');sys.path.insert(0,str(root/'scripts/validation'))
from test_constraint_geometry import forward_kinematics
import xml.etree.ElementTree as ET
b=root/'reports/geometry_state_box_20261129_01';b.mkdir(parents=True)
base=yaml.safe_load((root/'reports/ch34_geometry_20261127_02/constraint_geometry_final/pose_matrix_input.yaml').read_text())
base['states']=base['states'][:1];probe=root/'install/risk_mm_runtime/lib/risk_mm_runtime/scene_state_probe'
checks=[];runs=[]
def check(n,v,**kw):checks.append(dict(name=n,passed=bool(v),**kw))
def run(n,width):
 v=copy.deepcopy(base)
 if width is not None:v['constraint_state_box']=width
 p=b/(n+'_input.yaml');out=b/(n+'_report.yaml');p.write_text(yaml.safe_dump(v))
 with (b/(n+'.log')).open('w') as log:r=subprocess.run([str(probe),str(p),str(out)],env=dict(os.environ,ROS_DOMAIN_ID='212'),stdout=log,stderr=subprocess.STDOUT,timeout=60)
 d=yaml.safe_load(out.read_text());runs.append(dict(name=n,returncode=r.returncode,status=d['status']));return d
zero=dict(position_half_width=[0.]*9,steer_half_width=[0.]*4,wheel_half_width=[0.]*4,root_z_roll_pitch_half_width=[0.]*3)
nom=run('nominal',None);z=run('zero_width',zero)
a=nom['constraint_states'][0];zz=z['constraint_states'][0]
check('zero_width_recovers_nominal',all(x['margin_m']==y['margin_m'] for x,y in zip(a['constraints'],zz['constraints'])))
width=dict(position_half_width=[.002,.003,.004]+[.002]*6,steer_half_width=[.003]*4,wheel_half_width=[.03]*4,root_z_roll_pitch_half_width=[.0005,.001,.001])
r=run('bounded_state',width);rr=r['constraint_states'][0]
large={k:[2*v for v in vs] for k,vs in width.items()};lg=run('larger_state',large)['constraint_states'][0]
check('wider_box_does_not_increase_margin',all(v['margin_m']<=w['margin_m']<=x['margin_m'] for v,w,x in zip(lg['constraints'],rr['constraints'],a['constraints'])))
check('normalization_preserves_sign',all((v['margin_m']>=0)==(v['normalized_margin']>=0) for v in rr['constraints']))
check('tightening_is_explicit',all(abs((n['lower_m']-v['lower_m'])-v['uncertainty_m'])<1e-12 for n,v in zip(a['constraints'],rr['constraints'])))
# Independently perturb all 20 declared position/attitude coordinates. Corner
# containment plus rigid motion gives a check for the entire solid box.
urdf=ET.parse(base['robot_urdf_file']).getroot();center=base['states'][0];local={p['id']:p for p in r['collision_envelopes']}
posed={p['id']:p for p in rr['posed_envelopes']};bounds={v['part']:v['uncertainty_m'] for v in rr['constraints']}
rng=np.random.default_rng(20261129);maximum=-float('inf');tested=0
for _ in range(160):
 sample=copy.deepcopy(center)
 for key,h in [('position',width['position_half_width']),('steer',width['steer_half_width']),('wheel_position',width['wheel_half_width'])]:sample[key]=(np.array(center[key])+rng.uniform(-1,1,len(h))*h).tolist()
 dz,roll,pitch=rng.uniform(-1,1,3)*width['root_z_roll_pitch_half_width']
 poses=forward_kinematics(urdf,sample);yaw=sample['position'][2]
 correction=Rotation.from_euler('z',yaw).as_matrix()@Rotation.from_euler('y',pitch).as_matrix()@Rotation.from_euler('x',roll).as_matrix()@Rotation.from_euler('z',-yaw).as_matrix()
 origin=np.array(sample['position'][:2]+[0.])
 for key,part in local.items():
  t=poses[part['link']].copy();t[:3,:3]=correction@t[:3,:3];t[:3,3]=origin+correction@(t[:3,3]-origin)+np.array([0,0,dz])
  t=t@np.array(part['link_from_box_row_major']).reshape(4,4);nominal=np.array(posed[key]['world_from_box_row_major']).reshape(4,4)
  corners=np.array(list(itertools.product([-1.,1.],repeat=3)))*part['half_size']
  delta=(corners@t[:3,:3].T+t[:3,3])-(corners@nominal[:3,:3].T+nominal[:3,3])
  maximum=max(maximum,float(np.linalg.norm(delta,axis=1).max()-bounds[key]));tested+=len(corners)
check('independent_fk_corner_displacements_covered',maximum<=1e-10,corners=tested,max_violation_m=maximum)
huge=copy.deepcopy(zero);huge['position_half_width'][0]=.15
unc=run('unconfirmed_with_large_error',huge)['constraint_states'][0]
check('uncertainty_can_withdraw_confirmation',a['environment_confirmed'] and not unc['environment_confirmed'])
for n,key,value in [('negative_width','position_half_width',-.1),('nonfinite_width','wheel_half_width',float('nan')),('outside_joint_limits','steer_half_width',2.)]:
 v=copy.deepcopy(zero);v[key][0]=value;bad=run(n,v);check(n+'_rejected',bad['status']=='failed')
report=dict(status='passed' if all(x['passed'] for x in checks) else 'failed',scope='declared position/attitude uncertainty; analytic displacement bound with finite sample implementation checks, not measured noise calibration or conversion control',checks=checks,runs=runs)
(b/'validation.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
raise SystemExit(0 if report['status']=='passed' else 1)
