from pathlib import Path
import copy,json,os,subprocess,math,shutil,xml.etree.ElementTree as ET,yaml
root=Path('/home/ubuntu/risk_mm_ws');r=root/'reports/factory_constraints_20261202_01/steering_reserve_model_checks';r.mkdir();share=root/'install/mm_bringup/share/mm_bringup';binary=root/'install/mm_bringup/lib/mm_bringup/prepare_sim'
p=subprocess.run([str(binary)],capture_output=True,text=True,check=True);(r/'prepared.urdf').write_text(p.stdout)
new=ET.fromstring(p.stdout);old=ET.parse(root/'reports/factory_constraints_20261202_01/head_contact_model_checks/prepared.urdf').getroot();stops=[]
for suffix in ('fl','fr','rl','rr'):
 name='joint_steer_'+suffix;before=old.find(f"joint[@name='{name}']/limit");after=new.find(f"joint[@name='{name}']/limit")
 lo=float(after.get('lower'));hi=float(after.get('upper'));assert abs(lo-(float(before.get('lower'))+1e-6))<1e-15 and abs(hi-(float(before.get('upper'))-1e-6))<1e-15;assert lo<=-math.pi/2 and hi>=math.pi/2
 stops.append({'joint':name,'lower':lo,'upper':hi,'full_command_range_retained':True});after.set('lower',before.get('lower'));after.set('upper',before.get('upper'))
def tree(e):return (e.tag,dict(e.attrib),(e.text or '').strip(),[tree(c) for c in e])
assert tree(new)==tree(old),'Unexpected model change outside steering physical stops'
assert (root/'src/mm_bringup/config/simulation_collision.yaml').read_bytes()==(share/'config/simulation_collision.yaml').read_bytes()
cfg=yaml.safe_load((share/'config/simulation_collision.yaml').read_text());negative=[]
for name,value in [('missing',None),('zero',0.),('negative',-1e-6),('nonfinite',float('nan')),('blocks_command',1e-5)]:
 prefix=root/'drafts/factory_constraints_20261202'/('stop_reserve_'+name);dest=prefix/'share/mm_bringup';(dest/'config').mkdir(parents=True);c=copy.deepcopy(cfg)
 if value is None:c.pop('steering_stop_reserve_rad')
 else:c['steering_stop_reserve_rad']=value
 (dest/'config/simulation_collision.yaml').write_text(yaml.safe_dump(c));shutil.copy2(share/'config/robot.yaml',dest/'config/robot.yaml');index=prefix/'share/ament_index/resource_index/packages';index.mkdir(parents=True);(index/'mm_bringup').write_text('')
 q=subprocess.run([str(binary)],env=dict(os.environ,AMENT_PREFIX_PATH=str(prefix)+':'+os.environ['AMENT_PREFIX_PATH']),capture_output=True,text=True)
 assert q.returncode!=0;negative.append({'case':name,'returncode':q.returncode,'reason':q.stderr.strip()})
from sys import path
path.insert(0,str(root/'scripts/validation'))
from start_gazebo import check_static_consumers
consumers=check_static_consumers(root)
report={'status':'passed','physical_steering_stops':stops,'all_other_prepared_model_elements_unchanged':True,'source_installed_config_match':True,'negative_cases':negative,'static_consumers':consumers,'public_bounds_tolerance_changed':False}
(r/'report.json').write_text(json.dumps(report,indent=2)+'\n');print('4 steering stops / unchanged remaining model / 5 negatives / 7 consumers passed')
