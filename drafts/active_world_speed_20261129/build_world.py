from pathlib import Path
import xml.etree.ElementTree as E
import json,hashlib,yaml,math
root=Path('/home/ubuntu/risk_mm_ws');folder=root/'src/mm_bringup/worlds';name='s7_active_inspection_v1'
src=root/'reports/coupled_cooperation_20261125_01/ring_task_dart/cooperative_ring_v1.world'
tree=E.parse(src);world=tree.getroot().find('world');world.set('name',name)
items=[('east_elbow_constraint',[2.58,0.,1.6],[.45,.65,1.0]),('west_elbow_constraint',[-2.58,0.,1.6],[.45,.65,1.0]),('south_upper_fixture',[1.0,-1.52,1.65],[.65,.35,.55]),('north_upper_fixture',[-1.,1.52,1.65],[.65,.35,.55]),('entry_service_cabinet',[-3.55,-2.25,.5],[.3,.4,1.]),('exit_service_cabinet',[3.55,2.25,.5],[.3,.4,1.])]
for ident,center,size in items:
 m=E.SubElement(world,'model',name=ident);E.SubElement(m,'static').text='true';E.SubElement(m,'pose').text=' '.join(map(str,center))+' 0 0 0';link=E.SubElement(m,'link',name='body')
 for tag in ['collision','visual']:
  node=E.SubElement(link,tag,name=tag);g=E.SubElement(node,'geometry');E.SubElement(E.SubElement(g,'box'),'size').text=' '.join(map(str,size))
  if tag=='visual':
   material=E.SubElement(node,'material');E.SubElement(material,'ambient').text='.75 .35 .12 1';E.SubElement(material,'diffuse').text='.75 .35 .12 1'
E.indent(tree);dest=folder/(name+'.world');tree.write(dest,encoding='unicode',xml_declaration=True)
boxes=[]
for m in world.findall('model'):
 pose=list(map(float,m.findtext('pose','0 0 0 0 0 0').split()))
 for c in m.findall('link/collision'):
  shape=c.find('geometry/box')
  if shape is not None:boxes.append(dict(name=m.get('name'),center=pose[:3],size=list(map(float,shape.findtext('size').split()))))
hashval=hashlib.sha256(dest.read_bytes()).hexdigest()
meta=dict(version=name,world_sha256=hashval,map_bounds=[-11,11,-7,7,0,3],scope='development multi-height/side constraints with connected turns; complete route and adaptive control not yet validated',collision_boxes=boxes,source_world_sha256=hashlib.sha256(src.read_bytes()).hexdigest(),mechanisms=['two overhead transitions','left/right elbow clearance','continuous corners','different six-joint task poses','moving image acquisition requirement'])
(folder/(name+'.json')).write_text(json.dumps(meta,indent=2)+'\n')
task=yaml.safe_load((root/'reports/coupled_cooperation_20261125_01/ring_task_dart/patrol_execution400.yaml').read_text());task.update(world=name,world_sha256=hashval,through_speed_m_s=.35)
arms=[[0,-.56,-1.02,-.13249348115,-1.50566988238,-1.25102699388],[-.6,-.7,-1.3,-.1,-1.1,-.6],[0,-.9,-1.65,.15,-.8,-.2],[.3,-.6,-1.1,.35,-1.3,-.8]]
for goal,arm in zip(task['goals'],arms):goal.update(arm=arm,description='移动观测任务姿态；保持非零通过，采图不得触发停车；避障臂轨迹由规划计算。')
(root/'src/mm_bringup/config/patrol_active_v1.yaml').write_text(yaml.safe_dump(task,allow_unicode=True,sort_keys=False))
print(json.dumps(dict(world=str(dest),models=len(world.findall('model')),boxes=len(boxes),world_sha256=hashval)))
