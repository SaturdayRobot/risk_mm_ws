#!/usr/bin/env python3
"""Check hull surface contact and an empty AABB corner with the current DART engine."""
import argparse,copy,json,os,re,signal,socket,subprocess,time,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.spatial import ConvexHull
ROOT=Path(__file__).resolve().parents[2]
def main():
 p=argparse.ArgumentParser();p.add_argument('--mesh',type=Path,default=ROOT/'src/mm_bringup/meshes/contact/head_link_convex.stl');p.add_argument('--report-dir',type=Path,required=True);p.add_argument('--port',type=int,default=11503);a=p.parse_args();out=a.report_dir.resolve();out.mkdir(parents=True,exist_ok=False)
 with socket.socket() as sock:
  sock.settimeout(.2)
  if sock.connect_ex(('127.0.0.1',a.port))==0:raise RuntimeError('selected Gazebo master already occupied')
 raw=a.mesh.read_bytes();dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('attr','<u2')]);faces=np.frombuffer(raw,dtype=dtype,offset=84)['v'].astype(float);vertices=np.unique(faces.reshape(-1,3),axis=0);h=ConvexHull(vertices);lo,hi=vertices.min(axis=0),vertices.max(axis=0)
 area=np.linalg.norm(np.cross(faces[:,1]-faces[:,0],faces[:,2]-faces[:,0]),axis=1);tri=faces[np.argmax(area)];normal=np.cross(tri[1]-tri[0],tri[2]-tri[0]);normal/=np.linalg.norm(normal);surface=tri.mean(axis=0)+.002*normal
 candidates=[]
 for alpha in [.8,.85,.9,.95]:
  for bits in np.ndindex(2,2,2):
   corner=np.where(bits,hi,lo);point=alpha*corner+(1-alpha)*(lo+hi)/2
   gap=np.max(h.equations[:,:3]@point+h.equations[:,3]-.002*np.abs(h.equations[:,:3]).sum(axis=1))
   inside=np.min(np.minimum(point-lo,hi-point))-.002
   if inside>.0005:candidates.append((float(gap),point))
 separation,empty=max(candidates,key=lambda x:x[0]);assert separation>.003
 # Press the positive cube against its known intersected face. A zero-gravity
 # cube can separate before the throttled native contact topic is published.
 interior=tri.mean(axis=0)-.001*normal
 assert np.max(h.equations[:,:3]@interior+h.equations[:,3])<0 and np.max(np.abs(interior-surface))<.006
 sdf=ET.Element('sdf',version='1.6');world=ET.SubElement(sdf,'world',name='head_contact_fixture');ET.SubElement(world,'gravity').text=' '.join(map(str,-9.8*normal));world.append(copy.deepcopy(ET.parse(ROOT/'src/mm_bringup/worlds/s9_factory_constraints_v1.world').getroot().find('world/physics')))
 def model(name,shift,kind,point=None,side=.012):
  m=ET.SubElement(world,'model',name=name);ET.SubElement(m,'static').text='true' if kind in ('hull','box') else 'false';ET.SubElement(m,'pose').text=f'{shift} 0 0 0 0 0';link=ET.SubElement(m,'link',name='body');ET.SubElement(link,'gravity').text='true' if name=='cube_surface' else 'false'
  if kind=='cube':
   ET.SubElement(link,'pose').text=' '.join(map(str,point))+' 0 0 0';inertial=ET.SubElement(link,'inertial');ET.SubElement(inertial,'mass').text='1';tensor=ET.SubElement(inertial,'inertia')
   for k in ['ixx','iyy','izz','ixy','ixz','iyz']:ET.SubElement(tensor,k).text='.001' if k in ['ixx','iyy','izz'] else '0'
  c=ET.SubElement(link,'collision',name='collision');g=ET.SubElement(c,'geometry')
  if kind=='hull':ET.SubElement(ET.SubElement(g,'mesh'),'uri').text=a.mesh.resolve().as_uri()
  elif kind=='box':
   ET.SubElement(c,'pose').text=' '.join(map(str,(lo+hi)/2))+' 0 0 0';ET.SubElement(ET.SubElement(g,'box'),'size').text=' '.join(map(str,hi-lo))
  else:ET.SubElement(ET.SubElement(g,'box'),'size').text=f'{side} {side} {side}'
 for name,shift,kind,point,side in [('hull_surface',0,'hull',None,0),('cube_surface',0,'cube',surface,.012),('hull_empty',2,'hull',None,0),('cube_empty',2,'cube',empty,.004),('box_empty',4,'box',None,0),('cube_box',4,'cube',empty,.004)]:model(name,shift,kind,point,side)
 fixture=out/'fixture.world';ET.ElementTree(sdf).write(fixture,encoding='unicode',xml_declaration=True)
 env=dict(os.environ,GAZEBO_MASTER_URI=f'http://127.0.0.1:{a.port}',GAZEBO_MODEL_DATABASE_URI='')
 report={'status':'failed','scope':'isolated DART collision fixture; surface-directed gravity presses only the positive cube, both corner controls have gravity disabled; not robot control or continuous safety','empty_corner_plane_gap_m':separation,'positive_overlap_witness':interior.tolist(),'fixture':str(fixture),'port':a.port};server=None;echo=None
 try:
  with (out/'server.log').open('w') as log:server=subprocess.Popen(['gzserver','--verbose','-u',str(fixture)],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  report['owned_server_pid']=server.pid;deadline=time.monotonic()+25;topic=None
  while time.monotonic()<deadline:
   if server.poll() is not None:raise RuntimeError('fixture gzserver exited')
   try:
    q=subprocess.run(['gz','topic','-l'],env=env,capture_output=True,text=True,timeout=3)
    topic=next((x for x in q.stdout.splitlines() if x.endswith('/physics/contacts')),None)
    if topic:break
   except subprocess.TimeoutExpired:pass
   time.sleep(.25)
  if not topic:raise RuntimeError('no native contact topic')
  with (out/'contacts.log').open('w') as log:echo=subprocess.Popen(['gz','topic','-e',topic,'-d','4'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  time.sleep(1.)
  subprocess.run(['gz','world','-w','head_contact_fixture','-p','0'],env=env,capture_output=True,text=True,check=True,timeout=5)
  assert echo.wait(timeout=8)==0
  text=(out/'contacts.log').read_text();pairs=re.findall(r'collision1:\s*"([^"]+)"\s*collision2:\s*"([^"]+)"',text);counts={name:sum(name+'::' in x or name+'::' in y for x,y in pairs) for name in ['hull_surface','hull_empty','box_empty']};report['contact_pair_observations']=counts;report['parsed_contact_pairs']=len(pairs)
  checks={'true_hull_surface_contact':counts['hull_surface']>0,'hull_empty_corner_clear':counts['hull_empty']==0,'original_box_corner_contact':counts['box_empty']>0};report['checks']=checks;report['status']='passed' if all(checks.values()) else 'failed'
 except Exception as error:report['reason']=str(error)
 finally:
  cleanup=[]
  for proc in [echo,server]:
   if proc is not None:
    if proc.poll() is None:
     os.killpg(proc.pid,signal.SIGINT)
     try:proc.wait(timeout=5)
     except subprocess.TimeoutExpired:
      os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
    cleanup.append({'pid':proc.pid,'returncode':proc.returncode,'exited':proc.poll() is not None})
  report['owned_process_cleanup']=cleanup;(out/'report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
 return 0 if report['status']=='passed' else 1
if __name__=='__main__':raise SystemExit(main())
