from pathlib import Path
import xml.etree.ElementTree as E,json,hashlib,yaml,subprocess,os
root=Path('/home/ubuntu/risk_mm_ws');out=root/'reports/large_factory_20261130_01/floor_support_checks';out.mkdir(exist_ok=False)
source=root/'reports/large_factory_20261130_01/contact_box_candidate/inputs';base=yaml.safe_load((root/'reports/large_factory_20261130_01/tobacco_final/geometry_input.yaml').read_text());rows=[]
for name in ['slab','plane','tilted','undersized','duplicate']:
 d=out/name;d.mkdir();t=E.parse(source/'s8_factory_hall_v1.world');c=t.getroot().find("world/model[@name='floor']/link/collision")
 if name=='plane':t=E.parse(root/'src/mm_bringup/worlds/s8_factory_hall_v1.world')
 if name=='tilted':c.find('pose').text='0 0 -0.5 0.01 0 0'
 if name=='undersized':c.find('geometry/box/size').text='60 40 1'
 if name=='duplicate':c2=E.SubElement(t.getroot().find("world/model[@name='floor']/link"),'collision',name='second_support');E.SubElement(E.SubElement(c2,'geometry'),'plane');E.SubElement(c2.find('geometry/plane'),'normal').text='0 0 1'
 w=d/'world.world';t.write(w,encoding='utf-8',xml_declaration=True);m=json.loads((source/'s8_factory_hall_v1.json').read_text());m['world_sha256']=hashlib.sha256(w.read_bytes()).hexdigest();mf=d/'world.json';mf.write_text(json.dumps(m));i=dict(base,world_file=str(w),world_metadata_file=str(mf));fi=d/'input.yaml';fi.write_text(yaml.safe_dump(i));rr=d/'report.yaml';r=subprocess.run([str(root/'install/risk_mm_runtime/lib/risk_mm_runtime/scene_state_probe'),str(fi),str(rr)],env=dict(os.environ,ROS_DOMAIN_ID='201'),capture_output=True,text=True);(d/'probe.log').write_text(r.stdout+r.stderr);v=yaml.safe_load(rr.read_text());positive=name in ['slab','plane'];passed=(v['status']=='completed' and v.get('accepted_states')==51 and v.get('rejected_states')==0) if positive else (v['status']=='failed' and 'floor slab' in v.get('reason','') or name=='duplicate' and v['status']=='failed' and 'support-plane' in v.get('reason',''));rows.append({'case':name,'expected_accepted':positive,'passed':bool(passed),'report':str(rr),'accepted':v.get('accepted_states'),'reason':v.get('reason')});print(json.dumps(rows[-1]),flush=True)
(out/'summary.json').write_text(json.dumps(rows,indent=2)+'\n');raise SystemExit(0 if all(r['passed'] for r in rows) else 1)
