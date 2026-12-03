#!/usr/bin/env python3
"""Independently check known static equipment distances and unknown boundaries."""
import argparse
import json
import hashlib
import xml.etree.ElementTree as ET
import os
from pathlib import Path
import subprocess
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parents[2]

def check(out,domain):
    spec=yaml.safe_load((ROOT/'src/mm_bringup/config/observations_factory_constraints.yaml').read_text())
    meta=json.loads(Path(spec['world_metadata_file']).read_text());bounds=meta['map_bounds']
    centres=np.array([b['center'] for b in meta['collision_boxes']]);half=np.array([b['size'] for b in meta['collision_boxes']])/2
    rng=np.random.default_rng(42)
    points=list(rng.uniform([-30.,-20.,.02],[30.,20.,2.8],size=(1024,3)))
    points.extend(centres[:64]);radii=[.14]*len(points)
    unknown=[([-31.,0.,1.],.14),([31.,0.,1.],.14),([0.,-21.,1.],.14),([0.,21.,1.],.14),
             ([0.,0.,-.01],.14),([0.,0.,3.],.14),([0.,0.,1.],0.),([0.,0.,1.],-.1),([0.,0.,1.],float('inf'))]
    for p,r in unknown:points.append(np.array(p));radii.append(r)
    queries=[{'id':str(i),'point':p.tolist(),'radius':r} for i,(p,r) in enumerate(zip(points,radii))]
    data={k:v for k,v in spec.items() if k!='observations'};data['equipment_queries']=queries
    (out/'input.yaml').write_text(yaml.safe_dump(data,sort_keys=False))
    env=dict(os.environ,ROS_DOMAIN_ID=str(domain))
    with (out/'probe.log').open('w') as log:
        subprocess.run(['ros2','run','risk_mm_runtime','observation_goal_probe',str(out/'input.yaml'),str(out/'output.yaml')],env=env,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=180)
    actual=yaml.safe_load((out/'output.yaml').read_text());assert actual['status']=='completed'
    assert len(actual['equipment_queries'])==len(queries)
    maximum_error=0.;known=outside=interior=unknown_count=0
    for p,r,row in zip(points,radii,actual['equipment_queries']):
        valid=np.isfinite(r) and r>0. and p[0]-r>bounds[0] and p[0]+r<bounds[1] and p[1]-r>bounds[2] and p[1]+r<bounds[3] and p[2]>=0. and p[2]+r<bounds[5]
        assert row['known']==bool(valid),(p,r,row)
        if not valid:unknown_count+=1;continue
        known+=1;delta=np.abs(p-centres)-half
        if np.any(np.max(delta,axis=1)<=0.):
            interior+=1;assert row['distance_m']<=0.;continue
        outside+=1;expected=float(np.sqrt(np.sum(np.maximum(delta,0.)**2,axis=1)).min())
        maximum_error=max(maximum_error,abs(expected-row['distance_m']));assert abs(expected-row['distance_m'])<1e-10
    scratch=ROOT/'drafts/factory_constraints_20261202';scratch.mkdir(parents=True,exist_ok=True)
    bad=dict(meta,world_sha256='0'*64);wrong=scratch/'wrong_world_identity.json';wrong.write_text(json.dumps(bad))
    data['world_metadata_file']=str(wrong);(out/'wrong_input.yaml').write_text(yaml.safe_dump(data,sort_keys=False))
    with (out/'wrong_world.log').open('w') as log:
        failed=subprocess.run(['ros2','run','risk_mm_runtime','observation_goal_probe',str(out/'wrong_input.yaml'),str(out/'wrong_output.yaml')],env=env,stdout=log,stderr=subprocess.STDOUT,timeout=120)
    wrong_report=yaml.safe_load((out/'wrong_output.yaml').read_text());assert failed.returncode and wrong_report['status']=='failed'
    rejected=[]
    for case in ('imported_geometry','relative_pose','unknown_plugin','nonfinite_bounds'):
        tree=ET.parse(spec['world_file']);world=tree.getroot().find('world');bad_meta=dict(meta)
        if case=='imported_geometry':ET.SubElement(ET.SubElement(world,'include'),'uri').text='model://unresolved_test_only'
        elif case=='unknown_plugin':ET.SubElement(world,'plugin',name='unapproved_test_only',filename='unapproved_test_only.so')
        elif case=='relative_pose':world.find('.//collision/pose').set('relative_to','unknown_test_frame')
        else:bad_meta['map_bounds']=list(meta['map_bounds']);bad_meta['map_bounds'][1]=float('inf')
        scene=scratch/(case+'.world');tree.write(scene,encoding='unicode',xml_declaration=True)
        bad_meta['world_sha256']=hashlib.sha256(scene.read_bytes()).hexdigest();metadata_file=scratch/(case+'.yaml');metadata_file.write_text(yaml.safe_dump(bad_meta))
        invalid={**data,'world_file':str(scene),'world_metadata_file':str(metadata_file)}
        (out/(case+'_input.yaml')).write_text(yaml.safe_dump(invalid,sort_keys=False))
        with (out/(case+'.log')).open('w') as log:
            result=subprocess.run(['ros2','run','risk_mm_runtime','observation_goal_probe',str(out/(case+'_input.yaml')),str(out/(case+'_output.yaml'))],env=env,stdout=log,stderr=subprocess.STDOUT,timeout=120)
        report=yaml.safe_load((out/(case+'_output.yaml')).read_text());assert result.returncode and report['status']=='failed',case
        rejected.append(case)

    return {'status':'passed','scope':__doc__,'queries':len(queries),'known':known,'outside':outside,'interior_witnesses':interior,
        'unknown_rejected':unknown_count,'maximum_outside_distance_error_m':maximum_error,'mismatched_world_rejected':True,'unsupported_scenes_rejected':rejected}

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--report-dir',type=Path,required=True);p.add_argument('--domain',type=int,default=203)
    a=p.parse_args();a.report_dir.mkdir(parents=True,exist_ok=False)
    try:result=check(a.report_dir.resolve(),a.domain)
    except Exception as error:result={'status':'failed','reason':str(error),'scope':__doc__}
    (a.report_dir/'report.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result));return 0 if result['status']=='passed' else 1

if __name__=='__main__':raise SystemExit(main())
