#!/usr/bin/env python3
"""Audit complete factory geometry and produce a height-aware layout preview."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml


def canonical(e):
    return [e.tag,sorted(e.attrib.items()),' '.join((e.text or '').split()),[canonical(x) for x in e]]


def pose(e):
    x,y,z,r,p,w = map(float,e.findtext('pose','0 0 0 0 0 0').split())
    transform = np.eye(4)
    def axis_rotation(axis, angle):
        a = np.eye(3)[axis]
        cross = np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]])
        return np.eye(3)+np.sin(angle)*cross+(1-np.cos(angle))*(cross@cross)
    transform[:3,:3] = axis_rotation(2,w)@axis_rotation(1,p)@axis_rotation(0,r)
    transform[:3,3] = [x,y,z]
    return transform


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world',type=Path,default=root/'src/mm_bringup/worlds/s6_factory_inspection_v1.world')
    parser.add_argument('--before-world',type=Path,required=True)
    parser.add_argument('--report-dir',type=Path,required=True)
    args = parser.parse_args()
    args.report_dir.mkdir(parents=True,exist_ok=True)
    w = ET.parse(args.world).getroot().find('world')
    old = ET.parse(args.before_world).getroot().find('world')
    meta = json.loads(args.world.with_suffix('.json').read_text())
    checks = {'world_metadata_identity':hashlib.sha256(args.world.read_bytes()).hexdigest()==meta['world_sha256'],
        'dart_physics_unchanged':canonical(w.find('physics'))==canonical(old.find('physics')),
        'gravity_unchanged':canonical(w.find('gravity'))==canonical(old.find('gravity')),
        'no_external_model_or_mesh_uris':not w.findall('.//uri'),
        'all_models_static':all(m.findtext('static')=='true' for m in w.findall('model')),
        'unique_models':len({m.get('name') for m in w.findall('model')})==len(w.findall('model'))}
    declared = {(b['model'],b['part']):b for b in meta['collision_boxes']}
    boxes = []
    planes = 0
    for m in w.findall('model'):
        for link in m.findall('link'):
            for c in link.findall('collision'):
                if c.find('geometry/plane') is not None:
                    planes += 1
                    continue
                dimensions = c.findtext('geometry/box/size')
                if dimensions is None:
                    raise ValueError('unsupported complete-world collision')
                size = np.array(list(map(float,dimensions.split())))
                t = pose(m)@pose(link)@pose(c)
                # Independent eight-corner construction, not the generator's
                # absolute-rotation extent formula.
                corners = np.array([[a,b,d,1.] for a in (-size[0]/2,size[0]/2)
                    for b in (-size[1]/2,size[1]/2) for d in (-size[2]/2,size[2]/2)])
                corners = (t@corners.T).T[:,:3]
                lo,hi = corners.min(axis=0),corners.max(axis=0)
                key = (m.get('name'),c.get('name'))
                b = declared.get(key)
                if b is None or not np.allclose((lo+hi)/2,b['center'],rtol=0,atol=1e-9) or not np.allclose(hi-lo,b['size'],rtol=0,atol=1e-9):
                    raise ValueError('metadata collision mismatch: '+str(key))
                if not np.all(size>0) or not np.all(np.isfinite(corners)):
                    raise ValueError('invalid geometry')
                boxes.append({'model':key[0],'part':key[1],'lo':lo.tolist(),'hi':hi.tolist()})
    checks['complete_collision_inventory'] = len(boxes)==len(declared)==len(meta['collision_boxes'])
    checks['single_support_plane'] = planes==1
    for name in ('patrol.yaml','goal_presets.yaml'):
        cfg = yaml.safe_load((root/'src/mm_bringup/config'/name).read_text())
        checks[name+'_identity'] = cfg['world_sha256']==meta['world_sha256']
    report = {'status':'passed' if all(checks.values()) else 'failed','checks':checks,
        'models':len(w.findall('model')),'visuals':len(w.findall('.//visual')),'collision_boxes':len(boxes),
        'world_sha256':meta['world_sha256'],'scope':'static geometry/resources/physics; no planning or execution'}
    (args.report_dir/'world_audit.json').write_text(json.dumps(report,indent=2)+'\n')
    plot(meta,boxes,args.report_dir/'factory_layout.png')
    print(json.dumps(report,indent=2))
    if report['status']!='passed':
        raise SystemExit(1)


def plot(meta,boxes,path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig,ax=plt.subplots(figsize=(14,9))
    for zone,color in zip(meta['zones'],['#e7f0f8','#e8f3ec','#fff0db','#eef0fa']):
        x0,x1,y0,y1=zone['bounds']
        ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,facecolor=color,zorder=0))
        ax.text((x0+x1)/2,y1-.25,zone['name'].replace('_',' / '),ha='center',fontsize=12,color='#324452')
    for b in boxes:
        lo,hi=np.array(b['lo']),np.array(b['hi'])
        high=lo[2]>1.1
        ax.add_patch(Rectangle(lo[:2],hi[0]-lo[0],hi[1]-lo[1],
            facecolor='#e9a347' if high else '#56717e',edgecolor='white',alpha=.55 if high else .85,
            linewidth=.3,hatch='//' if high else None))
    for name,x,y in [('CNC-A',-7.4,4.2),('CNC-B',-3.8,4.2),('QUALITY',7.6,4.8),('ASSEMBLY',3.5,4.8),
                     ('RACK',6.5,-4.9),('SERVICE BAY',-5,-3.4),('CONVEYOR',4.65,3.52)]:
        ax.text(x,y,name,ha='center',va='center',fontsize=8,color='black',bbox=dict(facecolor='white',alpha=.8,edgecolor='none',pad=2))
    ax.plot([-8,-5,-5],[0,0,2.3],'--',color='#20826a',label='Machining example (task, not a validated path)')
    ax.scatter([-8,-5,5,5,-5],[0,2.3,2.4,-3.2,-4.3],marker='o',color='#b53944',zorder=6)
    ax.set(xlim=(-10.3,10.3),ylim=(-6.2,6.2),xlabel='World X (m)',ylabel='World Y (m)',
           title='Existing four-zone factory: local industrial geometry and height constraints')
    ax.set_aspect('equal');ax.grid(alpha=.15);ax.legend(loc='lower center',fontsize=8)
    fig.tight_layout();fig.savefig(path,dpi=160);plt.close(fig)


if __name__=='__main__':
    main()
