#!/usr/bin/env python3
"""Independently audit the derived workshop geometry and physical view targets."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import yaml
from audit_large_factory import boxes_from_sdf,valid_floor
from test_factory_world import canonical
from compile_factory_observations import ROOT,sha


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--report-dir',type=Path,required=True)
    p.add_argument('--observations',type=Path,required=True);p.add_argument('--patrol',type=Path,required=True)
    a=p.parse_args();out=a.report_dir;out.mkdir(parents=True,exist_ok=False)
    file=ROOT/'src/mm_bringup/worlds/s9_factory_constraints_v1.world';meta=json.loads(file.with_suffix('.json').read_text())
    oldfile=file.with_name('s8_factory_hall_v1.world');world=ET.parse(file).getroot().find('world');old=ET.parse(oldfile).getroot().find('world')
    boxes=boxes_from_sdf(world);parent=boxes_from_sdf(old);declared={(b['model'],b['part']):b for b in meta['collision_boxes']}
    actual={(b['model'],b['part']):b for b in boxes};changes=[];preserved=0
    for b in parent:
        key=(b['model'],b['part']);new=actual.get(key)
        if new and all(np.allclose(new[k],b[k],atol=1e-8,rtol=0) for k in ('center','size')):preserved+=1
        else:changes.append('/'.join(key))
    expected={'tobacco_low_service_branch/ind_suspended_body_collision','tobacco_horizontal_duct/ind_lateral_duct_collision'}
    goals=yaml.safe_load(a.observations.read_text());route=yaml.safe_load(a.patrol.read_text())
    checks={'world_identity':sha(file)==meta['world_sha256'],'parent_identity':sha(oldfile)==meta['parent_world_sha256'],
        'all_collision_transforms_match':len(boxes)==len(declared) and all(key in declared and all(np.allclose(b[k],declared[key][k],atol=1e-8,rtol=0) for k in ('center','size')) for key,b in actual.items()),
        'only_declared_parent_geometry_changed':set(changes)==expected,'parent_models_retained':{m.get('name') for m in old.findall('model')}<={m.get('name') for m in world.findall('model')},
        'physics_retained':canonical(old.find('physics'))==canonical(world.find('physics')),
        'gravity_retained':canonical(old.find('gravity'))==canonical(world.find('gravity')),
        'support_surface':valid_floor(world,meta['map_bounds']),'all_static':all(m.findtext('static')=='true' for m in world.findall('model')),
        'no_external_assets':not world.findall('.//uri'),'seven_physical_goals':goals['status']=='passed' and len(goals['observations'])==7,
        'goal_world_identity':goals['world_sha256']==meta['world_sha256'],'patrol_world_identity':route['world_sha256']==meta['world_sha256']}
    result={'status':'passed' if all(checks.values()) else 'failed','scope':'independent static box transforms, retained geometry and task identities; no path/execution claim',
        'checks':checks,'world_sha256':sha(file),'collision_boxes':len(boxes),'parent_boxes_preserved':preserved,'declared_parent_changes':changes,
        'added_collision_boxes':len(boxes)-len(parent),'models':len(world.findall('model')),'task_count':len(route['goals']),
        'observation_tasks':len(goals['observations']),'work_areas':meta['constraint_work_areas']}
    (out/'geometry.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    regions=[('Lower service bay',(-8.5,2.,-14.,-9.),{'lower_valve','under_tray_gauge','lower_rear_panel'}),
        ('Duct service aisle',(10.,19.,-6.2,-2.7),{'duct_low_gauge','duct_upper_instrument'}),
        ('Upper maintenance aisle',(-11.,-3.,2.7,6.),{'upper_low_gauge','upper_device_panel'})]
    fig,axes=plt.subplots(2,3,figsize=(17,9))
    for col,(title,bounds,ids) in enumerate(regions):
        top,side=axes[0,col],axes[1,col]
        for b in boxes:
            lo,hi=b['low'],b['high']
            if hi[0]<bounds[0] or lo[0]>bounds[1] or hi[1]<bounds[2] or lo[1]>bounds[3]:continue
            color='#829ba4' if lo[2]<.65 else '#dca45a'
            top.add_patch(Rectangle(lo[:2],*b['size'][:2],facecolor=color,alpha=.6))
            side.add_patch(Rectangle([lo[0],lo[2]],b['size'][0],b['size'][2],facecolor=color,alpha=.5))
        for g in goals['observations']:
            if g['id'] not in ids:continue
            t=np.array(g['target']);c=np.array(g['camera_position']);b=g['base_control']
            top.scatter(*b[:2],c='#205987',marker='s');top.scatter(*t[:2],c='#a12443',s=45)
            top.plot([c[0],t[0]],[c[1],t[1]],c='#a12443');top.annotate(g['id'],b[:2],xytext=(3,5),textcoords='offset points',fontsize=7)
            side.scatter(t[0],t[2],c='#a12443');side.plot([c[0],t[0]],[c[2],t[2]],c='#a12443')
        top.set(xlim=bounds[:2],ylim=bounds[2:],title=title,xlabel='World x (m)',ylabel='World y (m)');top.set_aspect('equal')
        side.set(xlim=bounds[:2],ylim=(0.,2.6),xlabel='World x (m)',ylabel='Height (m)',title='Height projection; all local y included')
        for ax in (top,side):ax.grid(alpha=.15)
    fig.suptitle('Constraint workshop: physical observation targets and three-dimensional work-area geometry\nSquares: base task states; red: target surfaces and camera centre rays; no trajectory claim')
    fig.tight_layout();fig.savefig(out/'constraint_work_areas.png',dpi=150);plt.close(fig)
    print(json.dumps(result,ensure_ascii=False));return 0 if all(checks.values()) else 1

if __name__=='__main__':raise SystemExit(main())
