#!/usr/bin/env python3
"""Independent geometry and task-complexity audit; 2D routes are not robot plans."""
import argparse
import hashlib
import heapq
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.ndimage import distance_transform_edt,label
from test_factory_world import pose,canonical

ROOT=Path(__file__).resolve().parents[2]

def boxes_from_sdf(world):
    result=[]
    for m in world.findall('model'):
        if m.get('name')=='floor':continue
        for link in m.findall('link'):
            for c in link.findall('collision'):
                size=c.findtext('geometry/box/size')
                if size is None:
                    if c.find('geometry/plane') is not None:continue
                    raise ValueError('unsupported world collision')
                a=np.array(list(map(float,size.split())));t=pose(m)@pose(link)@pose(c)
                corners=np.array([[x,y,z,1.] for x in [-a[0]/2,a[0]/2] for y in [-a[1]/2,a[1]/2] for z in [-a[2]/2,a[2]/2]])
                p=(t@corners.T).T[:,:3];low=p.min(0);high=p.max(0)
                result.append({'model':m.get('name'),'part':c.get('name'),'low':low,'high':high,'center':(low+high)/2,'size':high-low})
    return result

def valid_floor(world,bounds):
    models=world.findall("model[@name='floor']")
    if len(models)!=1:return False
    m=models[0];pairs=[(link,c) for link in m.findall('link') for c in link.findall('collision')]
    if len(pairs)!=1:return False
    link,c=pairs[0];t=pose(m)@pose(link)@pose(c)
    if not np.allclose(t[:3,:3],np.eye(3),rtol=0,atol=1e-8):return False
    if c.find('geometry/plane') is not None:return abs(t[2,3])<1e-8
    text=c.findtext('geometry/box/size')
    if text is None:return False
    size=np.array(list(map(float,text.split())))
    if len(size)!=3 or not np.isfinite(size).all() or (size<=0).any():return False
    lo=t[:3,3]-size/2;hi=t[:3,3]+size/2
    return bool(abs(hi[2])<1e-8 and lo[0]<=bounds[0] and hi[0]>=bounds[1] and lo[1]<=bounds[2] and hi[1]>=bounds[3])

def raster(boxes,bounds,resolution,height):
    xs=np.arange(bounds[0]+resolution/2,bounds[1],resolution);ys=np.arange(bounds[2]+resolution/2,bounds[3],resolution)
    occupied=np.zeros((len(ys),len(xs)),dtype=bool)
    for b in boxes:
        if b['high'][2]<height[0] or b['low'][2]>height[1]:continue
        xi=(xs>=b['low'][0])&(xs<=b['high'][0]);yi=(ys>=b['low'][1])&(ys<=b['high'][1]);occupied[np.ix_(yi,xi)]=True
    occupied[:1,:]=True;occupied[-1:,:]=True;occupied[:,:1]=True;occupied[:,-1:]=True
    return occupied,xs,ys

def route(free,start,goal,bounds,res):
    def cell(p):return (int((p[1]-bounds[2])/res),int((p[0]-bounds[0])/res))
    a,b=cell(start),cell(goal)
    if not all(0<=p[0]<free.shape[0] and 0<=p[1]<free.shape[1] and free[p] for p in [a,b]):return None
    queue=[(0.,a)];cost={a:0.};parent={}
    dirs=[(y,x) for y in [-1,0,1] for x in [-1,0,1] if y or x]
    while queue:
        _,p=heapq.heappop(queue)
        if p==b:
            path=[p]
            while path[-1]!=a:path.append(parent[path[-1]])
            return np.array(path[::-1])
        g=cost[p]
        for dy,dx in dirs:
            q=(p[0]+dy,p[1]+dx)
            if not(0<=q[0]<free.shape[0] and 0<=q[1]<free.shape[1]) or not free[q]:continue
            if dy and dx and not(free[p[0]+dy,p[1]] and free[p[0],p[1]+dx]):continue
            v=g+math.hypot(dx,dy)*res
            if v+1e-9>=cost.get(q,float('inf')):continue
            cost[q]=v;parent[q]=p
            h=math.hypot(q[0]-b[0],q[1]-b[1])*res
            heapq.heappush(queue,(v+h,q))
    return None

def simplify(points,tolerance=.30):
    if len(points)<3:return points
    delta=points[-1]-points[0];length=np.linalg.norm(delta)
    if length==0:return points[[0,-1]]
    distance=np.abs(np.cross(delta,points-points[0]))/length;i=int(np.argmax(distance))
    if distance[i]<=tolerance:return points[[0,-1]]
    return np.concatenate([simplify(points[:i+1],tolerance)[:-1],simplify(points[i:],tolerance)])

def audit(world_file,metadata_file,out):
    meta=json.loads(metadata_file.read_text());w=ET.parse(world_file).getroot().find('world');boxes=boxes_from_sdf(w)
    declared={(b['model'],b['part']):b for b in meta['collision_boxes']}
    checks={'identity':hashlib.sha256(world_file.read_bytes()).hexdigest()==meta['world_sha256'],
      'complete_box_count':len(boxes)==len(declared)==len(meta['collision_boxes']),
      'all_box_transforms_match':all((b['model'],b['part']) in declared and all(np.allclose(b[k],declared[(b['model'],b['part'])][k],rtol=0,atol=1e-8) for k in ['center','size']) for b in boxes),
      'all_static':all(m.findtext('static')=='true' for m in w.findall('model')),'no_external_assets':not w.findall('.//uri'),
      'single_valid_support_surface':valid_floor(w,meta['map_bounds'])}
    old=ET.parse(ROOT/'src/mm_bringup/worlds/s6_factory_inspection_v1.world').getroot().find('world')
    checks['original_physics']=canonical(old.find('physics'))==canonical(w.find('physics'))
    checks['original_gravity']=canonical(old.find('gravity'))==canonical(w.find('gravity'))
    preserved=0
    for asset in meta['reused_equipment']:
        source=old.find(f"model[@name='{asset['source_model']}']/link")
        current=w.find(f"model[@name='{asset['model']}']/link")
        if canonical(source)!=canonical(current):raise ValueError('reused equipment local geometry changed')
        preserved+=len(source.findall('collision'))
    if meta['reused_equipment']:checks['original_equipment_preserved']=True
    if 'aisle_centers_y' in meta:
        checks['six_declared_aisles']=len(meta['aisle_centers_y'])==6
        checks['equipment_in_four_numbered_rows']=all(any(e.get('row')==i for e in meta['equipment']) for i in range(1,5))
        checks['old_four_room_walls_absent']=w.find("model[@name='building']") is None
        checks['overhead_and_side_geometry_present']=all(w.find(f"model[@name='{name}']") is not None for name in ['tobacco_horizontal_duct','tobacco_services','tobacco_cross_beam_aisle3','tobacco_low_service_branch'])
    bounds=meta['map_bounds'];res=.1;occ,xs,ys=raster(boxes,bounds,res,(.05,.65));dist=distance_transform_edt(~occ)*res
    # Circumscribed circular footprint is a geometric diagnostic only. It
    # omits arm, heading, steering and source ESDF conservatism.
    radius=.50;free=dist>radius;components,n=label(free);sizes=np.bincount(components.ravel());sizes[0]=0
    rows=[];paths=[]
    for task in meta['evaluation_tasks']:
        path=route(free,task['start'],task['goal'],bounds,res)
        row={**task,'disc_route_exists':path is not None,'diagnostic_radius_m':radius}
        if path is not None:
            points=np.column_stack((bounds[0]+(path[:,1]+.5)*res,bounds[2]+(path[:,0]+.5)*res))
            length=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum());straight=math.dist(task['start'][:2],task['goal'][:2]);coarse=simplify(points)
            angles=np.unwrap(np.arctan2(np.diff(coarse,axis=0)[:,1],np.diff(coarse,axis=0)[:,0]));turns=np.abs(np.diff(angles))
            row.update(disc_route_length_m=length,straight_distance_m=straight,detour_ratio=length/straight,
              heading_changes_over_30deg=int(np.count_nonzero(turns>math.pi/6)),total_heading_change_rad=float(turns.sum()),
              minimum_center_to_base_obstacle_m=float(dist[path[:,0],path[:,1]].min()),simplified_route_xy=coarse.tolist())
            paths.append((task,points))
        rows.append(row)
    overhead,_,_=raster(boxes,bounds,res,(1.0,1.6));overhead_only=overhead&~occ
    patrol=[];patrol_paths=[];previous=meta['patrol_origin_control'];total=0.
    for goal in meta['patrol_waypoints_control']+[{'id':'return_origin','base':meta['patrol_origin_control']}]:
        path=route(free,previous,goal['base'],bounds,res)
        length=None if path is None else float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum()*res)
        patrol.append({'id':goal['id'],'start':previous,'goal':goal['base'],'disc_route_exists':path is not None,'disc_route_length_m':length})
        if length is not None:
            total+=length
            patrol_paths.append(np.column_stack((bounds[0]+(path[:,1]+.5)*res,bounds[2]+(path[:,0]+.5)*res)))
        previous=goal['base']
    report={'status':'passed' if all(checks.values()) else 'failed','scope':'independent static SDF/metadata audit and 2D disc geometry; not nine-dimensional planning, execution, or mode-feasibility evidence',
      'checks':checks,'hall_area_m2':math.prod(meta['dimensions_m']),'original_area_m2':240,'area_ratio':math.prod(meta['dimensions_m'])/240,
      'models':len(w.findall('model')),'visuals':len(w.findall('.//visual')),'collision_boxes':len(boxes),'preserved_original_equipment_boxes':preserved,
      'base_height_obstacle_area_m2':float(occ.sum()*res**2),'arm_height_only_projected_area_m2':float(overhead_only.sum()*res**2),
      'disc_free_component_count':n,'largest_disc_component_area_m2':float(max(sizes)*res**2),
      'bottlenecks':meta['bottlenecks'],'tasks':rows,'patrol_segments':patrol,'patrol_disc_route_total_m':total}
    out.mkdir(parents=True,exist_ok=True);(out/'complexity.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig,ax=plt.subplots(figsize=(16,11));colors=['#a23e48','#176b87','#8c5a9f','#a86d14','#1a8d5d','#3c4c9c']
    for b in boxes:
        height=b['low'][2];color='#7c949e' if height<.65 else '#dfa447'
        ax.add_patch(Rectangle(b['low'][:2],*b['size'][:2],color=color,alpha=.75 if height<.65 else .45,lw=0))
    for i,(task,points) in enumerate(paths):
        color=colors[i%len(colors)];ax.plot(points[:,0],points[:,1],color=color,lw=1.7,label=task['id']);ax.scatter(*task['start'][:2],s=35,c=color,marker='s');ax.scatter(*task['goal'][:2],s=45,c=color,marker='*')
    for z in meta['zones']:
        b=z['bounds'];ax.text((b[0]+b[1])/2,(b[2]+b[3])/2,z['name'].replace('_','\n'),ha='center',va='center',fontsize=9,bbox={'facecolor':'white','alpha':.7,'edgecolor':'none'})
    for e in meta['equipment']:
        if 'code' in e:ax.text(*e['origin'][:2],e['code'],ha='center',va='center',fontsize=6,color='black')
    for gate in meta['bottlenecks']:
        height=gate['bottom_m'] if 'bottom_m' in gate else gate['beam_bottom_m']
        ax.annotate(f"h={height:.2f}m",gate['center'],xytext=(5,8),textcoords='offset points',fontsize=8)
    for i,g in enumerate(meta['patrol_waypoints_control']):
        ax.scatter(*g['base'][:2],s=18,c='black');ax.annotate(str(i+1),g['base'][:2],xytext=(4,4),textcoords='offset points',fontsize=8)
    ax.set(xlim=bounds[:2],ylim=bounds[2:4],xlabel='World x (m)',ylabel='World y (m)',title='60 x 40 m factory hall — geometry and diagnostic routes\nGrey: base-height obstacles; orange: higher structures; routes: 0.50 m disc only')
    ax.set_aspect('equal');ax.grid(alpha=.15);ax.legend(loc='upper left',fontsize=8,ncol=3);fig.tight_layout();fig.savefig(out/'large_factory_layout.png',dpi=160);plt.close(fig)
    fig,ax=plt.subplots(figsize=(16,11))
    for b in boxes:
        ax.add_patch(Rectangle(b['low'][:2],*b['size'][:2],color='#7c949e' if b['low'][2]<.65 else '#dfa447',alpha=.65,lw=0))
    for e in meta['equipment']:
        if 'code' in e:ax.text(*e['origin'][:2],e['code'],ha='center',va='center',fontsize=6)
    for points in patrol_paths:
        ax.plot(points[:,0],points[:,1],color='#146887',lw=1.8)
        mid=len(points)//2
        if len(points)>5:ax.annotate('',xy=points[min(mid+4,len(points)-1)],xytext=points[max(0,mid-4)],arrowprops={'arrowstyle':'->','color':'#146887'})
    for i,g in enumerate(meta['patrol_waypoints_control']):
        ax.scatter(*g['base'][:2],s=30,c='#a12443');ax.annotate(f"{i+1}: {g['id']}",g['base'][:2],xytext=(5,6),textcoords='offset points',fontsize=7)
    ax.scatter(*meta['patrol_origin_control'][:2],s=65,c='green',marker='s',label='captured-origin nominal position')
    ax.set(xlim=bounds[:2],ylim=bounds[2:4],xlabel='World x (m)',ylabel='World y (m)',title=f'Ordered factory patrol: {len(patrol)-1} points and return — {total:.1f} m diagnostic route\n2D 0.50 m disc connectivity only; actual nine-dimensional trajectories are validated separately')
    ax.set_aspect('equal');ax.grid(alpha=.15);ax.legend(loc='upper left',fontsize=8);fig.tight_layout();fig.savefig(out/'patrol_geometry.png',dpi=160);plt.close(fig)
    print(json.dumps({k:report[k] for k in ['status','checks','hall_area_m2','area_ratio','collision_boxes','arm_height_only_projected_area_m2']}));print(json.dumps(rows,indent=2))
    return 0 if all(checks.values()) and all(r['disc_route_exists'] for r in rows+patrol) else 1

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--world',type=Path,default=ROOT/'src/mm_bringup/worlds/s8_factory_hall_v1.world');parser.add_argument('--report-dir',type=Path,required=True);a=parser.parse_args();raise SystemExit(audit(a.world,a.world.with_suffix('.json'),a.report_dir))
