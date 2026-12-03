import argparse,json,math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
p=argparse.ArgumentParser();p.add_argument('--session',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();d=json.loads(a.session.read_text());s=Path(d['report_dir']);m=json.loads(Path(d['selected_inputs']['world_metadata_file']).read_text());rows=[]
with (s/'patrol_trace_1.jsonl').open() as f:
 for line in f:
  try:rows.append(json.loads(line))
  except json.JSONDecodeError:pass
xy=np.array([r['state'][:2] for r in rows]);fig,ax=plt.subplots(figsize=(14,10))
for b in m['collision_boxes']:
 c=b['center'];size=b['size'];low=c[2]-size[2]/2;high=c[2]+size[2]/2
 if high<.05:continue
 ground=low<.65
 ax.add_patch(Rectangle((c[0]-size[0]/2,c[1]-size[1]/2),size[0],size[1],facecolor='#718792' if ground else 'none',edgecolor='#506670' if ground else '#cb912b',alpha=.75 if ground else .65,linewidth=.6,linestyle='-' if ground else '--'))
ax.plot(xy[:,0],xy[:,1],color='#0965d8',linewidth=1.8,label='Measured base trajectory')
start=xy[0];ax.scatter(*start,marker='s',c='#159447',s=55,label='Measured origin',zorder=5)
for i,g in enumerate(m['patrol_waypoints_control']):
 b=g['base'];ax.scatter(*b[:2],s=7,c='#912a45');ax.text(b[0]+.15,b[1]+.15,str(i+1),fontsize=6)
ax.scatter(*xy[-1],marker='o',s=35,c='#0965d8',label='Last measurement',zorder=5)
progress=s/'patrol_progress_1.json';r=json.loads(progress.read_text()) if progress.exists() else {};length=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum())
ax.set(title=f'Tobacco utility workshop: measured patrol ({r.get("visited",0)}/42 points; {r.get("phase","unknown")})',xlabel='World x (m)',ylabel='World y (m)',xlim=(-31,31),ylim=(-21,21));ax.set_aspect('equal');ax.grid(alpha=.15);ax.legend(loc='upper right');fig.tight_layout();a.output.parent.mkdir(parents=True,exist_ok=True);fig.savefig(a.output,dpi=160)
a.output.with_suffix('.json').write_text(json.dumps({'session':str(s),'source_world_sha256':m['world_sha256'],'progress':r,'samples':len(rows),'first_ros_s':rows[0]['ros_s'],'last_ros_s':rows[-1]['ros_s'],'measured_xy_length_m':length,'claim':'measured sampled base path, not continuous safety or complete mission proof'},indent=2)+'\n')
print(json.dumps({'plot':str(a.output),'points':r.get('visited'),'measured_m':length,'samples':len(rows)}))
