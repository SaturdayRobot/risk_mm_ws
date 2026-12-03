from pathlib import Path
import json, yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
r=Path('/home/ubuntu/risk_mm_ws');w=json.loads((r/'src/mm_bringup/worlds/s7_active_inspection_v1.json').read_text());task=yaml.safe_load((r/'src/mm_bringup/config/patrol_active_v1.yaml').read_text())
fig,ax=plt.subplots(figsize=(10,8))
for box in w['collision_boxes']:
 x,y,z=box['center'];sx,sy,sz=box['size'];bottom=z-sz/2
 color='#d17a20' if bottom>.8 else '#52616b'
 ax.add_patch(Rectangle((x-sx/2,y-sy/2),sx,sy,facecolor=color,alpha=.65))
 ax.text(x,y,box['name'].replace('_','\n')+'\nzmin=%.2fm'%bottom,fontsize=7,ha='center',va='center')
points=[[-1.597,-2]]+[g['base'][:2] for g in task['goals']]+[[-1.597,-2]]
for i,g in enumerate(task['goals']):
 x,y,yaw=g['base'];ax.plot(x,y,'o',color='#226fc5');ax.text(x+.08,y+.12,f'T{i+1}',color='#226fc5',weight='bold')
ax.plot(*points[0],'*',ms=12,color='green',label='S / return')
ax.set(xlim=(-4.5,4.5),ylim=(-3.5,3.5),xlabel='world X (m)',ylabel='world Y (m)',title='Active inspection development world\n13 collision boxes; overhead + side fixtures + four turning sections')
ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(loc='upper right');fig.tight_layout();fig.savefig(r/'reports/active_world_speed_20261129_01/world_layout.png',dpi=140)
