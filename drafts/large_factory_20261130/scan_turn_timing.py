import yaml,json,numpy as np
from pathlib import Path
root=Path('reports/large_factory_20261130_01/moving_turn9');x=yaml.load((root/'baseline/candidate.yaml').read_text(),Loader=yaml.CSafeLoader);rows=x['raw_points'];t=np.array([r['time_s'] for r in rows]);T=t[-1];p=np.array([r['position'] for r in rows]);v=np.array([r['velocity'] for r in rows]);a=np.array([r['acceleration'] for r in rows]);c=np.cos(p[:,2]);sn=np.sin(p[:,2]);V=c*v[:,0]+sn*v[:,1];A=c*a[:,0]+sn*a[:,1];W=v[:,2];B=a[:,2];pos=np.array(yaml.safe_load((root/'baseline/params.yaml').read_text())['/**']['ros__parameters']['controller.wheel_positions']).reshape(4,2)
def check(knots,scales):
 knots=np.array(knots);scales=np.array(scales);i=np.minimum(len(knots)-2,np.maximum(0,np.searchsorted(knots,t,side='right')-1));h=knots[i+1]-knots[i];r=np.clip((t-knots[i])/h,0,1);s=scales[i]+(scales[i+1]-scales[i])*(3*r*r-2*r*r*r);d=(scales[i+1]-scales[i])*(6*r-6*r*r)/h
 vv=V/s;ww=W/s;aa=A/s**2-V*d/s**3;bb=B/s**2-W*d/s**3
 rat=[np.max(np.hypot(v[:,0],v[:,1])/s),np.max(abs(ww)/1.8),np.max(abs(v[:,3:])/s[:,None]/2),np.max(np.sqrt(abs(a[:,3:]/s[:,None]**2-v[:,3:]*d[:,None]/s[:,None]**3)/3.6))]
 for xx,yy in pos:
  jx=vv-ww*yy;jy=ww*xx;ax=aa-bb*yy;ay=bb*xx;q=jx*jx+jy*jy
  rat.extend([np.max(np.sqrt(q)),np.max(abs(jx*ay-jy*ax)/np.maximum(q,1e-12)/1.8),np.max(np.sqrt(abs(jx*ax+jy*ay)/np.maximum(np.sqrt(q),1e-12)/.1/5))])
 return float(max(rat)),int(np.argmax(rat))
best=(9,None)
for scale in np.arange(1,3.001,.05):
 for tail in np.arange(.1,3.001,.05):
  z=check([0,1.4,T-tail,T],[1,scale,scale,1])
  if z[0]<best[0]:best=(z[0],{'scale':float(scale),'tail':float(tail),'constraint':z[1]})
print('four knots',best,flush=True)
best2=(9,None)
for scale in np.arange(1,3.001,.1):
 for tailnear in np.arange(1,2.001,.05):
  for width in [.1,.2,.3,.4,.6,.8,1.0]:
   z=check([0,1.4,T-2.8,T-width,T],[1,scale,scale,tailnear,1])
   if z[0]<best2[0]:best2=(z[0],{'scale':float(scale),'near':float(tailnear),'width':width,'constraint':z[1]})
print('five knots',best2,flush=True);(root/'sampled_profile_scan.json').write_text(json.dumps({'scope':'0.02s saved raw polynomial samples only; diagnostic, not exact 2ms/public validation','four':best,'five':best2},indent=2)+'\n')
