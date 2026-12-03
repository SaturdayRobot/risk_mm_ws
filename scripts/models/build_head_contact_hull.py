#!/usr/bin/env python3
"""Derive a conservative head contact hull from the original collision STL."""
from pathlib import Path
import argparse,hashlib,json,struct,xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull
from ament_index_python.packages import get_package_share_directory as share
ROOT=Path(__file__).resolve().parents[2]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
 p=argparse.ArgumentParser();p.add_argument('--output-dir',type=Path,default=ROOT/'src/mm_bringup/meshes/contact');a=p.parse_args();a.output_dir.mkdir(parents=True,exist_ok=True)
 urdf=ROOT/'src/description/rangermini_description/urdf/rangermini_xarm6.urdf';link=ET.parse(urdf).getroot().find("link[@name='head_link']");collisions=link.findall('collision');assert len(collisions)==1
 mesh=collisions[0].find('geometry/mesh');uri=mesh.get('filename');package,relative=uri.removeprefix('package://').split('/',1);source=Path(share(package))/relative
 assert np.array_equal(np.fromstring(mesh.get('scale','1 1 1'),sep=' '),np.ones(3))
 origin=collisions[0].find('origin')
 if origin is not None:
  for k in ['xyz','rpy']:assert np.all(np.fromstring(origin.get(k,'0 0 0'),sep=' ')==0)
 raw=source.read_bytes();count=struct.unpack_from('<I',raw,80)[0];assert len(raw)==84+50*count
 dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('attr','<u2')]);points=np.unique(np.frombuffer(raw,dtype=dtype,offset=84,count=count)['v'].reshape(-1,3).astype(float),axis=0)
 assert np.isfinite(points).all();hull=ConvexHull(points);triangles=points[hull.simplices].copy()
 for i,t in enumerate(triangles):
  if np.dot(np.cross(t[1]-t[0],t[2]-t[0]),hull.equations[i,:3])<0:triangles[i]=t[[0,2,1]]
 normals=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0]);norm=np.linalg.norm(normals,axis=1);assert np.all(norm>1e-16);normals/=norm[:,None]
 violation=float(np.max(points@hull.equations[:,:3].T+hull.equations[:,3]));assert violation<1e-10
 edges={}
 for face in hull.simplices:
  for x,y in zip(face,np.roll(face,-1)):
   key=tuple(sorted([int(x),int(y)]));edges[key]=edges.get(key,0)+1
 assert set(edges.values())=={2} and len(hull.vertices)-len(edges)+len(triangles)==2 and hull.volume>0
 buf=bytearray(b'Rangermini head collision conservative convex hull'.ljust(80,b'\0'));buf.extend(struct.pack('<I',len(triangles)))
 for n,t in zip(normals,triangles):buf.extend(struct.pack('<12fH',*n,*t.reshape(-1),0))
 target=a.output_dir/'head_link_convex.stl';target.write_bytes(buf)
 # STL hull vertices are original float32 coordinates, so serialization does
 # not move the enclosing surface to arbitrary rounded coordinates.
 stored=np.frombuffer(target.read_bytes(),dtype=dtype,offset=84)['v'].reshape(-1,3).astype(float);stored_hull=ConvexHull(stored);stored_violation=float(np.max(points@stored_hull.equations[:,:3].T+stored_hull.equations[:,3]));assert stored_violation<1e-10
 report={'status':'passed','scope':'original head collision mesh inside closed conservative convex hull; no physical contact/execution claim','source_uri':uri,'source_sha256':sha(source),'robot_urdf_sha256':sha(urdf),'asset':'meshes/contact/'+target.name,'asset_sha256':sha(target),'original_unique_vertices':len(points),'hull_vertices':len(hull.vertices),'triangles':len(triangles),'volume_m3':hull.volume,'max_original_vertex_plane_violation_m':stored_violation,'closed_manifold':True,'euler_characteristic':2,'coordinate_frame':'unchanged head_link collision frame','derivation':'scipy.spatial.ConvexHull; original mesh licence and provenance retained'}
 (a.output_dir/'SOURCE.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
if __name__=='__main__':main()
