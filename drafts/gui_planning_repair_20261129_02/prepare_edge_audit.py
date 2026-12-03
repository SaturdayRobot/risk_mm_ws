from pathlib import Path
import yaml,math,json
r=Path('/home/ubuntu/risk_mm_ws');d=r/'reports/gui_planning_repair_20261129_02'
for case,source,params in [('actual',d/'baseline.yaml',d/'baseline_params.yaml'),('previous',d/'l1_previous_actual/candidate.yaml',d/'l1_previous_actual/params.yaml')]:
 z=yaml.safe_load(source.read_text());path=z['search_path'];dense=[];locations=[]
 for edge,(a,b) in enumerate(zip(path,path[1:])):
  delta=[y-x for x,y in zip(a,b)];delta[2]=math.remainder(delta[2],2*math.pi);n=max(5,math.ceil(math.hypot(*delta[:2])/.01),math.ceil(abs(delta[2])/.01),math.ceil(max(map(abs,delta[3:]))/.01))
  for k in range(n):dense.append([x+v*k/n for x,v in zip(a,delta)]);locations.append({'edge':edge,'fraction':k/n})
 dense.append(path[-1]);locations.append({'edge':len(path)-2,'fraction':1.})
 z['search_path']=dense;(d/(case+'_edge_states.yaml')).write_text(yaml.safe_dump(z));(d/(case+'_edge_locations.json')).write_text(json.dumps(locations)+'\n')
 p=yaml.safe_load(params.read_text());v=p['/**']['ros__parameters'];v['probe.source_geometry_input_file']=str(d/(case+'_edge_states.yaml'));v['report_file']=str(d/(case+'_edge_audit.yaml'));(d/(case+'_edge_params.yaml')).write_text(yaml.safe_dump(p))
 print(case,len(path),len(dense))
