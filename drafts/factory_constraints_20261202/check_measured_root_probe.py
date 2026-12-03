from pathlib import Path
import copy,hashlib,json,os,subprocess,sys,yaml
root=Path('/home/ubuntu/risk_mm_ws');r=root/'reports/factory_constraints_20261202_01/measured_root_probe_checks';r.mkdir();frozen=json.loads((root/'reports/gazebo_headless_20261202_160733/inputs/code_identity.json').read_text());sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
for path,value in frozen['static_consumers']['mm_bringup/simulation_runtime']['static_archives_sha256'].items():assert sha(root/path)==value,path
changed=[path for path,value in frozen['installed_executables'].items() if sha(root/path)!=value];assert changed==['install/risk_mm_runtime/lib/risk_mm_runtime/scene_state_probe'],changed
sys.path.insert(0,str(root/'scripts/validation'));from start_gazebo import check_static_consumers
consumers=check_static_consumers(root)
base=yaml.safe_load((root/'reports/factory_constraints_20261202_01/steering_reserve_bounds_checks/input.yaml').read_text());probe=root/'install/risk_mm_runtime/lib/risk_mm_runtime/scene_state_probe';cases=[]
def run(name,data):
 inp=r/(name+'.yaml');out=r/(name+'_report.yaml');inp.write_text(yaml.safe_dump(data));q=subprocess.run([str(probe),str(inp),str(out)],env=dict(os.environ,ROS_DOMAIN_ID='140',ROS_LOCALHOST_ONLY='1'),capture_output=True,text=True);(r/(name+'.log')).write_text(q.stdout+q.stderr);result=yaml.safe_load(out.read_text());cases.append({'case':name,'returncode':q.returncode,'status':result['status'],'reason':result.get('reason')});return q.returncode,result
rc,old=run('legacy',base);assert rc==0 and old['accepted_states']==1 and old['rejected_states']==3
data=copy.deepcopy(base);data['states']=[copy.deepcopy(base['states'][0]),copy.deepcopy(base['states'][0])];data['states'][0].update(id='explicit_zero',root_height_roll_pitch=[0.,0.,0.]);data['states'][1].update(id='height_outside',root_height_roll_pitch=[4.,0.,0.]);rc,new=run('explicit',data);assert rc==0 and new['states'][0]['valid'] and not new['states'][1]['valid'] and 'outside' in new['states'][1]['reason']
for name,value in [('bad_dimension',[0.,0.]),('nonfinite',[0.,float('nan'),0.])]:
 d=copy.deepcopy(data);d['states']=d['states'][:1];d['states'][0]['root_height_roll_pitch']=value;rc,res=run(name,d);assert rc!=0 and res['status']=='failed'
d=copy.deepcopy(data);d['compute_constraint_geometry']=True;rc,res=run('planar_geometry_rejects_root',d);assert rc!=0 and 'mesh checks only' in res['reason']
report={'status':'passed','runtime_static_archives_identical_to_executed':True,'changed_executables':changed,'cases':cases,'static_consumers':consumers};(r/'report.json').write_text(json.dumps(report,indent=2)+'\n');print('legacy / explicit root / 3 negatives / unchanged runtime archives / 7 consumers passed')
