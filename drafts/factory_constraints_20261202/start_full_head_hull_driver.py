"""Launch the existing patrol acceptance tool durably, retaining its real exit code."""
from pathlib import Path
import argparse,json,os,re,subprocess,sys
parser=argparse.ArgumentParser()
parser.add_argument('--label',default='actual_full_head_hull')
args=parser.parse_args()
assert re.fullmatch('[a-z0-9_]+',args.label)
root=Path('/home/ubuntu/risk_mm_ws');r=root/'reports/factory_constraints_20261202_01'
session=r/(args.label+'_session.json');s=json.loads(session.read_text());folder=Path(s['report_dir'])
assert s['domain_id']==202 and s['gazebo_master_uri']=='http://127.0.0.1:11502'
stat=Path(f'/proc/{s["pid"]}/stat').read_text().rsplit(') ',1)[1].split()[19]
assert stat==s['process_start_ticks']
cmd=[str(root/'scripts/in_env'),'python3',str(root/'scripts/validation/test_patrol.py'),'--session',str(session),'--speeds','1','1.8','2','--timeout-s','2500','--ready-timeout-s','150','--initial-plan-timeout-s','50','--max-planning-ms','35000']
result=r/(args.label+'_driver_result.json');log=r/(args.label+'_runner.log');record=r/(args.label+'_driver.json')
assert not record.exists(),'Do not launch a duplicate driver; inspect the recorded process first.'
code='import subprocess,sys,json,pathlib,datetime; p=subprocess.run(json.loads(sys.argv[1])); pathlib.Path(sys.argv[2]).write_text(json.dumps({"returncode":p.returncode,"finished_at":datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8))).isoformat(timespec="seconds")},indent=2)); raise SystemExit(p.returncode)'
with log.open('x') as output:
 p=subprocess.Popen([sys.executable,'-c',code,json.dumps(cmd),str(result)],cwd=root,
  env=dict(os.environ,ROS_DOMAIN_ID='202',ROS_LOG_DIR=str(folder/'validation_ros')),
  stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
record.write_text(json.dumps({'pid':p.pid,'pgid':os.getpgid(p.pid),'start_ticks':Path(f'/proc/{p.pid}/stat').read_text().rsplit(') ',1)[1].split()[19],'session':str(session),'command':cmd,'result':str(result),'log':str(log)},indent=2)+'\n')
print(json.dumps({'driver_pid':p.pid,'session':str(folder),'result':str(result)}))
