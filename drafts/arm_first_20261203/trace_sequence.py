import json,subprocess,os,time
from pathlib import Path
ws=Path('/home/ubuntu/risk_mm_ws');root=ws/'reports/arm_first_20261203_01'
session=root/'actual_trace_session.json';s=json.loads(session.read_text());steps=[]
base=[str(ws/'scripts/in_env'),'env','ROS_DOMAIN_ID=204','GAZEBO_MASTER_URI=http://127.0.0.1:11504','python3']
checks=[('repeat1_prepare_1', 'test_coupled_execution.py', ['--arm-target', 'stow', '--arm-offsets', '0.018', '0.018', '0.018', '0.018', '0.018', '0.018']), ('repeat1_local_a_1', 'test_arm_first.py', ['--arm-speed', '1.4', '--distance', '.8']), ('repeat1_prepare_2', 'test_coupled_execution.py', ['--arm-target', 'stow', '--arm-offsets', '-0.018', '-0.018', '-0.018', '-0.018', '-0.018', '-0.018']), ('repeat1_local_a_2', 'test_arm_first.py', ['--arm-speed', '1.4', '--distance', '.8']), ('repeat1_prepare_3', 'test_coupled_execution.py', ['--arm-target', 'stow', '--arm-offsets', '0.018', '-0.018', '0.018', '-0.018', '0.018', '-0.018']), ('repeat1_local_a_3', 'test_arm_first.py', ['--arm-speed', '1.4', '--distance', '.8']), ('repeat1_prepare_4', 'test_coupled_execution.py', ['--arm-target', 'stow', '--arm-offsets', '-0.018', '0.018', '-0.018', '0.018', '-0.018', '0.018']), ('repeat1_local_a_4', 'test_arm_first.py', ['--arm-speed', '1.4', '--distance', '.8']), ('repeat1_prepare_5', 'test_coupled_execution.py', ['--arm-target', 'stow', '--arm-offsets', '0.012', '0.012', '0.012', '0.012', '0.012', '0.012']), ('repeat1_local_a_5', 'test_arm_first.py', ['--arm-speed', '1.4', '--distance', '.8']), ('repeat1_prepare_6', 'test_coupled_execution.py', ['--arm-target', 'stow', '--arm-offsets', '-0.012', '-0.012', '-0.012', '-0.012', '-0.012', '-0.012']), ('repeat1_local_a_6', 'test_arm_first.py', ['--arm-speed', '1.4', '--distance', '.8']), ('repeat2_prepare_1', 'test_coupled_execution.py', ['--arm-target', 'stow', '--arm-offsets', '0.018', '0.018', '0.018', '0.018', '0.018', '0.018']), ('repeat2_local_a_1', 'test_arm_first.py', ['--arm-speed', '1.4', '--distance', '.8']), ('repeat2_prepare_2', 'test_coupled_execution.py', ['--arm-target', 'stow', '--arm-offsets', '-0.018', '-0.018', '-0.018', '-0.018', '-0.018', '-0.018']), ('repeat2_local_a_2', 'test_arm_first.py', ['--arm-speed', '1.4', '--distance', '.8']), ('repeat2_prepare_3', 'test_coupled_execution.py', ['--arm-target', 'stow', '--arm-offsets', '0.018', '-0.018', '0.018', '-0.018', '0.018', '-0.018']), ('repeat2_local_a_3', 'test_arm_first.py', ['--arm-speed', '1.4', '--distance', '.8']), ('repeat2_prepare_4', 'test_coupled_execution.py', ['--arm-target', 'stow', '--arm-offsets', '-0.018', '0.018', '-0.018', '0.018', '-0.018', '0.018']), ('repeat2_local_a_4', 'test_arm_first.py', ['--arm-speed', '1.4', '--distance', '.8']), ('repeat2_prepare_5', 'test_coupled_execution.py', ['--arm-target', 'stow', '--arm-offsets', '0.012', '0.012', '0.012', '0.012', '0.012', '0.012']), ('repeat2_local_a_5', 'test_arm_first.py', ['--arm-speed', '1.4', '--distance', '.8']), ('repeat2_prepare_6', 'test_coupled_execution.py', ['--arm-target', 'stow', '--arm-offsets', '-0.012', '-0.012', '-0.012', '-0.012', '-0.012', '-0.012']), ('repeat2_local_a_6', 'test_arm_first.py', ['--arm-speed', '1.4', '--distance', '.8'])]
status='failed'
try:
 for name,script,args in checks:
  begin=time.monotonic();cmd=base+[str(ws/'scripts/validation'/script),'--session',str(session)]+args
  with (root/('actual_trace_'+name+'.log')).open('x') as log:
   r=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,timeout=210)
  steps.append(dict(name=name,command=cmd,returncode=r.returncode,wall_s=time.monotonic()-begin))
  (root/'actual_trace_driver_result.json').write_text(json.dumps(dict(status='running',steps=steps),indent=2)+'\n')
  if r.returncode:raise RuntimeError(name+' failed')
 status='passed'
except Exception as e:steps.append(dict(error=str(e)))
finally:
 current=json.loads((ws/'reports/gazebo_headless_latest.json').read_text())
 if current['pid']==s['pid'] and current['domain_id']==204:
  r=subprocess.run([str(ws/'scripts/in_env'),'python3',str(ws/'scripts/validation/start_gazebo.py'),'--headless','--stop'],capture_output=True,text=True,timeout=40)
  (root/'actual_trace_stop.log').write_text(r.stdout+r.stderr);steps.append(dict(name='stop_own204',returncode=r.returncode))
 else:steps.append(dict(error='latest session differs; not stopping'))
 (root/'actual_trace_driver_result.json').write_text(json.dumps(dict(status=status,steps=steps),indent=2)+'\n')
