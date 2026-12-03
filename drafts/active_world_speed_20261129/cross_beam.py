import json, math, time, csv
from pathlib import Path
import rclpy, yaml
from rclpy.qos import qos_profile_sensor_data
from risk_mm_interfaces.msg import CoupledStatus
from risk_mm_interfaces.srv import PlanCoupled,ExecutePlan
from std_srvs.srv import Trigger
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter,ParameterValue,ParameterType
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import String
r=Path('/home/ubuntu/risk_mm_ws');base=r/'reports/active_world_speed_20261129_01';session=json.loads((base/'gazebo_start.json').read_text());folder=Path(session['report_dir']);output=base/'cross_beam_default_02';output.mkdir();rclpy.init();node=rclpy.create_node('active_cross_beam_validation');data={};clients=[];subscriptions=[];started=time.monotonic();report=dict(status='failed',scope='single coupled beam-crossing attempt; not full mission or adaptive switching',session=str(folder),execution_started=False,execution_completed=False,speed_limits=[.75,1.4,1.5],phases=[]);raw=(output/'measured.jsonl').open('w');last={};peaks={'base_speed_m_s':0.,'yaw_rad_s':0.,'arm_speed_rad_s':[0.]*6};joint_min=[math.inf]*6;joint_max=[-math.inf]*6

def receive(m):
 data['state']=m
 if not report['phases'] or report['phases'][-1]['phase']!=m.phase:report['phases'].append(dict(phase=m.phase,reason=m.reason,wall_s=time.monotonic()-started))
def measured(m,kind):
 stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 if kind=='odom':
  v=m.twist.twist;speed=math.hypot(v.linear.x,v.linear.y);peaks['base_speed_m_s']=max(peaks['base_speed_m_s'],speed);peaks['yaw_rad_s']=max(peaks['yaw_rad_s'],abs(v.angular.z));p=m.pose.pose.position;row=dict(kind=kind,time_s=stamp,position=[p.x,p.y,p.z],twist=[v.linear.x,v.linear.y,v.angular.z])
 else:
  index={name:i for i,name in enumerate(m.name)}
  for j in range(6):
   k=index.get('xarm6_joint'+str(j+1))
   if k is not None and k<len(m.position):
    joint_min[j]=min(joint_min[j],m.position[k]);joint_max[j]=max(joint_max[j],m.position[k])
    if k<len(m.velocity):peaks['arm_speed_rad_s'][j]=max(peaks['arm_speed_rad_s'][j],abs(m.velocity[k]))
  row=dict(kind=kind,time_s=stamp,names=m.name,position=list(m.position),velocity=list(m.velocity))
 if stamp-last.get(kind,-1)>.019:raw.write(json.dumps(row)+'\n');last[kind]=stamp
subscriptions.append(node.create_subscription(CoupledStatus,'/coupled/status',receive,10))
subscriptions.append(node.create_subscription(Odometry,'/ground_truth/odom',lambda m:measured(m,'odom'),qos_profile_sensor_data))
subscriptions.append(node.create_subscription(JointState,'/joint_states',lambda m:measured(m,'joints'),qos_profile_sensor_data))
subscriptions.append(node.create_subscription(String,'/inspection/capture_status',lambda m:data.update(capture=json.loads(m.data)),10))
def wait(condition,timeout=30):
 end=time.monotonic()+timeout
 while time.monotonic()<end:
  rclpy.spin_once(node,timeout_sec=.01)
  if condition():return
 raise TimeoutError(str(data.get('state')))
def call(kind,topic,request):
 client=node.create_client(kind,topic);clients.append(client);assert client.wait_for_service(timeout_sec=5),topic
 future=client.call_async(request);wait(future.done,20);return future.result()
try:
 wait(lambda:data.get('state') and data['state'].map_ready and data['state'].feedback_ready,60)
 assert data['state'].phase not in ('PLANNING','EXECUTING','ALIGNING','SETTLING')
 report['explicit_runtime_override']={}
 state=data['state'];report['initial_state']=list(state.state);goal=state.state.tolist() if hasattr(state.state,'tolist') else list(state.state)
 target=yaml.safe_load((folder/'inputs/selected_patrol.yaml').read_text())['goals'][0];goal=[float(v) for v in target['base']+target['arm']];goal[2]=math.remainder(goal[2]-math.pi,2*math.pi);report['goal']=goal
 request=PlanCoupled.Request(task_id='single_beam_fast',model_signature=state.model_signature,map_revision=state.map_revision,goal=goal,speed_limits=report['speed_limits']);response=call(PlanCoupled,'/coupled/plan',request);assert response.accepted,response.reason;plan=response.plan_id;report['plan_id']=plan
 wait(lambda:data['state'].plan_id==plan and data['state'].phase!='PLANNING',90);state=data['state'];report.update(candidate_generated=state.candidate_generated,validation_passed=state.validation_passed,planning_wall_s=state.planning_wall_s,validation_wall_s=state.validation_wall_s,duration_s=state.duration_s,planning_reason=state.reason)
 assert state.ready_to_execute,state.reason
 response=call(ExecutePlan,'/coupled/execute',ExecutePlan.Request(plan_id=plan,model_signature=state.model_signature,map_revision=state.plan_map_revision));assert response.accepted,response.reason
 wait(lambda:data['state'].plan_id==plan and data['state'].phase in ('COMPLETED','HOLD'),state.duration_s+40);state=data['state'];report.update(execution_started=state.execution_started,execution_completed=state.execution_completed,execution_success=state.execution_success,execution_reason=state.reason,final_state=list(state.state));assert state.execution_success and state.execution_completed,state.reason
 report['status']='passed'
except Exception as e:report['reason']=str(e)
finally:
 try:call(Trigger,'/simulation/stop',Trigger.Request())
 except Exception as e:report['stop_error']=str(e)
 raw.close();report['measured_peaks']=peaks;report['joint_range_rad']=[b-a if math.isfinite(a) else None for a,b in zip(joint_min,joint_max)];report['capture_status']=data.get('capture');report['wall_s']=time.monotonic()-started
 (output/'validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n');print(json.dumps(report,ensure_ascii=False,indent=2));node.destroy_node();rclpy.shutdown()
