import json,math,os,time
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from risk_mm_interfaces.msg import CoupledStatus
from risk_mm_interfaces.srv import PlanCoupled,ExecutePlan
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from rclpy.qos import qos_profile_sensor_data
root=Path('/home/ubuntu/risk_mm_ws'); report=root/'reports/gui_planning_repair_20261130_01/north_execution_attempt_2.json'
assert not report.exists(),str(report)
session=json.loads((root/'reports/gazebo_headless_latest.json').read_text());assert session['domain_id']==198 and int(os.environ['ROS_DOMAIN_ID'])==198
rclpy.init();node=rclpy.create_node('gui_fix_north_execution',parameter_overrides=[Parameter('use_sim_time',value=True)])
observed={}
trace_path=report.with_name(report.stem+'_trace.jsonl');trace=trace_path.open('x')
latest=None;begin=time.monotonic();data={'status':'failed','scope':'typed services in independent headless Gazebo, no GUI click','session':session['report_dir'],'domain':198,'phases':[]}
def receive(m):
 global latest
 latest=m
 if m.phase in ('ALIGNING','EXECUTING','SETTLING','HOLD','COMPLETED'):
  row={'ros_s':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,'elapsed_ros_s':m.elapsed_ros_s,'phase':m.phase,'state':list(m.state)}
  if 'joints' in observed:
   joint=observed['joints'];row['joint_stamp_s']=joint.header.stamp.sec+joint.header.stamp.nanosec*1e-9
   row['joint_names']=list(joint.name);row['joint_position']=list(joint.position);row['joint_velocity']=list(joint.velocity)
  for key in ('wheel_command','steer_command'):
   if key in observed:row[key]=observed[key]
  trace.write(json.dumps(row)+'\n')
 if not data['phases'] or data['phases'][-1]['phase']!=m.phase:
  data['phases'].append({'phase':m.phase,'reason':m.reason,'wall_s':time.monotonic()-begin,'candidate':m.candidate_generated,'validated':m.validation_passed,'started':m.execution_started,'completed':m.execution_completed});print(data['phases'][-1],flush=True)
sub=node.create_subscription(CoupledStatus,'/coupled/status',receive,10)
joint_sub=node.create_subscription(JointState,'/joint_states',lambda m:observed.update(joints=m),qos_profile_sensor_data)
wheel_sub=node.create_subscription(Float64MultiArray,'/wheel_velocity_controller/commands',lambda m:observed.update(wheel_command=list(m.data)),10)
steer_sub=node.create_subscription(Float64MultiArray,'/steer_position_controller/commands',lambda m:observed.update(steer_command=list(m.data)),10)
def wait(check,timeout):
 until=time.monotonic()+timeout
 while time.monotonic()<until:
  rclpy.spin_once(node,timeout_sec=.03)
  if check():return
 raise TimeoutError(str(data['phases'][-1:]))
clients=[]
def call(kind,name,request):
 c=node.create_client(kind,name);clients.append(c);assert c.wait_for_service(timeout_sec=10),name
 f=c.call_async(request);wait(f.done,20);return f.result()
try:
 wait(lambda: latest and latest.map_ready and latest.feedback_ready,90)
 start_ros=node.get_clock().now().nanoseconds*1e-9;wait(lambda:node.get_clock().now().nanoseconds*1e-9-start_ros>1.,10)
 data['initial_state']=list(latest.state);data['model_signature']=latest.model_signature
 goal=json.loads((root/'reports/gui_planning_repair_20261129_01/north_exit_gui_goal.json').read_text())['goal'];data['goal']=goal
 req=PlanCoupled.Request(task_id='north_validation_20261130_02',model_signature=latest.model_signature,map_revision=latest.map_revision,goal=goal,speed_limits=[1.,1.8,2.])
 t=time.monotonic();accepted=call(PlanCoupled,'/coupled/plan',req);assert accepted.accepted,accepted.reason;data['plan_id']=accepted.plan_id
 wait(lambda:latest.plan_id==accepted.plan_id and latest.phase!='PLANNING',150)
 data.update(candidate_generated=latest.candidate_generated,validation_passed=latest.validation_passed,planning_wall_s=latest.planning_wall_s,validation_wall_s=latest.validation_wall_s,plan_response_wall_s=time.monotonic()-t,duration_s=latest.duration_s)
 assert latest.ready_to_execute,latest.reason
 exec_begin_wall=time.monotonic();exec_begin_ros=node.get_clock().now().nanoseconds*1e-9
 ex=call(ExecutePlan,'/coupled/execute',ExecutePlan.Request(plan_id=accepted.plan_id,model_signature=latest.model_signature,map_revision=latest.plan_map_revision));assert ex.accepted,ex.reason
 wait(lambda:latest.plan_id==accepted.plan_id and latest.phase in ('COMPLETED','HOLD'),latest.duration_s*4.+45.)
 data['execution_wall_s']=time.monotonic()-exec_begin_wall;data['execution_ros_elapsed_s']=node.get_clock().now().nanoseconds*1e-9-exec_begin_ros
 data.update(execution_started=latest.execution_started,execution_completed=latest.execution_completed,execution_success=latest.execution_success,final_state=list(latest.state),execution_reason=latest.reason)
 assert latest.execution_completed and latest.execution_success,latest.reason
 data['endpoint_error_m']=math.hypot(latest.state[0]-goal[0],latest.state[1]-goal[1]);data['arm_error_rad']=max(abs(latest.state[i]-goal[i]) for i in range(3,9))
 assert data['endpoint_error_m']<.04 and data['arm_error_rad']<.03
 data['yaw_error_rad']=abs(math.remainder(latest.state[2]-goal[2],2*math.pi));assert data['yaw_error_rad']<.03
 data['status']='passed'
except Exception as e:
 data['error']=str(e)
 try:data['failure_stop']=call(Trigger,'/simulation/stop',Trigger.Request()).success
 except Exception as se:data['failure_stop_error']=str(se)
finally:
 trace.close();data['trace_file']=str(trace_path)
 data['total_wall_s']=time.monotonic()-begin;report.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n');print(json.dumps(data,ensure_ascii=False),flush=True);node.destroy_node();rclpy.shutdown()
raise SystemExit(0 if data['status']=='passed' else 1)
