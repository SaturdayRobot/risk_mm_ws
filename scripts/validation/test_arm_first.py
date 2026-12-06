#!/usr/bin/env python3
"""Exercise the explicit C++ ARM_FIRST phases through the normal plant driver."""
import argparse
import json
import math
import os
from pathlib import Path
import time
import yaml
import rclpy
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from rclpy.qos import qos_profile_sensor_data
from risk_mm_interfaces.msg import CoupledStatus
from risk_mm_interfaces.srv import PlanCoupled,ExecutePlan
from std_srvs.srv import Trigger
from gazebo_msgs.srv import GetEntityState, SetEntityState, ApplyLinkWrench, LinkRequest
from stationary_admission import await_stopped_admission
from sampled_arm_velocity import SampledArmVelocity


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--session',type=Path,required=True)
    p.add_argument('--distance',type=float,default=.8)
    p.add_argument('--arm-speed',type=float,default=2.,help='explicit per-task calibration cap; global limits remain unchanged')
    p.add_argument('--timeout-s',type=float,default=150.)
    p.add_argument('--stop-during-retract',action='store_true')
    p.add_argument('--base-disturbance-m',type=float,default=0.,help='explicit validation-only base pose jump along retained base_link X')
    p.add_argument('--base-disturbance-yaw',type=float,default=0.,help='explicit validation-only base yaw pose jump')
    p.add_argument('--hold-torque-nm',type=float,default=0.,help='validation only: .08s local joint-axis link torque during measured stow hold, at most 2Nm')
    p.add_argument('--hold-torque-joint',type=int,choices=range(1,7),default=6)
    args=p.parse_args()
    s=json.loads(args.session.read_text());folder=Path(s['report_dir'])
    if int(os.environ['ROS_DOMAIN_ID'])!=s['domain_id']:raise ValueError('wrong isolated domain')
    if not s.get('record_response'):raise ValueError('this experiment requires --record-response at startup')
    if not math.isfinite(args.distance) or args.distance<=0:raise ValueError('positive finite passage distance required')
    if not math.isfinite(args.arm_speed) or not 0<args.arm_speed<=2.:raise ValueError('arm speed must be in (0,2] rad/s')
    if not math.isfinite(args.base_disturbance_m) or abs(args.base_disturbance_m)>.01 or not math.isfinite(args.base_disturbance_yaw) or abs(args.base_disturbance_yaw)>.01:
        raise ValueError('validation pose jumps must be finite and within .01m/.01rad')
    if args.stop_during_retract and (args.base_disturbance_m or args.base_disturbance_yaw):
        raise ValueError('STOP and pose-jump tests must be separate tasks')
    if not math.isfinite(args.hold_torque_nm) or abs(args.hold_torque_nm)>2.:
        raise ValueError('hold torque must be finite and within 2Nm')
    if args.hold_torque_nm and (not s.get('disturbance_plugin') or args.stop_during_retract or args.base_disturbance_m or args.base_disturbance_yaw):
        raise ValueError('hold torque requires explicit disturbance services and a separate trial')
    number=1
    while (folder/f'arm_first_validation_{number}.json').exists():number+=1
    report={'status':'failed','scope':__doc__,'execution_started':False,'execution_completed':False,
            'negative_checks':[],'transitions':[],'requested_distance_m':args.distance,'requested_arm_speed_rad_s':args.arm_speed,'continuous_safety_claim':False}
    trace_path=folder/f'arm_first_trace_{number}.jsonl';trace=trace_path.open('x')
    joint_trace=None
    if args.hold_torque_nm:
        joint_path=folder/f'hold_joint_trace_{number}.jsonl'
        joint_trace=joint_path.open('x');report['hold_joint_trace']=str(joint_path)
    report['trace_file']=str(trace_path);data={};started=time.monotonic()
    rclpy.init();node=rclpy.create_node('arm_first_acceptance',parameter_overrides=[Parameter('use_sim_time',value=True)]);clients=[]
    pulse_link=None
    velocity_audit=SampledArmVelocity(folder);watch_motion=False
    report['sampled_arm_velocity']=velocity_audit.report
    def status(msg):
        data['status']=msg
        if data.get('plan_id')!=msg.plan_id:return
        if not report['transitions'] or report['transitions'][-1]['phase']!=msg.phase:
            report['transitions'].append({'phase':msg.phase,'ros_s':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,'wall_s':time.monotonic()-started})
        if msg.execution_started:report['execution_started']=True
        trace.write(json.dumps({'ros_s':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,'phase':msg.phase,
            'state':list(msg.state),'mode':msg.actual_mode,'execution_started':msg.execution_started,'reason':msg.reason})+'\n')
    def joints(msg):
        data['joints']=msg;indices={n:i for i,n in enumerate(msg.name)}
        if watch_motion:velocity_audit.observe(msg)
        stopped=all('xarm6_joint'+str(i) in indices and abs(msg.velocity[indices['xarm6_joint'+str(i)]])<.02 for i in range(1,7))
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if not stopped:data.pop('stopped_since',None)
        elif 'stopped_since' not in data:data['stopped_since']=stamp
        data['joint_stamp']=stamp
        if joint_trace and data.get('plan_id') and data.get('status') and data['status'].execution_started:
            joint_trace.write(json.dumps({'stamp_ros_s':stamp,'names':list(msg.name),
                'position':list(msg.position),'velocity':list(msg.velocity),'effort':list(msg.effort)})+'\n')
    subs=[node.create_subscription(CoupledStatus,'/coupled/status',status,10),
          node.create_subscription(JointState,'/joint_states',joints,10),
          node.create_subscription(Odometry,'/ground_truth/odom',lambda m:data.update(odom=m),qos_profile_sensor_data)]
    if args.hold_torque_nm:
        def arm_input(message):
            now=node.get_clock().now().nanoseconds*1e-9
            reference=data.get('stow_reference')
            if reference and len(message.data)==6 and all(math.isfinite(v) and abs(v-r)<1e-9 for v,r in zip(message.data,reference)):
                if 'input_stow_since' not in data or now-data.get('input_stamp',now)>.01:
                    data['input_stow_since']=now
            else:data.pop('input_stow_since',None)
            data['input_stamp']=now
        subs.append(node.create_subscription(Float64MultiArray,'/arm_position_controller/commands',arm_input,10))
    def wait(condition,timeout=args.timeout_s):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.01)
            if watch_motion:velocity_audit.check()
            if condition():return
        raise TimeoutError('ARM_FIRST wait: '+str(report['transitions'][-3:]))
    def call(kind,topic,request,timeout_s=15.):
        deadline=time.monotonic()+timeout_s
        c=node.create_client(kind,topic);clients.append(c)
        if not c.wait_for_service(timeout_sec=min(8.,timeout_s)):raise RuntimeError('service missing '+topic)
        f=c.call_async(request);wait(f.done,max(0.,deadline-time.monotonic()));return f.result()
    def wait_stopped(timeout=15.):
        start=node.get_clock().now().nanoseconds*1e-9
        def condition():
            if not all(k in data for k in ('stopped_since','joint_stamp','odom')):
                return False
            now=node.get_clock().now().nanoseconds*1e-9
            odom=data['odom'];stamp=odom.header.stamp.sec+odom.header.stamp.nanosec*1e-9
            if not 0<=now-data['joint_stamp']<=.04 or not 0<=now-stamp<=.04:
                return False
            twist=odom.twist.twist
            return (data['joint_stamp']-max(start,data['stopped_since'])>=.2
                and math.hypot(twist.linear.x,twist.linear.y)<.005 and abs(twist.angular.z)<.01)
        wait(condition,timeout)
    try:
        wait(lambda:'status' in data and data['status'].map_ready and data['status'].feedback_ready,150.)
        assert call(Trigger,'/simulation/stop',Trigger.Request()).success
        wait(lambda:'stopped_since' in data and data['joint_stamp']-data['stopped_since']>=.2)
        status0=data['status'];initial=list(status0.state);report['initial_state']=initial
        robot=yaml.safe_load((folder/'inputs/mm_bringup/config/robot.yaml').read_text());stow=list(robot['stow'])
        data['stow_reference']=stow
        offset=yaml.safe_load((folder/'inputs/mm_bringup/config/manual_control.yaml').read_text())['control_frame_yaw_in_base_rad']
        goal=initial[:3]+stow;goal[0]+=args.distance*math.cos(initial[2]+offset);goal[1]+=args.distance*math.sin(initial[2]+offset)
        request=PlanCoupled.Request(task_id='fixed_arm_first_passage',model_signature=status0.model_signature,map_revision=status0.map_revision,goal=goal,speed_limits=[1.,1.8,args.arm_speed])
        bad=PlanCoupled.Request(task_id='unsupported_arm_terminal',model_signature=status0.model_signature,map_revision=status0.map_revision,goal=list(goal),speed_limits=[1.,1.8,args.arm_speed]);bad.goal[3]+=.1
        rejected=call(PlanCoupled,'/arm_first/plan',bad);assert not rejected.accepted
        report['negative_checks'].append({'case':'non_stow_terminal','rejected':True,'reason':rejected.reason})
        accepted=await_stopped_admission(call,wait_stopped,report,PlanCoupled,'/arm_first/plan',request)
        data['plan_id']=accepted.plan_id;report['plan_id']=accepted.plan_id;report['model_signature']=status0.model_signature;report['goal']=goal
        wait(lambda:data['status'].plan_id==accepted.plan_id and data['status'].phase in ('READY','REJECTED','HOLD'))
        assert data['status'].ready_to_execute,data['status'].reason
        execute=ExecutePlan.Request(plan_id=accepted.plan_id,model_signature=status0.model_signature,map_revision=status0.map_revision)
        wrong=call(ExecutePlan,'/coupled/execute',execute);assert not wrong.accepted
        report['negative_checks'].append({'case':'wrong_mode_execute','rejected':True,'reason':wrong.reason})
        wait_stopped()
        watch_motion=True
        executing=call(ExecutePlan,'/arm_first/execute',execute);assert executing.accepted,executing.reason
        wait(lambda:data['status'].execution_started or data['status'].phase=='HOLD')
        assert data['status'].execution_started,data['status'].reason
        if args.hold_torque_nm:
            wait(lambda:data['status'].phase in ('STOW_HOLD','HOLD'))
            assert data['status'].phase=='STOW_HOLD',data['status'].reason
            wait(lambda:data['status'].phase!='STOW_HOLD' or ('input_stow_since' in data and
                node.get_clock().now().nanoseconds*1e-9-data['input_stow_since']>=.008 and
                node.get_clock().now().nanoseconds*1e-9-data['input_stamp']<=.01),1.)
            assert data['status'].phase=='STOW_HOLD','hold ended before input history settled'
            link=f'rangermini::xarm6_link{args.hold_torque_joint}'
            entity=call(GetEntityState,'/gazebo/get_entity_state',GetEntityState.Request(name=link,reference_frame='world'))
            assert entity.success,'cannot read disturbance link orientation'
            q=entity.state.pose.orientation
            assert abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)<1e-6
            axis=[2*(q.x*q.z+q.w*q.y),2*(q.y*q.z-q.w*q.x),1-2*(q.x*q.x+q.y*q.y)]
            assert data['status'].phase=='STOW_HOLD','hold ended before torque request'
            request_pulse=ApplyLinkWrench.Request(link_name=link,reference_frame='world')
            request_pulse.wrench.torque.x,request_pulse.wrench.torque.y,request_pulse.wrench.torque.z=[args.hold_torque_nm*v for v in axis]
            start_ns=node.get_clock().now().nanoseconds+20000000
            request_pulse.start_time.sec=start_ns//1000000000
            request_pulse.start_time.nanosec=start_ns%1000000000
            request_pulse.duration.nanosec=80000000
            report['hold_torque']={'scope':'simulation external link torque, independent of joint PID command',
                'link':link,'local_joint_axis_torque_nm':args.hold_torque_nm,'world_axis':axis,
                'start_ros_s':start_ns*1e-9,'duration_ros_s':.08,
                'scheduled_end_ros_s':start_ns*1e-9+.08,'include_final_physics_step_s':.001,
                'unforced_recovery_after_ros_s':start_ns*1e-9+.081}
            pulse_link=link
            changed=call(ApplyLinkWrench,'/apply_link_wrench',request_pulse)
            report['hold_torque']['service_success']=changed.success
            assert changed.success,changed.status_message
            assert node.get_clock().now().nanoseconds*1e-9<report['hold_torque']['scheduled_end_ros_s'],'torque service arrived after its scheduled window'
        if args.base_disturbance_m or args.base_disturbance_yaw:
            assert data['status'].phase=='RETRACTING', 'disturbance must occur during actual retract'
            # gazebo.launch.py spawns the model as "rangermini"; model_id is
            # a different identity and is not the Gazebo entity name.
            entity=call(GetEntityState,'/gazebo/get_entity_state',GetEntityState.Request(name='rangermini',reference_frame='world'))
            assert entity.success,'cannot read simulation entity'
            state=entity.state;state.name='rangermini';state.reference_frame='world';pose=state.pose
            report['base_pose_jump']={'scope':'simulation pose-step disturbance, not a physical force experiment',
                'requested_longitudinal_m':args.base_disturbance_m,'requested_yaw_rad':args.base_disturbance_yaw,
                'before_position':[pose.position.x,pose.position.y,pose.position.z],
                'before_quaternion':[pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w],
                'status_ros_s_before':data['status'].header.stamp.sec+data['status'].header.stamp.nanosec*1e-9}
            heading=data['status'].state[2]
            pose.position.x+=args.base_disturbance_m*math.cos(heading)
            pose.position.y+=args.base_disturbance_m*math.sin(heading)
            q=pose.orientation;z=math.sin(args.base_disturbance_yaw/2);w=math.cos(args.base_disturbance_yaw/2)
            q.x,q.y,q.z,q.w=w*q.x-z*q.y,w*q.y+z*q.x,w*q.z+z*q.w,w*q.w-z*q.z
            assert data['status'].phase=='RETRACTING','retract ended before disturbance command'
            changed=call(SetEntityState,'/gazebo/set_entity_state',SetEntityState.Request(state=state))
            assert changed.success,'simulation pose-step command rejected'
            report['base_pose_jump']['service_success']=True
            report['base_pose_jump']['status_ros_s_after']=data['status'].header.stamp.sec+data['status'].header.stamp.nanosec*1e-9
        if args.stop_during_retract:
            assert data['status'].phase=='RETRACTING'
            assert call(Trigger,'/simulation/stop',Trigger.Request()).success
            wait(lambda:data['status'].phase=='HOLD')
            retry=call(ExecutePlan,'/arm_first/execute',execute);assert not retry.accepted
            report['negative_checks'].append({'case':'stopped_token_reuse','rejected':True,'reason':retry.reason})
            report['expected_cancellation']=True;report['status']='passed'
        else:
            busy=call(PlanCoupled,'/coupled/plan',request);assert not busy.accepted
            report['negative_checks'].append({'case':'mode_ownership_while_active','rejected':True,'reason':busy.reason})
            wait(lambda:data['status'].phase in ('COMPLETED','HOLD'))
            state=data['status'];report['execution_completed']=state.execution_completed
            assert state.execution_completed and state.execution_success,state.reason
            assert state.actual_mode=='arm_first'
            error=math.hypot(state.state[0]-goal[0],state.state[1]-goal[1]);arm_error=max(abs(state.state[i+3]-stow[i]) for i in range(6))
            assert error<.04 and arm_error<=robot['stow_tolerance_rad']
            report.update(returned_goal_error_m=error,stow_error_rad=arm_error)
            execution=yaml.safe_load((folder/'arm_first'/accepted.plan_id/'execution.yaml').read_text())
            events=execution['phase_events'];report['execution_report']=execution
            names=[e['phase'] for e in events];assert all(n in names for n in ['RETRACTING','STOW_HOLD','TRANSIT_ALIGNING','COMPLETED'])
            h=next(e['ros_s'] for e in events if e['phase']=='STOW_HOLD');t=next(e['ros_s'] for e in events if e['phase']=='TRANSIT_ALIGNING');assert t-h>=.2-1e-8
            if args.hold_torque_nm:
                assert h<=report['hold_torque']['start_ros_s'] and report['hold_torque']['unforced_recovery_after_ros_s']<=t,'external torque window left STOW_HOLD'
            planning=yaml.safe_load((folder/'arm_first'/accepted.plan_id/'planning.yaml').read_text());report['planning_report']=str(folder/'arm_first'/accepted.plan_id/'planning.yaml')
            for point in planning['retract']['candidate']:assert math.hypot(point['position'][0]-planning['retract']['start'][0],point['position'][1]-planning['retract']['start'][1])<1e-9
            for point in planning['transit']['candidate']:assert max(abs(point['position'][i+3]-stow[i]) for i in range(6))<1e-12
            report['nominal_retract_base_fixed']=True;report['nominal_transit_arm_fixed']=True;report['hold_confirmation_ros_s']=t-h
            assert velocity_audit.report['observed_samples']>0,'no measured velocity during execution'
            report['status']='passed'
    except Exception as error:report['reason']=str(error)
    finally:
        watch_motion=False
        if report['status']!='passed':
            try:call(Trigger,'/simulation/stop',Trigger.Request())
            except Exception as error:report['stop_reason']=str(error)
        if pulse_link:
            try:
                call(LinkRequest,'/clear_link_wrenches',LinkRequest.Request(link_name=pulse_link))
                report['hold_torque']['clear_requested']=True
                if report['status']!='passed':
                    call(Trigger,'/simulation/stop',Trigger.Request())
            except Exception as error:
                report['hold_torque']['cleanup_reason']=str(error)
        if joint_trace:joint_trace.close()
        trace.close();report['wall_s']=time.monotonic()-started
        (folder/f'arm_first_validation_{number}.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k not in ('execution_report','transitions')},ensure_ascii=False))
        node.destroy_node();rclpy.shutdown()
    return 0 if report['status']=='passed' else 1

if __name__=='__main__':raise SystemExit(main())
