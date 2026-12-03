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
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data
from risk_mm_interfaces.msg import CoupledStatus
from risk_mm_interfaces.srv import PlanCoupled,ExecutePlan
from std_srvs.srv import Trigger


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--session',type=Path,required=True)
    p.add_argument('--distance',type=float,default=.8)
    p.add_argument('--arm-speed',type=float,default=2.,help='explicit per-task calibration cap; global limits remain unchanged')
    p.add_argument('--timeout-s',type=float,default=150.)
    p.add_argument('--stop-during-retract',action='store_true')
    args=p.parse_args()
    s=json.loads(args.session.read_text());folder=Path(s['report_dir'])
    if int(os.environ['ROS_DOMAIN_ID'])!=s['domain_id']:raise ValueError('wrong isolated domain')
    if not s.get('record_response'):raise ValueError('this experiment requires --record-response at startup')
    if not math.isfinite(args.distance) or args.distance<=0:raise ValueError('positive finite passage distance required')
    if not math.isfinite(args.arm_speed) or not 0<args.arm_speed<=2.:raise ValueError('arm speed must be in (0,2] rad/s')
    number=1
    while (folder/f'arm_first_validation_{number}.json').exists():number+=1
    report={'status':'failed','scope':__doc__,'execution_started':False,'execution_completed':False,
            'negative_checks':[],'transitions':[],'requested_distance_m':args.distance,'requested_arm_speed_rad_s':args.arm_speed,'continuous_safety_claim':False}
    trace_path=folder/f'arm_first_trace_{number}.jsonl';trace=trace_path.open('x')
    report['trace_file']=str(trace_path);data={};started=time.monotonic()
    rclpy.init();node=rclpy.create_node('arm_first_acceptance');clients=[]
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
        stopped=all('xarm6_joint'+str(i) in indices and abs(msg.velocity[indices['xarm6_joint'+str(i)]])<.02 for i in range(1,7))
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if not stopped:data.pop('stopped_since',None)
        elif 'stopped_since' not in data:data['stopped_since']=stamp
        data['joint_stamp']=stamp
    subs=[node.create_subscription(CoupledStatus,'/coupled/status',status,10),
          node.create_subscription(JointState,'/joint_states',joints,10),
          node.create_subscription(Odometry,'/ground_truth/odom',lambda m:data.update(odom=m),qos_profile_sensor_data)]
    def wait(condition,timeout=args.timeout_s):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.01)
            if condition():return
        raise TimeoutError('ARM_FIRST wait: '+str(report['transitions'][-3:]))
    def call(kind,topic,request):
        c=node.create_client(kind,topic);clients.append(c)
        if not c.wait_for_service(timeout_sec=8.):raise RuntimeError('service missing '+topic)
        f=c.call_async(request);wait(f.done,15.);return f.result()
    try:
        wait(lambda:'status' in data and data['status'].map_ready and data['status'].feedback_ready,150.)
        assert call(Trigger,'/simulation/stop',Trigger.Request()).success
        wait(lambda:'stopped_since' in data and data['joint_stamp']-data['stopped_since']>=.2)
        status0=data['status'];initial=list(status0.state);report['initial_state']=initial
        robot=yaml.safe_load((folder/'inputs/mm_bringup/config/robot.yaml').read_text());stow=list(robot['stow'])
        offset=yaml.safe_load((folder/'inputs/mm_bringup/config/manual_control.yaml').read_text())['control_frame_yaw_in_base_rad']
        goal=initial[:3]+stow;goal[0]+=args.distance*math.cos(initial[2]+offset);goal[1]+=args.distance*math.sin(initial[2]+offset)
        request=PlanCoupled.Request(task_id='fixed_arm_first_passage',model_signature=status0.model_signature,map_revision=status0.map_revision,goal=goal,speed_limits=[1.,1.8,args.arm_speed])
        bad=PlanCoupled.Request(task_id='unsupported_arm_terminal',model_signature=status0.model_signature,map_revision=status0.map_revision,goal=list(goal),speed_limits=[1.,1.8,args.arm_speed]);bad.goal[3]+=.1
        rejected=call(PlanCoupled,'/arm_first/plan',bad);assert not rejected.accepted
        report['negative_checks'].append({'case':'non_stow_terminal','rejected':True,'reason':rejected.reason})
        accepted=call(PlanCoupled,'/arm_first/plan',request);assert accepted.accepted,accepted.reason
        data['plan_id']=accepted.plan_id;report['plan_id']=accepted.plan_id;report['model_signature']=status0.model_signature;report['goal']=goal
        wait(lambda:data['status'].plan_id==accepted.plan_id and data['status'].phase in ('READY','REJECTED','HOLD'))
        assert data['status'].ready_to_execute,data['status'].reason
        execute=ExecutePlan.Request(plan_id=accepted.plan_id,model_signature=status0.model_signature,map_revision=status0.map_revision)
        wrong=call(ExecutePlan,'/coupled/execute',execute);assert not wrong.accepted
        report['negative_checks'].append({'case':'wrong_mode_execute','rejected':True,'reason':wrong.reason})
        executing=call(ExecutePlan,'/arm_first/execute',execute);assert executing.accepted,executing.reason
        wait(lambda:data['status'].execution_started or data['status'].phase=='HOLD')
        assert data['status'].execution_started,data['status'].reason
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
            planning=yaml.safe_load((folder/'arm_first'/accepted.plan_id/'planning.yaml').read_text());report['planning_report']=str(folder/'arm_first'/accepted.plan_id/'planning.yaml')
            for point in planning['retract']['candidate']:assert math.hypot(point['position'][0]-planning['retract']['start'][0],point['position'][1]-planning['retract']['start'][1])<1e-9
            for point in planning['transit']['candidate']:assert max(abs(point['position'][i+3]-stow[i]) for i in range(6))<1e-12
            report['nominal_retract_base_fixed']=True;report['nominal_transit_arm_fixed']=True;report['hold_confirmation_ros_s']=t-h
            report['status']='passed'
    except Exception as error:report['reason']=str(error)
    finally:
        trace.close();report['wall_s']=time.monotonic()-started
        (folder/f'arm_first_validation_{number}.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k not in ('execution_report','transitions')},ensure_ascii=False))
        node.destroy_node();rclpy.shutdown()
    return 0 if report['status']=='passed' else 1

if __name__=='__main__':raise SystemExit(main())
