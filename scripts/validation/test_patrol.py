#!/usr/bin/env python3
"""Exercise the real autonomous coupled patrol; preserve every attempt."""
import argparse
import json
import math
import os
import statistics
from pathlib import Path
import time

import rclpy
from risk_mm_interfaces.msg import CoupledStatus
from risk_mm_interfaces.srv import StartPatrol
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--session',type=Path)
    parser.add_argument('--timeout-s',type=float,default=120.)
    parser.add_argument('--ready-timeout-s',type=float,default=120.)
    parser.add_argument('--initial-plan-timeout-s',type=float,default=45.)
    parser.add_argument('--speeds',type=float,nargs=3,metavar=('BASE','YAW','ARM'))
    parser.add_argument('--max-planning-ms',type=float,default=1000.,
        help='maximum complete planning and validation response per segment in milliseconds')
    args=parser.parse_args()
    ws=Path(__file__).resolve().parents[2]
    session=json.loads((args.session or ws/'reports/gazebo_headless_latest.json').read_text())
    assert int(os.environ['ROS_DOMAIN_ID'])==session['domain_id']
    folder=Path(session['report_dir']);number=1
    if args.speeds is None:
        defaults=yaml.safe_load((folder/'inputs/mm_bringup/config/manual_control.yaml').read_text())
        args.speeds=[float(defaults[key]) for key in
                     ('default_base_speed_m_s','default_base_yaw_rad_s','default_arm_speed_rad_s')]
    if not all(math.isfinite(v) and v>0. for v in args.speeds):
        raise ValueError('three finite positive speed limits required')
    while (folder/f'patrol_validation_{number}.json').exists() or (folder/f'patrol_trace_{number}.jsonl').exists():number+=1
    report={'status':'failed','scope':'actual autonomous Gazebo patrol via typed services; no GUI click',
            'execution_started':False,'execution_completed':False,'transitions':[],
            'maximum_accepted_planning_validation_ms':args.max_planning_ms}
    trace_path=folder/f'patrol_trace_{number}.jsonl';trace=trace_path.open('x')
    report['trace_file']=str(trace_path)
    rclpy.init();node=rclpy.create_node('autonomous_patrol_acceptance');data={};clients=[]
    def state(message):
        data['robot']=message
        stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        if not message.execution_started or stamp-data.get('last_trace_s',-1.)<.08:return
        data['last_trace_s']=stamp
        row={'ros_s':stamp,'mission_id':message.plan_id,'phase':message.phase,'elapsed_ros_s':message.elapsed_ros_s,
             'state':list(message.state),'goal':list(message.goal)}
        joint=data.get('joint_message')
        if joint is not None:row.update(joint_stamp_s=joint.header.stamp.sec+joint.header.stamp.nanosec*1e-9,
            joint_names=list(joint.name),joint_position=list(joint.position),joint_velocity=list(joint.velocity))
        odom=data.get('odom')
        if odom is not None:
            p=odom.pose.pose.position;q=odom.pose.pose.orientation
            row.update(odom_stamp_s=odom.header.stamp.sec+odom.header.stamp.nanosec*1e-9,
                base_xyz=[p.x,p.y,p.z],base_quaternion_xyzw=[q.x,q.y,q.z,q.w])
        trace.write(json.dumps(row)+'\n')
    def joints(message):
        data['joint_message']=message
        index={name:i for i,name in enumerate(message.name)}
        names=['xarm6_joint'+str(i) for i in range(1,7)]
        stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        stopped=all(name in index and index[name]<len(message.velocity) and
                    math.isfinite(message.velocity[index[name]]) and
                    abs(message.velocity[index[name]])<.02 for name in names)
        if not stopped or stamp<data.get('joint_stamp',stamp):data.pop('stopped_since',None)
        elif 'stopped_since' not in data:data['stopped_since']=stamp
        data['joint_stamp']=stamp
    def initial_stopped():
        robot=data['robot'];stamp=robot.header.stamp.sec+robot.header.stamp.nanosec*1e-9
        return ('stopped_since' in data and data['joint_stamp']-data['stopped_since']>=.2 and
                abs(stamp-data['joint_stamp'])<.1 and robot.feedback_ready and robot.map_ready)
    def patrol(message):
        value=json.loads(message.data);data['patrol']=value
        key={k:value[k] for k in ('mission_id','phase','visited','planned')}
        if not report['transitions'] or any(report['transitions'][-1][k]!=v for k,v in key.items()):
            report['transitions'].append(dict(key,wall_s=time.monotonic()-started))
            (folder/f'patrol_progress_{number}.json').write_text(json.dumps(dict(value,wall_s=time.monotonic()-started),indent=2)+'\n')
    subscriptions=[node.create_subscription(CoupledStatus,'/coupled/status',state,10),
                   node.create_subscription(String,'/coupled/patrol_status',patrol,10),
                   node.create_subscription(JointState,'/joint_states',joints,10),
                   node.create_subscription(Odometry,'/ground_truth/odom',lambda m:data.update(odom=m),qos_profile_sensor_data)]
    started=time.monotonic()
    def wait(condition,timeout=15.):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.01)
            if condition():return
        raise TimeoutError('patrol timeout: '+str(data.get('patrol')))
    def call(kind,topic,request):
        client=node.create_client(kind,topic);clients.append(client)
        assert client.wait_for_service(timeout_sec=5.),topic
        future=client.call_async(request);wait(future.done);return future.result()
    try:
        wait(lambda:'robot' in data and data['robot'].map_ready and data['robot'].feedback_ready,args.ready_timeout_s)
        assert data['robot'].phase not in ('PLANNING','ALIGNING','EXECUTING','SETTLING'),'existing work active'
        assert call(Trigger,'/simulation/stop',Trigger.Request()).success
        end=time.monotonic()+.5
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
        wait(initial_stopped)
        report['initial_arm_stop_window_ros_s']=data['joint_stamp']-data['stopped_since']
        initial=list(data['robot'].state);report['initial_state']=initial
        request=StartPatrol.Request(task_id='autonomous_patrol_acceptance',model_signature=data['robot'].model_signature,
            map_revision=data['robot'].map_revision,speed_limits=args.speeds)
        report['requested_speed_limits']=args.speeds
        accepted=call(StartPatrol,'/coupled/start_patrol',request)
        assert accepted.accepted,accepted.reason
        mission=accepted.mission_id;report['mission_id']=mission
        wait(lambda:data['robot'].plan_id==mission and data['robot'].execution_started or
             data.get('patrol',{}).get('mission_id')==mission and data['patrol']['phase']=='HOLD',args.initial_plan_timeout_s)
        report['execution_started']=data['robot'].execution_started
        wait(lambda:data.get('patrol',{}).get('mission_id')==mission and data['patrol']['phase'] in ('COMPLETED','HOLD'),args.timeout_s)
        result_file=folder/'patrol'/mission/'mission.yaml'
        result=yaml.safe_load(result_file.read_text());report['mission']=result;report['mission_report']=str(result_file)
        report['execution_completed']=data['robot'].execution_completed
        assert result['success'] and result['visited']==result['inspection_points'],result['reason']
        assert report['execution_started'] and report['execution_completed']
        assert result['return_error_m']<.04
        assert result['planning_stops']==0
        assert all(v['measured_speed_m_s']>.02 for v in result['visits']),'stopped at an inspection point'
        assert all(v['arm_error_rad']<.04 for v in result['visits']),'arm missed inspection configuration'
        assert any(v['requested_while_moving'] for v in result['segments'][1:]),'no planning was observed in motion'
        latencies=sorted(v['planning_ms'] for v in result['segments'])
        report['planning_ms']={'min':latencies[0],'median':statistics.median(latencies),'max':latencies[-1]}
        responses=sorted(v['planning_validation_ms'] for v in result['segments'])
        report['planning_validation_ms']={'min':responses[0],'median':statistics.median(responses),'max':responses[-1]}
        q=.95*(len(responses)-1);lo=int(q);hi=min(lo+1,len(responses)-1)
        report['planning_validation_ms'].update(count=len(responses),p95=responses[lo]+(q-lo)*(responses[hi]-responses[lo]),
            percentile_method='linear interpolation on sorted samples',below_1000ms=sum(v<1000. for v in responses))
        assert responses[-1]<args.max_planning_ms,'complete planning and validation exceeds the acceptance budget'
        report['status']='passed'
    except Exception as error:
        report['reason']=str(error)
    finally:
        trace.close()
        samples=[json.loads(line) for line in trace_path.read_text().splitlines()]
        if samples:
            report['measured_summary']={'samples':len(samples),'duration_ros_s':samples[-1]['ros_s']-samples[0]['ros_s'],
                'base_path_length_m':sum(math.hypot(b['state'][0]-a['state'][0],b['state'][1]-a['state'][1]) for a,b in zip(samples,samples[1:])),
                'arm_excursions_rad':[max(s['state'][j] for s in samples)-min(s['state'][j] for s in samples) for j in range(3,9)]}
        report['wall_s']=time.monotonic()-started
        (folder/f'patrol_validation_{number}.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(report,ensure_ascii=False,indent=2))
        node.destroy_node();rclpy.shutdown()
    return 0 if report['status']=='passed' else 1


if __name__=='__main__':raise SystemExit(main())
