#!/usr/bin/env python3
"""Validate asynchronous image recording, timestamp gating and absence of motion commands."""
import argparse
import json
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from ament_index_python.packages import get_package_prefix


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report-dir',type=Path,required=True)
    args=parser.parse_args()
    folder=args.report_dir.resolve();folder.mkdir(parents=True)
    command=[str(Path(get_package_prefix('mm_bringup'))/'lib/mm_bringup/moving_image_recorder'),
             '--ros-args','-p','output_directory:='+str(folder/'images'),'-p','capture_hz:=10.0']
    rclpy.init();node=rclpy.create_node('moving_capture_validation');status={}
    publishers=[node.create_publisher(kind,topic,qos_profile_sensor_data) for kind,topic in
                [(Image,'/camera/head/image_raw'),(JointState,'/joint_states'),(Odometry,'/ground_truth/odom')]]
    subscription=node.create_subscription(String,'/inspection/capture_status',lambda m:status.update(json.loads(m.data)),10)
    report={'status':'failed','scope':'synthetic ROS data, no robot or Gazebo motion', 'command':command}
    process=None
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
    def send(seconds,moving=True,state_offset=0.,valid_joints=True):
        nanoseconds=round(seconds*1e9);state_ns=round((seconds+state_offset)*1e9)
        image=Image(height=12,width=16,encoding='rgb8',step=48,data=[180,80,20]*192)
        image.header.stamp.sec=nanoseconds//10**9;image.header.stamp.nanosec=nanoseconds%10**9
        image.header.frame_id='head_camera_optical_frame'
        joints=JointState(name=['xarm6_joint'+str(i) for i in range(1,7)],position=[.1]*6 if valid_joints else [.1]*5)
        odom=Odometry();odom.pose.pose.orientation.w=1.;odom.header.frame_id='world';odom.child_frame_id='base_link'
        odom.twist.twist.linear.x=.6 if moving else 0.;odom.twist.twist.angular.z=.8 if moving else 0.
        for message in (joints,odom):
            message.header.stamp.sec=state_ns//10**9;message.header.stamp.nanosec=state_ns%10**9
        publishers[1].publish(joints);publishers[2].publish(odom);spin(.06)
        publishers[0].publish(image);spin(.16)
    try:
        with (folder/'recorder.log').open('w') as log:
            process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
        spin(1.5)
        assert process.poll() is None,'recorder failed to start'
        send(10.,False)
        for t in (10.2,10.4,10.6):send(t)
        send(12.,state_offset=-1.)
        send(14.,state_offset=.1)
        send(16.,valid_joints=False)
        spin(1.2)
        before=dict(status)
        assert before.get('written')==4,before
        assert before.get('moving_frames')==3,before
        assert before.get('stale_rejected',0)>=3,before
        send(1.)  # Backward clock: suspend recording, retain existing evidence.
        send(18.)
        spin(1.2)
        assert status.get('clock_reset') and status['written']==4,status
        names=node.get_publisher_names_and_types_by_node('moving_image_recorder','/')
        assert {name for name,_ in names}.issubset({'/rosout','/parameter_events','/inspection/capture_status'}),names
        assert not node.get_client_names_and_types_by_node('moving_image_recorder','/')
        directory=Path(status['directory']);rows=[json.loads(line) for line in (directory/'frames.jsonl').read_text().splitlines()]
        assert len(rows)==4 and sum(row['moving'] for row in rows)==3
        for row in rows:
            assert not row['capture_stop_requested']
            assert 0<=int(row['image_stamp_ns'])-int(row['odom_stamp_ns'])<=150000000
            assert 0<=int(row['image_stamp_ns'])-int(row['joint_stamp_ns'])<=150000000
            assert len(row['arm_position_rad'])==6
            binary=(directory/row['image']).read_bytes()
            assert binary[:2]==b'\xff\xd8' and binary[-2:]==b'\xff\xd9','JPEG encoding failed'
        report.update(status='passed',before_clock_reset=before,final_status=status,
                      checks=['moving and stationary frames tagged','past fresh states only','invalid joints rejected',
                              'clock reset suspends capture','JPEG and manifest written','no motion publisher or service client'])
    except Exception as error:report['reason']=str(error)
    finally:
        if process and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:process.wait(timeout=10.)
            except subprocess.TimeoutExpired:
                process.terminate();process.wait(timeout=5.)
        report['recorder_returncode']=process.returncode if process else None
        (folder/'validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(report,ensure_ascii=False,indent=2))
        node.destroy_subscription(subscription);node.destroy_node();rclpy.shutdown()
    return 0 if report['status']=='passed' else 1


if __name__=='__main__':raise SystemExit(main())
