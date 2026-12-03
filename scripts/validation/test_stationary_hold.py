#!/usr/bin/env python3
"""Read-only stationary-hold measurement in one recorded Gazebo session."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from risk_mm_interfaces.msg import CoupledStatus


def stamp(message):
    return message.header.stamp.sec+message.header.stamp.nanosec*1e-9


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, required=True)
    parser.add_argument('--report-dir', type=Path, required=True)
    parser.add_argument('--duration-ros-s', type=float, default=10.)
    parser.add_argument('--warmup-ros-s', type=float, default=2.)
    parser.add_argument('--timeout-wall-s', type=float, default=60.)
    parser.add_argument('--max-base-drift-m', type=float, default=.005)
    parser.add_argument('--max-yaw-drift-rad', type=float, default=.01)
    parser.add_argument('--max-arm-drift-rad', type=float, default=.01)
    args = parser.parse_args()
    numeric = [args.duration_ros_s, args.timeout_wall_s, args.max_base_drift_m,
               args.max_yaw_drift_rad, args.max_arm_drift_rad]
    if not all(math.isfinite(v) and v > 0 for v in numeric) or not math.isfinite(args.warmup_ros_s) or args.warmup_ros_s < 0:
        parser.error('positive finite duration/limits and nonnegative warmup required')
    folder = args.report_dir.resolve()
    folder.mkdir(parents=True)
    report = {'status': 'failed', 'scope': 'read-only steady hold in the original executor; no model identification or invariant-set proof',
              'session_file': str(args.session.resolve()), 'limits': vars(args).copy(),
              'recorder_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              'motion_commands_sent': False}
    report['limits'] = {k: str(v) if isinstance(v, Path) else v for k, v in report['limits'].items()}
    node = None
    started = time.monotonic()
    samples = []
    try:
        session = json.loads(args.session.read_text())
        if int(os.environ['ROS_DOMAIN_ID']) != session['domain_id'] or os.environ['GAZEBO_MASTER_URI'] != session['gazebo_master_uri']:
            raise ValueError('ROS domain/master differs from recorded session')
        report['session_report_dir'] = session['report_dir']
        rclpy.init()
        node = rclpy.create_node('stationary_hold_acceptance', parameter_overrides=[Parameter('use_sim_time', value=True)])
        latest = {}
        subscriptions = [
            node.create_subscription(Odometry, '/ground_truth/odom', lambda v: latest.update(odom=v), qos_profile_sensor_data),
            node.create_subscription(JointState, '/joint_states', lambda v: latest.update(joints=v), qos_profile_sensor_data),
            node.create_subscription(CoupledStatus, '/coupled/status', lambda v: latest.update(status=v), 10)]
        warmup_start = None
        previous_stamp = None
        names = [f'xarm6_joint{i}' for i in range(1, 7)]
        wheels = ['joint_steer_'+w for w in ('fl', 'fr', 'rl', 'rr')]
        drives = ['joint_wheel_'+w for w in ('fl', 'fr', 'rl', 'rr')]
        with (folder/'measured.jsonl').open('w') as raw:
            while time.monotonic()-started < args.timeout_wall_s:
                rclpy.spin_once(node, timeout_sec=.02)
                if not all(k in latest for k in ('odom', 'joints', 'status')):
                    continue
                status = latest['status']
                if status.phase in ('PLANNING', 'ALIGNING', 'EXECUTING', 'SETTLING'):
                    raise RuntimeError('active motion/planning observed; stationary test does not take control')
                if not status.feedback_ready or not status.map_ready:
                    continue
                odom, joints = latest['odom'], latest['joints']
                t = stamp(odom)
                if previous_stamp is not None and t < previous_stamp:
                    raise RuntimeError('ROS measurement time moved backwards')
                if t == previous_stamp:
                    continue
                now = node.get_clock().now().nanoseconds*1e-9
                ages = [now-t, now-stamp(joints), now-stamp(status)]
                if min(ages) < -.02 or max(ages) > .5 or abs(t-stamp(joints)) > .1:
                    raise RuntimeError('stale, future, or misaligned feedback')
                positions = dict(zip(joints.name, joints.position))
                velocities = dict(zip(joints.name, joints.velocity))
                if not all(n in positions and n in velocities for n in names+wheels+drives):
                    raise RuntimeError('incomplete joint feedback')
                p, q, v = odom.pose.pose.position, odom.pose.pose.orientation, odom.twist.twist
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                row = {'ros_s': t, 'wall_s': time.monotonic()-started, 'position_m': [p.x, p.y, p.z],
                       'joint_ros_s': stamp(joints), 'status_ros_s': stamp(status),
                       'yaw_rad': yaw, 'arm_rad': [positions[n] for n in names],
                       'arm_velocity_rad_s': [velocities[n] for n in names],
                       'steer_rad': [positions[n] for n in wheels],
                       'wheel_position_rad': [positions[n] for n in drives],
                       'wheel_velocity_rad_s': [velocities[n] for n in drives],
                       'speed_m_s': math.hypot(v.linear.x, v.linear.y), 'yaw_rate_rad_s': v.angular.z,
                       'arm_speed_rad_s': max(abs(velocities[n]) for n in names),
                       'feedback_age_ros_s': max(ages), 'phase': status.phase,
                       'model_signature': status.model_signature, 'map_revision': status.map_revision}
                values = (row['position_m']+row['arm_rad']+row['arm_velocity_rad_s']+row['steer_rad']+
                          row['wheel_position_rad']+row['wheel_velocity_rad_s']+
                          [yaw, row['speed_m_s'], row['yaw_rate_rad_s'], row['arm_speed_rad_s']])
                if not all(map(math.isfinite, values)):
                    raise RuntimeError('nonfinite measured state')
                if warmup_start is None:
                    warmup_start = t
                previous_stamp = t
                row['warmup'] = t-warmup_start < args.warmup_ros_s
                raw.write(json.dumps(row)+'\n')
                if row['warmup']:
                    continue
                if samples and (row['model_signature'] != samples[0]['model_signature'] or row['map_revision'] != samples[0]['map_revision']):
                    raise RuntimeError('model/world identity changed during hold')
                samples.append(row)
                if t-samples[0]['ros_s'] >= args.duration_ros_s:
                    break
            else:
                raise TimeoutError('hold measurement did not complete in the wall-clock budget')
        first = samples[0]
        drift = max(math.hypot(s['position_m'][0]-first['position_m'][0], s['position_m'][1]-first['position_m'][1]) for s in samples)
        yaw_drift = max(abs(math.remainder(s['yaw_rad']-first['yaw_rad'], 2*math.pi)) for s in samples)
        arm_drift = max(max(abs(a-b) for a, b in zip(s['arm_rad'], first['arm_rad'])) for s in samples)
        report.update(samples=len(samples), measured_ros_s=samples[-1]['ros_s']-first['ros_s'],
                      max_base_drift_m=drift, max_yaw_drift_rad=yaw_drift, max_arm_drift_rad=arm_drift,
                      max_speed_m_s=max(s['speed_m_s'] for s in samples),
                      max_yaw_rate_rad_s=max(abs(s['yaw_rate_rad_s']) for s in samples),
                      max_arm_speed_rad_s=max(s['arm_speed_rad_s'] for s in samples),
                      initial_state=first, final_state=samples[-1])
        report['checks'] = {'base_drift': drift <= args.max_base_drift_m,
                            'yaw_drift': yaw_drift <= args.max_yaw_drift_rad,
                            'arm_drift': arm_drift <= args.max_arm_drift_rad,
                            'base_stationary': report['max_speed_m_s'] < .005 and report['max_yaw_rate_rad_s'] < .01,
                            'arm_stationary': report['max_arm_speed_rad_s'] < .01}
        report['status'] = 'passed' if all(report['checks'].values()) else 'failed'
    except Exception as error:
        report['reason'] = str(error)
        report['samples_recorded'] = len(samples)
    finally:
        report['wall_s'] = time.monotonic()-started
        (folder/'validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
