#!/usr/bin/env python3
"""Check retained large-message delivery and domain isolation without robot commands."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Pose, Twist
from rclpy.serialization import serialize_message


def qos():
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def reader(args):
    rclpy.init()
    node = rclpy.create_node('transport_reader_' + uuid.uuid4().hex[:8])
    received = []
    scene = args.kind == 'scene'
    subscription = node.create_subscription(
        ModelStates if scene else String, args.topic,
        lambda m: received.append(serialize_message(m) if scene else m.data.encode()),
        QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT) if scene else qos())
    try:
        deadline = time.monotonic() + args.timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if len(received) >= (20 if scene else 1):
                break
        result = {'domain': node.context.get_domain_id(), 'messages': len(received),
                  'payload_sha256': hashlib.sha256(received[0]).hexdigest() if received else None}
        Path(args.reader_report).write_text(json.dumps(result, indent=2) + '\n')
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain', type=int, default=85)
    parser.add_argument('--timeout-s', type=float, default=10.)
    parser.add_argument('--report-dir', type=Path)
    parser.add_argument('--topic')
    parser.add_argument('--reader-report')
    parser.add_argument('--kind', choices=('string', 'scene'), default='string')
    args = parser.parse_args()
    if not 0 <= args.domain < 232 or not 1 <= args.timeout_s <= 30:
        parser.error('domain must allow an adjacent test domain; timeout must be in [1,30] seconds')
    if args.reader_report:
        reader(args)
        return 0
    if args.report_dir is None:
        parser.error('--report-dir is required')
    args.report_dir.mkdir(parents=True, exist_ok=False)
    report = {'status': 'failed', 'rmw_implementation': os.environ.get('RMW_IMPLEMENTATION'),
              'localhost_only': os.environ.get('ROS_LOCALHOST_ONLY'), 'domain': args.domain,
              'scope': 'independent processes; retained large string and adjacent domain isolation'}
    started = time.monotonic()
    children = []
    node = None
    try:
        os.environ['ROS_DOMAIN_ID'] = str(args.domain)
        rclpy.init()
        node = rclpy.create_node('transport_publisher_' + uuid.uuid4().hex[:8])
        topic = '/risk_mm_transport_probe_' + uuid.uuid4().hex
        payload = 'risk_mm_transport:' + '0123456789abcdef' * 32768
        report['payload_bytes'] = len(payload.encode())
        report['payload_sha256'] = hashlib.sha256(payload.encode()).hexdigest()
        publisher = node.create_publisher(String, topic, qos())
        scene_publisher = node.create_publisher(ModelStates, topic + '_scene', QoSProfile(depth=1))
        scene = ModelStates(name=['model_' + str(i) for i in range(51)],
                            pose=[Pose() for _ in range(51)], twist=[Twist() for _ in range(51)])
        for pose in scene.pose:
            pose.orientation.w = 1.
        report['scene_payload_sha256'] = hashlib.sha256(serialize_message(scene)).hexdigest()
        # Publish once before either subscriber exists: delivery requires the
        # same retained-data semantics used by robot_description at startup.
        publisher.publish(String(data=payload))
        for label, domain, kind in [('same_domain', args.domain, 'string'),
                                    ('isolated_domain', args.domain + 1, 'string'),
                                    ('scene_state', args.domain, 'scene')]:
            output = args.report_dir / (label + '.json')
            log = (args.report_dir / (label + '.log')).open('x')
            command = [sys.executable, str(Path(__file__).resolve()), '--domain', str(domain),
                       '--topic', topic + ('_scene' if kind == 'scene' else ''), '--kind', kind,
                       '--reader-report', str(output), '--timeout-s', str(args.timeout_s)]
            child = subprocess.Popen(command, env=dict(os.environ, ROS_DOMAIN_ID=str(domain)),
                                     stdout=log, stderr=subprocess.STDOUT)
            children.append((label, child, log))
        deadline = time.monotonic() + args.timeout_s + 8.
        while any(child.poll() is None for _, child, _ in children) and time.monotonic() < deadline:
            scene_publisher.publish(scene)
            rclpy.spin_once(node, timeout_sec=.05)
        for label, child, _ in children:
            assert child.poll() == 0, label + ' reader did not finish cleanly'
            report[label] = json.loads((args.report_dir / (label + '.json')).read_text())
        assert report['same_domain']['payload_sha256'] == report['payload_sha256'], 'retained payload was not delivered intact'
        assert report['isolated_domain']['messages'] == 0, 'message leaked into another domain'
        assert report['scene_state']['messages'] >= 20, 'continuous ModelStates delivery missing'
        assert report['scene_state']['payload_sha256'] == report['scene_payload_sha256'], 'scene payload changed'
        report['status'] = 'passed'
    except Exception as error:
        report['reason'] = str(error)
    finally:
        for _, child, log in children:
            if child.poll() is None:
                child.terminate()
                child.wait(timeout=3)
            log.close()
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        report['wall_s'] = time.monotonic() - started
        (args.report_dir / 'validation.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    return 0 if report['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
