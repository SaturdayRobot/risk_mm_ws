#!/usr/bin/env python3
"""Restore the recorded Qt panel; preserve the simulator and any staged input."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from zoneinfo import ZoneInfo

import rclpy
from std_msgs.msg import String
from risk_mm_interfaces.msg import CoupledStatus
import yaml


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--session', type=Path)
    args = parser.parse_args()
    ws = Path(__file__).resolve().parents[2]
    record = args.session or ws/'reports/gazebo_latest.json'
    session = json.loads(record.read_text())
    if int(os.environ['ROS_DOMAIN_ID']) != session['domain_id']:
        raise RuntimeError('domain differs from the recorded simulation')
    rclpy.init()
    node = rclpy.create_node('operator_panel_reload')
    data = {}
    subscriptions = [node.create_subscription(kind, topic, lambda m, key=key: data.update({key: m}), 10)
        for kind, topic, key in [(String, '/simulation/gui_status', 'gui'), (CoupledStatus, '/coupled/status', 'state')]]
    try:
        deadline = time.monotonic()+10.
        while len(data) < 2 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
        if 'state' not in data:
            raise RuntimeError('current backend state required; simulator unchanged')
        if 'gui' in data and data['state'].phase in ('PLANNING', 'ALIGNING', 'EXECUTING', 'SETTLING'):
            raise RuntimeError('planning/execution is active; leave the current panel running')
        gui = json.loads(data['gui'].data) if 'gui' in data else {}
        target = gui.get('backend_goal')
        executable = str(ws/'install/mm_bringup/lib/mm_bringup/sim_control_gui')
        groups = {session['pgid']} | {p['pgid'] for p in session.get('additional_processes', []) if p['executable'] == executable}
        candidates = []
        for path in Path('/proc').glob('[0-9]*/cmdline'):
            try:
                if path.read_bytes().split(b'\0')[0].decode() == executable and os.getpgid(int(path.parent.name)) in groups:
                    candidates.append(int(path.parent.name))
            except (ProcessLookupError, FileNotFoundError, PermissionError):
                continue
        if len(candidates) > 1 or bool(candidates) != bool(gui):
            raise RuntimeError('recorded panel process and fresh GUI state disagree; simulator unchanged')
        old_pid = candidates[0] if candidates else None
        folder = Path(session['report_dir'])
        stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')
        params = folder/('gui_reload_'+stamp+'.yaml')
        selected = session.get('selected_inputs', {})
        world = (Path(selected['world_file']).stem if 'world_file' in selected else
                 next((s[7:] for s in session['command'] if s.startswith('world:=')), 's6_factory_inspection_v1'))
        parameters = {'use_sim_time': True, 'world_name': world}
        if target is not None:
            parameters['initial_goal'] = target
        if 'world_metadata_file' in selected:
            parameters['world_metadata_file'] = selected['world_metadata_file']
        if 'patrol_file' in selected:
            parameters['task_goals_file'] = selected['patrol_file']
        if 'speed_limits' in gui:
            parameters['initial_speed_limits'] = gui['speed_limits']
        params.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
        if old_pid is not None:
            os.kill(old_pid, signal.SIGTERM)
            proc = Path('/proc')/str(old_pid)/'cmdline'
            deadline = time.monotonic()+8.
            while proc.exists() and proc.read_bytes() and time.monotonic() < deadline:
                time.sleep(.1)
            if proc.exists() and proc.read_bytes():
                raise RuntimeError('recorded old panel has not exited')
        command = [str(ws/'scripts/in_env'), executable, '--ros-args', '--params-file', str(params)]
        with (folder/('gui_reload_'+stamp+'.log')).open('w') as log:
            process = subprocess.Popen(command, env=dict(os.environ, ROS_DOMAIN_ID=str(session['domain_id']),
                GAZEBO_MASTER_URI=session['gazebo_master_uri']), stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        session['additional_processes'] = [p for p in session.get('additional_processes', [])
            if p['executable'] != executable] + [
            {'pid': process.pid, 'pgid': process.pid, 'executable': executable, 'command': command}]
        session.setdefault('panel_reloads', []).append({'previous_pid': old_pid, 'new_pid': process.pid, 'params': str(params)})
        if target is not None:
            session['restored_gui_goal'] = target
        record.write_text(json.dumps(session, indent=2)+'\n')
        (folder/'session.json').write_text(json.dumps(session, indent=2)+'\n')
        data.pop('gui', None)
        deadline = time.monotonic()+8.
        while process.poll() is None and 'gui' not in data and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if process.poll() is not None or 'gui' not in data:
            raise RuntimeError('restored panel did not publish state; inspect '+str(folder/('gui_reload_'+stamp+'.log')))
        print(json.dumps({'gui_pid': process.pid, 'restored_goal': target, 'backend_unchanged': True}, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
