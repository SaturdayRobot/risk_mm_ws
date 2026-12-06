"""Independent Gazebo plant, C++ coupled runtime and operator controls."""
import os
import hashlib
import json
import math
import yaml
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from mm_model.description import load_model
from mm_model.identity import robot_signature


def assemble(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    bringup = Path(share('mm_bringup'))
    world = Path(get('world_file')).resolve() if get('world_file') else bringup / 'worlds' / (get('world') + '.world')
    if not world.is_file():
        raise ValueError('Unknown local world: ' + str(world))
    metadata = Path(get('world_metadata_file')).resolve() if get('world_metadata_file') else world.with_suffix('.json')
    if bool(get('world_file')) != bool(get('world_metadata_file')):
        raise ValueError('Explicit world and metadata must be supplied together')
    world_hash = hashlib.sha256(world.read_bytes()).hexdigest()
    if json.loads(metadata.read_text())['world_sha256'] != world_hash:
        raise ValueError('World/metadata SHA256 mismatch')
    patrol = Path(get('patrol_file')).resolve() if get('patrol_file') else bringup / 'config/patrol.yaml'
    patrol_input = yaml.safe_load(patrol.read_text())
    if patrol_input['world'] != world.stem or patrol_input['world_sha256'] != world_hash:
        raise ValueError('Patrol/world identity mismatch')
    if not os.environ.get('GAZEBO_MASTER_URI', '').startswith('http://127.0.0.1:'):
        raise ValueError('Use scripts/in_env with an isolated GAZEBO_MASTER_URI')
    env = {'GAZEBO_MODEL_DATABASE_URI': '', 'GAZEBO_MODEL_PATH': '/usr/share/gazebo-11/models'}
    sim = {'use_sim_time': True}
    gui_parameters = dict(sim, world_name=world.stem,world_metadata_file=str(metadata),
                          task_goals_file=str(patrol if get('patrol_file') else bringup / 'config/goal_presets.yaml'))
    gui_goal = json.loads(get('gui_initial_goal'))
    if gui_goal:
        if len(gui_goal) != 9 or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in gui_goal):
            raise ValueError('gui_initial_goal must contain nine finite model-frame goal values')
        gui_parameters['initial_goal'] = [float(v) for v in gui_goal]
    # Keep the copied source world immutable; add only a scene-state publisher.
    tree = ET.parse(world)
    element = tree.getroot().find('world')
    plugin = ET.SubElement(element, 'plugin', name='risk_mm_scene_state', filename='libgazebo_ros_state.so')
    ET.SubElement(ET.SubElement(plugin, 'ros'), 'namespace').text = '/gazebo'
    ET.SubElement(plugin, 'update_rate').text = '30.0'
    # Retain the actual Gazebo input with this run's evidence.
    scene_inputs = Path(get('report_directory')).resolve() / 'inputs'
    scene_inputs.mkdir(parents=True, exist_ok=True)
    descriptor, temporary_world = tempfile.mkstemp(prefix='gazebo_scene_', suffix='.world', dir=scene_inputs)
    os.close(descriptor)
    tree.write(temporary_world)
    # Freeze a view sized to the selected world; retain the robot-follow view.
    rviz_config = yaml.safe_load((bringup / 'rviz/inspection.rviz').read_text())
    bounds = json.loads(metadata.read_text())['map_bounds']
    overview = dict(rviz_config['Visualization Manager']['Views']['Current'])
    overview['Distance'] = max(12., 1.15 * math.hypot(bounds[1]-bounds[0], bounds[3]-bounds[2]))
    overview['Focal Point'] = {'X': (bounds[0]+bounds[1])/2., 'Y': (bounds[2]+bounds[3])/2., 'Z': .3}
    rviz_config['Visualization Manager']['Views']['Current'] = overview
    for view in rviz_config['Visualization Manager']['Views'].get('Saved', []):
        if view.get('Name') == 'Whole factory':
            view.update(Distance=overview['Distance'], **{'Focal Point': overview['Focal Point']})
    rviz_file = scene_inputs / 'inspection.rviz'
    rviz_file.write_text(yaml.safe_dump(rviz_config, sort_keys=False))
    urdf = Path(share('rangermini_description')) / 'urdf/rangermini_xarm6.urdf'
    derived = load_model(urdf)
    derived['mm.planning_frame_yaw_in_base_rad'] = yaml.safe_load(
        (bringup / 'config/manual_control.yaml').read_text())['control_frame_yaw_in_base_rad']
    coupled = dict(derived, **sim)
    planning_overrides = {}
    if get('arm_sampling') != 'configured':
        if get('arm_sampling') not in ('global','reachable'):
            raise ValueError('Invalid arm sampling policy')
        planning_overrides['search.manipulator_reachable_sampling'] = get('arm_sampling') == 'reachable'
    if get('arm_extension_fraction'):
        fraction = float(get('arm_extension_fraction'))
        if not math.isfinite(fraction) or not 0. < fraction <= 1.:
            raise ValueError('Arm extension fraction must be in (0,1]')
        planning_overrides['search.manipulator_extension_fraction'] = fraction
    if get('arm_soft_margin_m'):
        margin=float(get('arm_soft_margin_m'))
        if not math.isfinite(margin) or margin<0.:
            raise ValueError('Arm soft cost margin must be finite and nonnegative')
        planning_overrides['optimization.safe_margin_mani']=margin
    if get('arm_search_budget_ms'):
        budget=float(get('arm_search_budget_ms'))
        if not math.isfinite(budget) or budget<=0.:
            raise ValueError('Arm search budget must be finite positive milliseconds')
        planning_overrides['search.max_mani_search_time']=budget/1000.
    coupled.update(planning_overrides)
    robot_config=yaml.safe_load((bringup/'config/robot.yaml').read_text())
    coupled.update({
        'model_signature': robot_signature(urdf, [bringup / ('config/' + name) for name in ('robot.yaml', 'remani.yaml', 'simulation_collision.yaml', 'coupled_execution.yaml', 'manual_control.yaml', 'arm_first.yaml')] + [Path(share('rangermini_moveit_config')) / 'config/rangermini_xarm6.srdf'], model_data=dict(derived,**planning_overrides)),
        'robot_urdf_file': str(urdf), 'robot_urdf_sha256': hashlib.sha256(urdf.read_bytes()).hexdigest(),
        'robot_srdf_file': str(Path(share('rangermini_moveit_config')) / 'config/rangermini_xarm6.srdf'),
        'world_file': str(world), 'world_metadata_file': str(metadata),
        'report_directory': get('report_directory'), 'grid_map.external_snapshots': True})
    coupled['record_response']=get('record_response')=='true'
    coupled['arm_first.stow']=robot_config['stow']
    coupled['arm_first.stow_tolerance_rad']=robot_config['stow_tolerance_rad']
    coupled['patrol_file'] = str(patrol)
    runtime = Node(package='mm_bringup', executable='simulation_runtime',
                   parameters=[str(bringup / 'config/remani.yaml'), str(bringup / 'config/coupled_execution.yaml'), str(bringup/'config/arm_first.yaml'), coupled], output='screen')
    server_command = ['gzserver', '--verbose', temporary_world, '-s', 'libgazebo_ros_init.so',
                      '-s', 'libgazebo_ros_factory.so']
    if get('disturbance_services') == 'true':
        server_command += ['-s', 'libgazebo_ros_force_system.so']
    server_env = dict(env)
    if get('record_physics_response') == 'true':
        observer = Path(get_package_prefix('mm_bringup'))/'lib/libphysics_response_observer.so'
        trace = Path(get('report_directory')).resolve()/'physics_response.jsonl.gz'
        if not observer.is_file() or trace.exists():
            raise ValueError('Physics observer requires its installed library and a new trace path')
        server_env['RISK_MM_PHYSICS_RESPONSE'] = str(trace)
        server_command += ['-s', str(observer)]
    server_command += ['--ros-args', '--params-file', str(bringup / 'config/gazebo.yaml')]
    server = ExecuteProcess(cmd=server_command,
                            additional_env=server_env, output='screen')
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-topic', 'robot_description', '-entity', 'rangermini',
                            '-x', get('x'), '-y', get('y'), '-z', '.003', '-Y', get('yaw'), '-timeout', '120'])
    controllers = Node(package='controller_manager', executable='spawner', output='screen',
                       arguments=['joint_state_broadcaster', 'arm_position_controller',
                                  'steer_position_controller', 'wheel_velocity_controller',
                                  '--controller-manager-timeout', '90'])

    def spawned(event, context):
        return [controllers] if event.returncode == 0 else [EmitEvent(event=Shutdown(reason='Robot spawn failed'))]

    def activated(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Controller activation failed'))]
        return [runtime,
                Node(package='mm_bringup', executable='sim_control_gui', parameters=[gui_parameters], output='screen',
                     condition=IfCondition(LaunchConfiguration('controls')))]

    return [RegisterEventHandler(OnProcessExit(target_action=runtime, on_exit=[
                EmitEvent(event=Shutdown(reason='C++ simulation runtime exited'))])),
            server,
            Node(package='mm_bringup', executable='moving_image_recorder',
                 parameters=[sim, {'output_directory': str(Path(get('report_directory')) / 'images'),
                     'capture_hz': 5.0 if json.loads(metadata.read_text()).get('inspection_observations') else 1.0,
                     'max_frames': 10000 if json.loads(metadata.read_text()).get('inspection_observations') else 2000}],
                 output='screen', condition=IfCondition(LaunchConfiguration('record_images'))),
            ExecuteProcess(cmd=['gzclient'], additional_env=env, output='screen',
                           condition=IfCondition(LaunchConfiguration('gui'))),
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[sim, {'robot_description': ParameterValue(Command([
                     str(Path(get_package_prefix('mm_bringup')) / 'lib/mm_bringup/prepare_sim')]), value_type=str)}]),
            spawn,
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawned)),
            RegisterEventHandler(OnProcessExit(target_action=controllers, on_exit=activated)),
            RegisterEventHandler(OnProcessExit(target_action=server, on_exit=[
                EmitEvent(event=Shutdown(reason='Gazebo server exited'))])),
            Node(package='rviz2', executable='rviz2', parameters=[sim],
                 arguments=['-d', str(rviz_file)],
                 condition=IfCondition(LaunchConfiguration('rviz'))),
            Node(package='mm_bringup', executable='inspection_visualization',
                 parameters=[str(bringup / 'config/visualization.yaml'),dict(sim,
                   world_file=str(world),world_metadata_file=str(metadata),
                   patrol_file=str(patrol),
                   map_resolution=float(yaml.safe_load((bringup / 'config/remani.yaml').read_text())['/**']['ros__parameters']['grid_map.resolution']))],
                 output='screen',condition=IfCondition(LaunchConfiguration('rviz')))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('report_directory', default_value=str(Path(os.environ.get('RISK_MM_ROOT', str(Path.cwd()))) / 'reports/runtime')),
        DeclareLaunchArgument('gui_initial_goal', default_value='[]'),
        DeclareLaunchArgument('record_images', default_value='true'),
        DeclareLaunchArgument('record_response', default_value='false'),
        DeclareLaunchArgument('record_physics_response', default_value='false'),
        DeclareLaunchArgument('disturbance_services', default_value='false'),
        DeclareLaunchArgument('world', default_value='s6_factory_inspection_v1'),
        DeclareLaunchArgument('world_file', default_value=''),
        DeclareLaunchArgument('world_metadata_file', default_value=''),
        DeclareLaunchArgument('patrol_file', default_value=''),
        DeclareLaunchArgument('arm_sampling', default_value='configured'),
        DeclareLaunchArgument('arm_extension_fraction', default_value=''),
        DeclareLaunchArgument('arm_soft_margin_m', default_value=''),
        DeclareLaunchArgument('arm_search_budget_ms', default_value=''),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('controls', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('x', default_value='-8.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='3.141592653589793'),
        OpaqueFunction(function=assemble)])
