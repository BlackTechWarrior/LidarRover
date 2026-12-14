"""Everything the rover runs, from one command.

    ros2 launch rover_bringup full_rover.launch.py                     # base: lidar, SLAM, Nav2, GUI
    ros2 launch rover_bringup full_rover.launch.py camera:=c922        # + Logitech + YOLO
    ros2 launch rover_bringup full_rover.launch.py radar:=true         # + LD2450 dots on the map
    ros2 launch rover_bringup full_rover.launch.py ultrasonic:=true    # + HC-SR04s in the safety check

Every extra (camera, radar, ultrasonic, vision guard, person advisor) is off by default, so a rover
without that hardware runs exactly the base stack. `ros2 launch ... --show-args` lists every option.
"""
import math
import os
import re
import tempfile

import yaml
from ament_index_python.packages import (get_package_share_directory, get_package_prefix,
                                         PackageNotFoundError)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# nav2_params.yaml is tuned on the Pi (Jazzy). Humble spells these plugins with '/', so on the
# Jetson (Humble) the launch writes a copy with Humble's names; every other setting is the same.
HUMBLE_PLUGIN_NAMES = {
    'nav2_navfn_planner::NavfnPlanner': 'nav2_navfn_planner/NavfnPlanner',
    'nav2_behaviors::Spin': 'nav2_behaviors/Spin',
    'nav2_behaviors::BackUp': 'nav2_behaviors/BackUp',
    'nav2_behaviors::DriveOnHeading': 'nav2_behaviors/DriveOnHeading',
    'nav2_behaviors::Wait': 'nav2_behaviors/Wait',
    'nav2_behaviors::AssistedTeleop': 'nav2_behaviors/AssistedTeleop',
}

# Where things sit on the chassis, metres from base_link (the chassis centre, under the LiDAR).
# Chassis: 26 in long x 23 in wide (0.66 x 0.584 m) including wheels.
LIDAR_Z = 0.18
RADAR_X = 0.33            # front edge (13 in ahead of the LiDAR)
# HC-SR04 layouts (integration/wiring.md). In the rover's mount at the middle of the front edge.
#   two:    two sensors side by side, each angled out toward a front wheel's path
#           (ultrasonic_yaw_deg, default 30); the Due sends 'u <left cm> <right cm>'
#   center: one sensor pointing straight ahead; the Due sends 'u <cm> -1'
US_X, US_Y, US_Z = 0.33, 0.03, 0.08   # front edge, 3 cm either side of centre, 8 cm up: measure and fix


def ultrasonic_layout(context):
    """The sensors for ultrasonic:= (false | two | center; true means two)."""
    mode = LaunchConfiguration('ultrasonic').perform(context).lower()
    mode = 'two' if mode == 'true' else mode
    yaw = math.radians(float(LaunchConfiguration('ultrasonic_yaw_deg').perform(context)))
    if mode == 'two':
        return {'left': {'x': US_X, 'y': US_Y, 'z': US_Z, 'yaw': yaw},
                'right': {'x': US_X, 'y': -US_Y, 'z': US_Z, 'yaw': -yaw}}
    if mode == 'center':
        return {'center': {'x': US_X, 'y': 0.0, 'z': US_Z, 'yaw': 0.0}}
    return {}


def static_tf(child, x=0.0, y=0.0, z=0.0, yaw=0.0, condition=None):
    return Node(
        package='tf2_ros', executable='static_transform_publisher', name=f'tf_base_to_{child}',
        arguments=['--x', str(x), '--y', str(y), '--z', str(z), '--yaw', str(yaw),
                   '--pitch', '0', '--roll', '0', '--frame-id', 'base_link', '--child-frame-id', child],
        condition=condition, output='log')


def nav2_params_file(context, slim=False):
    """nav2_params.yaml as installed, with the recovery tree's full path, the ultrasonics as
    collision_monitor sources when they are on, and Humble's plugin names on the Jetson."""
    config = os.path.join(get_package_share_directory('rover_bringup'), 'config')
    path = os.path.join(config, 'nav2_params.yaml')
    sensors = ultrasonic_layout(context)
    cam_obstacles = (LaunchConfiguration('camera_obstacles').perform(context).lower() == 'true'
                     and LaunchConfiguration('camera').perform(context) == 'c922')
    humble = os.environ.get('ROS_DISTRO') == 'humble'
    with open(path) as f:
        params = yaml.safe_load(f)
    # bt_navigator needs the recovery tree's full path; the yaml only names the file
    bt = params['bt_navigator']['ros__parameters']
    name = bt.get('default_nav_to_pose_bt_xml', '')
    if slim:
        bt['navigators'] = ['navigate_to_pose']   # the only one the rover uses
    if LaunchConfiguration('autoheal').perform(context).lower() == 'true':
        name = 'navigate_autoheal.xml'   # its recovery step is rover_autonomy_node's "escape"
    if name and not os.path.isabs(name):
        bt['default_nav_to_pose_bt_xml'] = os.path.join(config, name)
    if sensors:
        cm = params['collision_monitor']['ros__parameters']
        for side in sensors:
            name = f'ultrasonic_{side}'
            cm['observation_sources'].append(name)
            cm[name] = {'type': 'range', 'topic': f'/ultrasonic/{side}', 'obstacles_angle': 0.26,
                        'enabled': True}
    if LaunchConfiguration('guard').perform(context).lower() == 'steer':
        # steer_guard_node does the direction-aware check (stop, slow, steer out) in front of
        # collision_monitor. What stays here is the backstop: the footprint check on the command
        # that is really sent, and collision_monitor's own stop when the LiDAR goes silent. The
        # fixed zones (stop strip, slow zones, turn zones) are out: they refused by where a point
        # was, not by where the rover was going.
        cm = params['collision_monitor']['ros__parameters']
        cm['cmd_vel_in_topic'] = 'cmd_vel_guard'
        cm['polygons'] = ['FootprintApproach']
        cm['FootprintApproach']['time_before_collision'] = 0.6   # the guard looks 1.0 s ahead already
    else:
        if LaunchConfiguration('turn_zones').perform(context).lower() != 'true':
            for zone in ('TurnLeftSide', 'TurnRightSide', 'TurnFront', 'TurnRear'):
                params['collision_monitor']['ros__parameters'][zone]['enabled'] = False
        if LaunchConfiguration('slow_zones').perform(context).lower() != 'true':
            for zone in ('SlowZone', 'SlowZoneNear'):
                params['collision_monitor']['ros__parameters'][zone]['enabled'] = False
    if cam_obstacles:
        # where YOLO's objects meet the floor (yolo_camera_node), remembered a few seconds
        cm = params['collision_monitor']['ros__parameters']
        cm['observation_sources'].append('camera_obstacles')
        cm['camera_obstacles'] = {'type': 'pointcloud', 'topic': '/camera/obstacles',
                                  'min_height': 0.0, 'max_height': 2.0, 'enabled': True}
    text = yaml.safe_dump(params, sort_keys=False)
    if humble:
        for jazzy, hum in HUMBLE_PLUGIN_NAMES.items():
            text = re.sub(r'''(["']?)''' + re.escape(jazzy) + r'\1', r'\g<1>' + hum + r'\1', text)
    out = os.path.join(tempfile.gettempdir(), 'rover_nav2_params.yaml')
    with open(out, 'w') as f:
        f.write(text)
    return out


# The Nav2 servers the rover uses. Nav2's own launch file also starts smoother_server, route_server,
# waypoint_follower and docking_server; nothing here calls them, each costs memory and start-up
# time, and all ten are brought up in one chain: on 11/12 (simulator) route_server hung while being
# configured, so collision_monitor was never activated and the rover could not move at all.
NAV2_NODES = [
    # (package, executable, name, extra remappings)
    ('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_planner', 'planner_server', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', []),
    ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_collision_monitor', 'collision_monitor', 'collision_monitor', []),
]


def launch_nav2(context):
    if LaunchConfiguration('nav2_all_servers').perform(context).lower() != 'true':
        params = nav2_params_file(context, slim=True)
        nodes = [Node(package=pkg, executable=exe, name=name, output='screen', parameters=[params],
                      respawn=True, respawn_delay=2.0,
                      remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')] + extra)
                 for pkg, exe, name, extra in NAV2_NODES]
        nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                          name='lifecycle_manager_navigation', output='screen',
                          parameters=[{'autostart': True, 'use_sim_time': False,
                                       'node_names': [n[2] for n in NAV2_NODES]}]))
        return nodes
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
        ]),
        launch_arguments={'use_sim_time': 'false', 'params_file': nav2_params_file(context)}.items()
    )]


def generate_launch_description():
    pkg_share = get_package_share_directory('rover_bringup')
    slam_params = os.path.join(pkg_share, 'config', 'mapper_params.yaml')
    lib_dir = os.path.join(get_package_prefix('rover_bringup'), 'lib', 'rover_bringup')
    distro = os.environ.get('ROS_DISTRO', 'jazzy')

    args = [
        DeclareLaunchArgument('use_joy', default_value='true',
                              description='Start joy_node for a PS5 controller paired to the Pi. The PS5 and '
                                          'the web GUI no longer fight over /joy, so leaving it on is fine.'),
        DeclareLaunchArgument('lidar_port',
                              default_value='/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0',
                              description='Serial port of the RPLidar. The by-id name stays put when another '
                                          'USB-serial device (the radar) is plugged in; /dev/ttyUSB0 may not.'),
        DeclareLaunchArgument('camera', default_value='none',
                              description="none | c922 (Logitech + YOLO, MJPEG on :5000, /camera/detections) "
                                          "| realsense (realsense2_camera)"),
        DeclareLaunchArgument('yolo_python', default_value=os.path.expanduser('~/yolo-env/bin/python3'),
                              description='Python with ultralytics installed, for camera:=c922'),
        DeclareLaunchArgument('yolo_model', default_value=os.path.expanduser('~/yolo26n.pt'),
                              description='YOLO weights; an NCNN export next to it is used when present'),
        DeclareLaunchArgument('yolo_pydeps', default_value='',
                              description='Extra Python packages for the YOLO process only (ncnn), kept out of '
                                          'the venv, e.g. ~/rover_trial/pydeps'),
        DeclareLaunchArgument('yolo_threads', default_value='2',
                              description='CPU cores YOLO may use (of 4). More = faster boxes, less left for driving'),
        DeclareLaunchArgument('yolo_imgsz', default_value='416',
                              description='YOLO input size. Bigger sees farther, costs speed (old setting: 256)'),
        DeclareLaunchArgument('camera_obstacles', default_value='false',
                              description='camera:=c922 only: objects YOLO sees (chairs, people...) become '
                                          'obstacles in the safety check, placed where they meet the floor'),
        DeclareLaunchArgument('camera_pitch_deg', default_value='0',
                              description='camera tilt for camera_obstacles, degrees, + = pointing down'),
        DeclareLaunchArgument('vision_guard', default_value='false',
                              description='Stop Nav2 driving while YOLO sees a person in the middle of the '
                                          'frame (needs camera:=c922)'),
        DeclareLaunchArgument('person_advisor', default_value='false',
                              description='Slow Nav2 down near people seen by camera + LiDAR (needs a camera)'),
        DeclareLaunchArgument('radar', default_value='false',
                              description='HLK-LD2450 radar on a USB-serial adapter: people as dots on the map, '
                                          'published only while the rover stands still'),
        DeclareLaunchArgument('radar_port', default_value='auto',
                              description="Radar's serial port; auto = the USB-serial adapter that isn't the LiDAR"),
        DeclareLaunchArgument('radar_z', default_value='0.25', description='Radar height above base_link (m)'),
        DeclareLaunchArgument('radar_yaw', default_value='0.0',
                              description='Radar facing, radians: 0 forward, 3.1416 backward (sentry)'),
        DeclareLaunchArgument('radar_flip_x', default_value='false',
                              description='Mirror the radar left/right, if dots move the wrong way'),
        DeclareLaunchArgument('ultrasonic', default_value='false',  # false | two | center
                              description="Two HC-SR04 on the Due ('u <left cm> <right cm>' lines): adds them to "
                                          'the collision check, for obstacles below the LiDAR'),
        DeclareLaunchArgument('battery_empty_v', default_value='0.0',
                              description='Battery voltage shown as 0 % (0 = show volts only; see integration/battery.md)'),
        DeclareLaunchArgument('battery_full_v', default_value='0.0', description='Battery voltage shown as 100 %'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='Everything runs, but rover_master_node never opens the Arduino: '
                                          'the motors get nothing. For testing the safety chain on the bench.'),
        DeclareLaunchArgument('ultrasonic_yaw_deg', default_value='30',
                              description='ultrasonic:=two: how far each sensor points out from straight ahead'),
        DeclareLaunchArgument('ultrasonic_names', default_value='left,right',
                              description="names for the two numbers of a 'u' line; with ultrasonic:=center use center"),
        DeclareLaunchArgument('foxglove', default_value='true', description='Start foxglove_bridge on 8765'),
        DeclareLaunchArgument('autoheal', default_value='true',
                              description='rover_autonomy_node: LiDAR-aware escape when stuck, goals re-sent '
                                          'while a route exists, auto-map run to the end and back to the start, '
                                          'loaded maps checked, experience kept between runs. false = the '
                                          '11/11 behaviour (navigate_backup_first.xml).'),
        DeclareLaunchArgument('guard', default_value='steer',
                              description='The safety check on every drive command. steer = direction-aware '
                                          '(steer_guard_node): only motion that brings the chassis closer to '
                                          'something is slowed or stopped; steering round, backing and turning '
                                          'away stay allowed. zones = collision_monitor\'s fixed stop strip, '
                                          'slow zones and turn zones, as until 11/12.'),
        DeclareLaunchArgument('bump_memory', default_value='true',
                              description='Auto: remember a stalled push as an obstacle the LiDAR cannot see '
                                          '(10 min, in both route maps). On again since 11/12 18:50: with it '
                                          'off the rover drove into the same low obstacle three times in 30 s. '
                                          'A push that never got rolling (< 15 cm) is not counted.'),
        DeclareLaunchArgument('turn_zones', default_value='true',
                              description='Refuse turns on the spot that would swing a corner into something. '
                                          'Also a switch in the GUI settings while running.'),
        DeclareLaunchArgument('slow_zones', default_value='true',
                              description='Slow down for things ahead before the stop strip. Also a switch '
                                          'in the GUI settings while running.'),
        DeclareLaunchArgument('explorer', default_value='builtin',
                              description='Who picks auto-map targets: builtin (the supervisor) or explore_lite. '
                                          'Never both: they cancel each other\'s goals.'),
        DeclareLaunchArgument('experience_dir', default_value=os.path.expanduser('~/.rover/experience'),
                              description='Where the rover keeps what it learned between runs'),
        DeclareLaunchArgument('scan_filter', default_value='true',
                              description="scan_filter_node: drops the rover's own parts (radar bracket, cables) "
                                          'from the LiDAR scan before anything else reads it. false = raw scan.'),
        DeclareLaunchArgument('nav2_all_servers', default_value='false',
                              description="true = start Nav2 through its own launch file, with the four servers "
                                          'the rover never uses (smoother, route, waypoint follower, docking)'),
        DeclareLaunchArgument('lidar_x', default_value='0.0',
                              description='LiDAR ahead (+) or behind (-) of the chassis centre, metres. Moves the '
                                          'LiDAR in TF, in the escape geometry and in the self-filter together.'),
        DeclareLaunchArgument('dry_run_moves', default_value='false',
                              description='With dry_run: the pretend rover moves as commanded (see sim/README.md)'),
        DeclareLaunchArgument('lidar', default_value='true',
                              description='false = no RPLidar driver (something else publishes /scan: sim/)'),
        DeclareLaunchArgument('web', default_value='true',
                              description='Serve the web GUI from this launch. rover-web.service passes false, '
                                          'because it already serves the page and started this launch.'),
        DeclareLaunchArgument('web_port', default_value='8080', description='Port for the web GUI'),
        DeclareLaunchArgument('rosbridge_port', default_value='9090', description='Port the web GUI connects to'),
        DeclareLaunchArgument('gui_dir', default_value='',
                              description='Serve the GUI from this folder instead of the installed copy'),
        DeclareLaunchArgument('maps_dir', default_value=os.path.expanduser('~/maps'),
                              description='Where maps saved from the web GUI are kept'),
    ]

    joy_node = Node(
        package='joy', executable='joy_node', name='joy_node', output='screen',
        # at most 20 stick messages a second (it sent ~57, one per tiny stick wobble; each one
        # costs rover_master_node CPU time)
        parameters=[{'coalesce_interval_ms': 50}],
        condition=IfCondition(LaunchConfiguration('use_joy'))
    )

    # RPLidar. Started here rather than through rplidar_ros's launch files: Jazzy's package has
    # rplidar.launch.py but Humble's (Slamtec 2.1.4) only has per-model files.
    rplidar = Node(
        package='rplidar_ros', executable='rplidar_composition', name='rplidar_composition', output='screen',
        respawn=True, respawn_delay=2.0,    # scan_filter_node stops it when it goes silent; this starts it again
        parameters=[{
            'serial_port': LaunchConfiguration('lidar_port'),
            'serial_baudrate': 115200,  # A1 / A2; 256000 for an A3
            'frame_id': 'laser',
            'inverted': False,
            'angle_compensate': True,
        }],
        # with the filter on, the driver's scan goes to /scan_raw and scan_filter_node publishes /scan
        remappings=[('scan', PythonExpression(["'scan_raw' if '", LaunchConfiguration('scan_filter'),
                                               "'.lower() == 'true' else 'scan'"]))],
        condition=IfCondition(LaunchConfiguration('lidar'))
    )
    scan_filter = Node(
        package='rover_bringup', executable='scan_filter_node.py', name='scan_filter_node', output='screen',
        condition=IfCondition(LaunchConfiguration('scan_filter')),
        parameters=[{'experience_dir': ParameterValue(LaunchConfiguration('experience_dir'), value_type=str),
                     'lidar_x': ParameterValue(LaunchConfiguration('lidar_x'), value_type=float)}]
    )

    # The supervisor: un-sticks the rover, re-sends goals, finishes auto-map, keeps the experience files
    rover_autonomy = Node(
        package='rover_bringup', executable='rover_autonomy_node.py', name='rover_autonomy_node', output='screen',
        condition=IfCondition(LaunchConfiguration('autoheal')),
        respawn=True, respawn_delay=2.0,   # the thing that heals the rover must come back by itself
        parameters=[{
            'experience_dir': ParameterValue(LaunchConfiguration('experience_dir'), value_type=str),
            'lidar_x': ParameterValue(LaunchConfiguration('lidar_x'), value_type=float),
            'explorer': ParameterValue(LaunchConfiguration('explorer'), value_type=str),
            'guard': ParameterValue(LaunchConfiguration('guard'), value_type=str),
            'bump_memory': ParameterValue(LaunchConfiguration('bump_memory'), value_type=bool),
        }]
    )

    # The direction-aware safety check (guard:=steer). respawn: without it nothing reaches the motors.
    steer_guard = Node(
        package='rover_bringup', executable='steer_guard_node.py', name='steer_guard', output='screen',
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('guard'), "' == 'steer'"])),
        respawn=True, respawn_delay=1.0,
        parameters=[{
            'lidar_x': ParameterValue(LaunchConfiguration('lidar_x'), value_type=float),
            'slow_down': ParameterValue(LaunchConfiguration('slow_zones'), value_type=bool),
            'check_turns': ParameterValue(LaunchConfiguration('turn_zones'), value_type=bool),
        }]
    )

    rover_master = Node(
        package='rover_bringup', executable='rover_master_node.py', name='rover_master_node', output='screen',
        parameters=[{
            'vision_guard_enabled': ParameterValue(LaunchConfiguration('vision_guard'), value_type=bool),
            'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
            'dry_run_moves': ParameterValue(LaunchConfiguration('dry_run_moves'), value_type=bool),
            'slow_zones': ParameterValue(LaunchConfiguration('slow_zones'), value_type=bool),
            'turn_zones': ParameterValue(LaunchConfiguration('turn_zones'), value_type=bool),
            'supervised': ParameterValue(LaunchConfiguration('autoheal'), value_type=bool),
            'guard': ParameterValue(LaunchConfiguration('guard'), value_type=str),
            'explorer': ParameterValue(LaunchConfiguration('explorer'), value_type=str),
            'battery_empty_v': ParameterValue(LaunchConfiguration('battery_empty_v'), value_type=float),
            'battery_full_v': ParameterValue(LaunchConfiguration('battery_full_v'), value_type=float),
            # which /ultrasonic/<name> topics the two numbers of a 'u' line go to
            'ultrasonic_names': ParameterValue(LaunchConfiguration('ultrasonic_names'), value_type=str),
        }]
    )

    # Every drive source -> one command -> Nav2's collision_monitor -> rover_master_node -> motors
    twist_mux = Node(
        package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
        parameters=[os.path.join(pkg_share, 'config', 'twist_mux.yaml')],
        remappings=[('cmd_vel_out', '/cmd_vel_mux')]
    )

    semantic_nav2_advisor = Node(
        package='rover_bringup', executable='semantic_nav2_advisor.py', name='semantic_nav2_advisor',
        output='screen', parameters=[{'enabled': True}],
        condition=IfCondition(LaunchConfiguration('person_advisor'))
    )

    tfs = [Node(
        package='tf2_ros', executable='static_transform_publisher', name='tf_base_to_laser',
        arguments=['--x', LaunchConfiguration('lidar_x'), '--y', '0', '--z', str(LIDAR_Z), '--yaw', '0',
                   '--pitch', '0', '--roll', '0', '--frame-id', 'base_link', '--child-frame-id', 'laser'],
        output='log')]
    def ultrasonic_tfs(context):
        return [static_tf(f'ultrasonic_{side}', p['x'], p['y'], p['z'], p['yaw'])
                for side, p in ultrasonic_layout(context).items()]
    tfs.append(OpaqueFunction(function=ultrasonic_tfs))
    tfs.append(Node(
        package='tf2_ros', executable='static_transform_publisher', name='tf_base_to_radar',
        arguments=['--x', str(RADAR_X), '--y', '0', '--z', LaunchConfiguration('radar_z'),
                   '--yaw', LaunchConfiguration('radar_yaw'), '--pitch', '0', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'radar'],
        condition=IfCondition(LaunchConfiguration('radar')), output='log'))

    slam_toolbox = TimerAction(period=5.0, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_sync_launch.py')
        ]),
        launch_arguments={'slam_params_file': slam_params}.items()
    )])

    # Nav2 (also runs collision_monitor, the safety check for manual driving too)
    nav2 = TimerAction(period=10.0, actions=[OpaqueFunction(function=launch_nav2)])

    try:
        foxglove = TimerAction(period=5.0, actions=[IncludeLaunchDescription(
            AnyLaunchDescriptionSource([
                os.path.join(get_package_share_directory('foxglove_bridge'), 'launch', 'foxglove_bridge_launch.xml')
            ]),
            launch_arguments={'port': '8765'}.items(),
            condition=IfCondition(LaunchConfiguration('foxglove'))
        )])
    except PackageNotFoundError:
        foxglove = LogInfo(msg='foxglove_bridge is not installed: no Foxglove link (everything else works)')

    # Logitech C922 + YOLO (runs in the yolo-env venv, so it is a process, not a Node)
    c922 = ExecuteProcess(
        # normal priority: at nice 10 it got ~1 core and ran at 2-3 fps (284 ms per frame) next to
        # SLAM + Nav2; the --max-fps cap is what keeps it from taking every core
        cmd=[LaunchConfiguration('yolo_python'), os.path.join(lib_dir, 'yolo_camera_node.py'),
             '--model', LaunchConfiguration('yolo_model'), '--imgsz', LaunchConfiguration('yolo_imgsz'),
             '--max-fps', '8',
             '--obstacles', LaunchConfiguration('camera_obstacles'),
             '--cam-pitch-deg', LaunchConfiguration('camera_pitch_deg')],
        name='yolo_camera', output='screen',
        # ncnn lives outside the venv; only this process sees it. No pip installs at run time.
        additional_env={'PYTHONPATH': [LaunchConfiguration('yolo_pydeps'), ':',
                                       EnvironmentVariable('PYTHONPATH', default_value='')],
                        'YOLO_AUTOINSTALL': 'false',
                        # YOLO's maths library (NCNN, via OpenMP) starts one thread per core and its
                        # idle threads spin while they wait, so it took 1.1-1.5 of the 4 cores and
                        # starved Nav2 (controller at 5-7 Hz instead of 10, 11/11). Cap it at
                        # yolo_threads cores and let idle threads sleep.
                        'OMP_THREAD_LIMIT': LaunchConfiguration('yolo_threads'),
                        'OMP_NUM_THREADS': LaunchConfiguration('yolo_threads'),
                        'OMP_WAIT_POLICY': 'PASSIVE'},
        condition=LaunchConfigurationEquals('camera', 'c922')
    )

    realsense_on = LaunchConfigurationEquals('camera', 'realsense')
    try:
        realsense = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
            ]),
            condition=realsense_on
        )
    except PackageNotFoundError:
        realsense = LogInfo(condition=realsense_on,
                            msg='camera:=realsense, but realsense2_camera is not installed. Install it with: '
                                f'sudo apt install ros-{distro}-realsense2-camera ros-{distro}-image-transport-plugins')

    radar = Node(
        package='rover_bringup', executable='radar_node.py', name='radar_node', output='screen',
        condition=IfCondition(LaunchConfiguration('radar')),
        parameters=[{
            'port': LaunchConfiguration('radar_port'),
            'lidar_port': LaunchConfiguration('lidar_port'),
            'flip_x': ParameterValue(LaunchConfiguration('radar_flip_x'), value_type=bool),
        }]
    )

    # Web GUI: rosbridge for the page's ROS link, rover_web_node to serve the page and save/load maps.
    # Open http://<rover-ip>:<web_port> from any device on the rover's network.
    try:
        rosbridge = IncludeLaunchDescription(
            AnyLaunchDescriptionSource([
                os.path.join(get_package_share_directory('rosbridge_server'), 'launch', 'rosbridge_websocket_launch.xml')
            ]),
            launch_arguments={'port': LaunchConfiguration('rosbridge_port')}.items()
        )
    except PackageNotFoundError:
        rosbridge = LogInfo(msg='rosbridge_server is not installed, so the web GUI cannot connect. '
                                f'Install it with: sudo apt install ros-{distro}-rosbridge-suite')

    web_node = Node(
        package='rover_bringup', executable='rover_web_node.py', name='rover_web_node', output='screen',
        condition=IfCondition(LaunchConfiguration('web')),
        parameters=[{
            'manage_stack': False,  # started by this launch, so it must not try to start or stop it
            'port': ParameterValue(LaunchConfiguration('web_port'), value_type=int),
            'gui_dir': ParameterValue(LaunchConfiguration('gui_dir'), value_type=str),
            'maps_dir': ParameterValue(LaunchConfiguration('maps_dir'), value_type=str),
        }]
    )

    return LaunchDescription(args + tfs + [
        joy_node,
        rplidar,
        rover_master,
        rover_autonomy,
        scan_filter,
        steer_guard,
        twist_mux,
        semantic_nav2_advisor,
        slam_toolbox,
        foxglove,
        nav2,
        c922,
        realsense,
        radar,
        rosbridge,
        web_node,
    ])
