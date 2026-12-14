import os
import re
import tempfile
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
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


def nav2_params_for_distro(path):
    if os.environ.get('ROS_DISTRO') != 'humble':
        return path
    with open(path) as f:
        text = f.read()
    for jazzy, humble in HUMBLE_PLUGIN_NAMES.items():
        text = re.sub(r'''(["'])''' + re.escape(jazzy) + r'\1', r'\g<1>' + humble + r'\1', text)
    out = os.path.join(tempfile.gettempdir(), 'rover_nav2_params_humble.yaml')
    with open(out, 'w') as f:
        f.write(text)
    return out


def generate_launch_description():
    pkg_share = get_package_share_directory('rover_bringup')
    nav2_params = nav2_params_for_distro(os.path.join(pkg_share, 'config', 'nav2_params.yaml'))
    slam_params = os.path.join(pkg_share, 'config', 'mapper_params.yaml')

    # Launch arguments, e.g. `ros2 launch rover_bringup full_rover.launch.py use_joy:=false`
    args = [
        DeclareLaunchArgument('use_joy', default_value='true',
                              description='Start joy_node for a PS5 controller paired to the Pi. '
                                          'Set false when driving only from the web GUI, so the two do not fight over /joy.'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0', description='Serial port of the RPLidar'),
        DeclareLaunchArgument('camera', default_value='false',
                              description='Start the RealSense driver (realsense2_camera), for the web GUI camera view '
                                          'and anything else that reads /camera/camera/*.'),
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

    # 1. Joy Node
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_joy'))
    )

    # 2. RPLidar Node. Started here rather than through rplidar_ros's launch files: Jazzy's
    #    package has rplidar.launch.py but Humble's (Slamtec 2.1.4) only has per-model files.
    #    Both build rplidar_composition; these are the settings the Pi's rplidar.launch.py used.
    rplidar_launch = Node(
        package='rplidar_ros',
        executable='rplidar_composition',
        name='rplidar_composition',
        output='screen',
        parameters=[{
            'serial_port': LaunchConfiguration('lidar_port'),
            'serial_baudrate': 115200,  # A1 / A2; 256000 for an A3
            'frame_id': 'laser',
            'inverted': False,
            'angle_compensate': True,
        }]
    )

    # 3. Rover Master Node
    rover_master = Node(
        package='rover_bringup',
        executable='rover_master_node.py',
        name='rover_master_node',
        output='screen'
    )

    # 4. Static TF (base_link -> laser)
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '0.03',
            '--y', '0.0',
            '--z', '0.18',
            '--yaw', '0',
            '--pitch', '0',
            '--roll', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'laser'
        ],
        output='screen'
    )

    # 5. SLAM Toolbox (Online Sync)
    slam_toolbox_launch = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_sync_launch.py')
                ]),
                launch_arguments={'slam_params_file': slam_params}.items()
            )
        ]
    )

    # 6. Nav2 Navigation Stack (delayed by 4 seconds to allow TF tree stabilization)
    nav2_launch = TimerAction(
        period=10.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
                ]),
                launch_arguments={
                    'use_sim_time': 'false',
                    'params_file': nav2_params
                }.items()
            )
        ]
    )

    # 7. Foxglove Bridge (delayed by 2 seconds)
    foxglove_launch = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource([
                    os.path.join(get_package_share_directory('foxglove_bridge'), 'launch', 'foxglove_bridge_launch.xml')
                ]),
                launch_arguments={'port': '8765'}.items()
            )
        ]
    )

    # 8. RealSense camera (camera:=true). Its topics live under /camera/camera/; the web GUI shows
    #    color/image_raw/compressed, which needs image_transport's compressed plugin installed.
    camera_on = IfCondition(LaunchConfiguration('camera'))
    try:
        camera_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
            ]),
            condition=camera_on
        )
    except PackageNotFoundError:
        distro = os.environ.get('ROS_DISTRO', 'jazzy')
        camera_launch = LogInfo(condition=camera_on,
                                msg='camera:=true, but realsense2_camera is not installed. Install it with: '
                                    f'sudo apt install ros-{distro}-realsense2-camera ros-{distro}-image-transport-plugins')

    # 9. Web GUI: rosbridge for the page's ROS link, rover_web_node to serve the page and save/load maps.
    #    Open http://<rover-ip>:<web_port> from any device on the rover's network. Usually rover-web.service
    #    runs rover_web_node from boot and starts this launch with web:=false; this copy is the fallback.
    try:
        rosbridge_launch = IncludeLaunchDescription(
            AnyLaunchDescriptionSource([
                os.path.join(get_package_share_directory('rosbridge_server'), 'launch', 'rosbridge_websocket_launch.xml')
            ]),
            launch_arguments={'port': LaunchConfiguration('rosbridge_port')}.items()
        )
    except PackageNotFoundError:
        rosbridge_launch = LogInfo(msg='rosbridge_server is not installed, so the web GUI cannot connect. '
                                       f'Install it with: sudo apt install ros-{os.environ.get("ROS_DISTRO", "jazzy")}-rosbridge-suite')

    web_node = Node(
        package='rover_bringup',
        executable='rover_web_node.py',
        name='rover_web_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('web')),
        parameters=[{
            # started by this launch, so it must not try to start or stop it
            'manage_stack': False,
            'port': ParameterValue(LaunchConfiguration('web_port'), value_type=int),
            # value_type=str keeps an empty gui_dir a string instead of YAML null
            'gui_dir': ParameterValue(LaunchConfiguration('gui_dir'), value_type=str),
            'maps_dir': ParameterValue(LaunchConfiguration('maps_dir'), value_type=str),
        }]
    )

    return LaunchDescription(args + [
        joy_node,
        rplidar_launch,
        rover_master,
        static_tf,
        slam_toolbox_launch,
        foxglove_launch,
        nav2_launch,
        camera_launch,
        rosbridge_launch,
        web_node
    ])

