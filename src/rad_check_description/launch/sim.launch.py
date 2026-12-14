import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rad_check_share = get_package_share_directory('rad_check_description')

    world_file = os.path.join(rad_check_share, 'worlds', 'lhc_tunnel.sdf')
    fra2mo_xacro = os.path.join(rad_check_share, 'urdf', 'fra2mo_cam.urdf.xacro')
    kuka_xacro = os.path.join(rad_check_share, 'urdf', 'iiwa_rad_tool.config.xacro')
    kuka_base_frame = os.path.join(rad_check_share, 'config', 'kuka_base_frame.yaml')
    cartridge_sdf = os.path.join(rad_check_share, 'models', 'sample_cartridge', 'model.sdf')

    declared_arguments = [
        DeclareLaunchArgument('fra2mo_x', default_value='-5.6'),
        DeclareLaunchArgument('fra2mo_y', default_value='0.0'),
        DeclareLaunchArgument('kuka_command_interface', default_value='effort'),
        DeclareLaunchArgument('kuka_controller', default_value='effort_controller'),
        DeclareLaunchArgument('hotspot_active', default_value='false'),
    ]

    fra2mo_x = LaunchConfiguration('fra2mo_x')
    fra2mo_y = LaunchConfiguration('fra2mo_y')
    kuka_cmd_if = LaunchConfiguration('kuka_command_interface')
    kuka_ctrl = LaunchConfiguration('kuka_controller')
    hotspot_active = LaunchConfiguration('hotspot_active')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ]),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    fra2mo_desc = {
        'robot_description': ParameterValue(Command(['xacro ', fra2mo_xacro]), value_type=str)
    }

    fra2mo_rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='fra2mo',
        parameters=[fra2mo_desc, {'use_sim_time': True}],
        remappings=[('/fra2mo/tf', '/tf'), ('/fra2mo/tf_static', '/tf_static')],
    )

    fra2mo_jsp = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        namespace='fra2mo',
        parameters=[{'use_sim_time': True}],
    )

    spawn_fra2mo = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', '/fra2mo/robot_description',
            '-name', 'fra2mo',
            '-allow_renaming', 'true',
            '-x', fra2mo_x,
            '-y', fra2mo_y,
            '-z', '0.01',
        ],
    )

    spawn_cartridge = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-file', cartridge_sdf,
            '-name', 'sample_cartridge',
            '-x', PythonExpression(['float(', fra2mo_x, ') - 0.165']),
            '-y', fra2mo_y,
            '-z', '0.165',
        ],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist@ignition.msgs.Twist',
            '/model/fra2mo/odometry@nav_msgs/msg/Odometry@ignition.msgs.Odometry',
            '/model/fra2mo/tf@tf2_msgs/msg/TFMessage@ignition.msgs.Pose_V',
            '/lidar@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/fra2mo/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/fra2mo/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            '/kuka/scan_camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/kuka/magnet/attach@std_msgs/msg/Empty]ignition.msgs.Empty',
            '/kuka/magnet/detach@std_msgs/msg/Empty]ignition.msgs.Empty',
            '/kuka/magnet/state@std_msgs/msg/String[ignition.msgs.StringMsg',
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        ],
        output='screen',
    )

    odom_tf = Node(
        package='ros2_fra2mo',
        executable='dynamic_tf_publisher',
        name='odom_tf',
        parameters=[{'use_sim_time': True}],
    )

    kuka_desc = {
        'robot_description': ParameterValue(
            Command([
                FindExecutable(name='xacro'), ' ', kuka_xacro,
                ' use_sim:=true',
                ' use_fake_hardware:=false',
                ' command_interface:=', kuka_cmd_if,
                ' base_frame_file:=', kuka_base_frame,
                ' runtime_config_package:=rad_check_description',
                ' controllers_file:=kuka_controllers.yaml',
            ]),
            value_type=str,
        )
    }

    kuka_rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[kuka_desc, {'use_sim_time': True}],
    )

    spawn_kuka = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', '/robot_description',
            '-name', 'iiwa',
            '-allow_renaming', 'true',
        ],
    )

    kuka_ctrl_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            kuka_ctrl,
            '--activate-as-group',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
            '--switch-timeout', '30.0',
        ],
    )

    kuka_server = Node(
        package='rad_check_control',
        executable='kuka_scan_server',
        parameters=[{'hotspot_active': ParameterValue(hotspot_active, value_type=bool)}],
        output='screen',
    )

    initial_detach = ExecuteProcess(
        cmd=['ign', 'topic', '-t', '/kuka/magnet/detach', '-m', 'ignition.msgs.Empty', '-p', ''],
        output='screen',
    )

    delay_cartridge = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_fra2mo,
            on_exit=[TimerAction(period=0.5, actions=[spawn_cartridge])],
        )
    )
    delay_detach = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_cartridge,
            on_exit=[TimerAction(period=0.1, actions=[initial_detach])],
        )
    )

    return LaunchDescription(declared_arguments + [
        gazebo,
        fra2mo_rsp,
        fra2mo_jsp,
        spawn_fra2mo,
        delay_cartridge,
        delay_detach,
        bridge,
        odom_tf,
        kuka_rsp,
        spawn_kuka,
        kuka_ctrl_spawner,
        kuka_server,
    ])
