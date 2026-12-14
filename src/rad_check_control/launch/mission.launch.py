import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('rad_check_description')
    ctrl_share = get_package_share_directory('rad_check_control')

    sim_launch = os.path.join(desc_share, 'launch', 'sim.launch.py')
    default_params = os.path.join(ctrl_share, 'config', 'mission_params.yaml')

    declared_arguments = [
        DeclareLaunchArgument('fra2mo_x', default_value='-5.6'),
        DeclareLaunchArgument('fra2mo_y', default_value='0.0'),
        DeclareLaunchArgument('hotspot_active', default_value='false'),
        DeclareLaunchArgument('max_retries', default_value='1'),
        DeclareLaunchArgument('launch_hud', default_value='true'),
        DeclareLaunchArgument('mission_delay', default_value='15.0'),
        DeclareLaunchArgument('params_file', default_value=default_params),
    ]

    fra2mo_x = LaunchConfiguration('fra2mo_x')
    fra2mo_y = LaunchConfiguration('fra2mo_y')
    hotspot_active = LaunchConfiguration('hotspot_active')
    max_retries = LaunchConfiguration('max_retries')
    launch_hud = LaunchConfiguration('launch_hud')
    mission_delay = LaunchConfiguration('mission_delay')
    params_file = LaunchConfiguration('params_file')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments={
            'fra2mo_x': fra2mo_x,
            'fra2mo_y': fra2mo_y,
            'hotspot_active': hotspot_active,
        }.items(),
    )

    kuka_hud = Node(
        package='rad_check_control',
        executable='kuka_cam_hud.py',
        parameters=[params_file],
        condition=IfCondition(launch_hud),
        output='screen',
    )

    fra2mo_mission = Node(
        package='rad_check_control',
        executable='fra2mo_mission_node.py',
        parameters=[
            params_file,
            {'max_retries': ParameterValue(max_retries, value_type=int)},
        ],
        output='screen',
    )

    delayed_mission = TimerAction(
        period=mission_delay,
        actions=[fra2mo_mission],
    )

    return LaunchDescription(declared_arguments + [
        sim,
        kuka_hud,
        delayed_mission,
    ])
