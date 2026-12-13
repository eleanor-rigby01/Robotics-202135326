from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_navigation_backend(context, share):
    mode = LaunchConfiguration('mode').perform(context)
    if mode == 'mapping':
        slam = Path(get_package_share_directory('slam_toolbox'))
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(slam / 'launch/online_async_launch.py')),
            launch_arguments={
                'slam_params_file': str(share / 'config/slam_mapping.yaml'),
                'use_sim_time': 'false',
                'autostart': 'true',
            }.items(),
        )]

    map_arg = LaunchConfiguration('map').perform(context)
    map_path = Path(map_arg).expanduser()
    if not map_arg or not map_path.is_file():
        raise RuntimeError('Navigation needs map:=/absolute/path/to/a_saved_map.yaml')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch/nav_bringup_final.launch.py')),
        launch_arguments={'map': str(map_path.resolve())}.items(),
    )]


def generate_launch_description():
    share = Path(get_package_share_directory('final_project'))
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='navigation', choices=['navigation', 'mapping']),
        DeclareLaunchArgument('map', default_value='', description='Saved map YAML for navigation'),
        OpaqueFunction(function=start_navigation_backend, args=[share]),
        DeclareLaunchArgument(
            'rviz_config', default_value=str(nav2 / 'rviz/nav2_default_view.rviz'),
        ),
        DeclareLaunchArgument('rear_clearance_m', default_value='0.38'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share / 'launch/pcb_robot_state_publisher.launch.py'),
        )),
        Node(package='final_project', executable='odom_dynamic_tf', output='screen'),
        Node(package='final_project', executable='lidar_bridge', output='screen'),
        Node(
            package='final_project', executable='rear_guard', output='screen',
            parameters=[{'rear_clearance_m': ParameterValue(
                LaunchConfiguration('rear_clearance_m'), value_type=float,
            )}],
        ),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
        ),
    ])
