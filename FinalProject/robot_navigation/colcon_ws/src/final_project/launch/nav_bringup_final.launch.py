from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import ReplaceString


def generate_launch_description():
    share = Path(get_package_share_directory('final_project'))
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    params = ReplaceString(
        source_file=str(share / 'config/nav2_params.yaml'),
        replacements={'<final_project_share>': str(share)},
    )
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Path to the saved map YAML'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / 'launch/bringup_launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': params,
                'autostart': 'true',
                'use_sim_time': 'false',
            }.items(),
        ),
    ])
