import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
def generate_launch_description():
    nav2 = FindPackageShare('nav2_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(ROOT, 'maps', 'warehouse.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav2, 'launch', 'bringup_launch.py'])),
            launch_arguments={'map': LaunchConfiguration('map'), 'slam': 'False',
                              'use_sim_time': 'true',
                              'params_file': os.path.join(ROOT, 'config', 'nav2_params.yaml')}.items()),
    ])
