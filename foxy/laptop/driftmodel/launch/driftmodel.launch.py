import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    share = get_package_share_directory('driftmodel')
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        Node(package='driftmodel', executable='pose_flag.py',
             name='pose_flag', output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share, 'demo.rviz')],
             condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ])
