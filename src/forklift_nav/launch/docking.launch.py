"""Nav2 docking server (opennav_docking) with its lifecycle manager. Start after nav.launch.py.

ros2 launch forklift_nav docking.launch.py

Needs: sudo apt install ros-humble-opennav-docking ros-humble-opennav-docking-msgs
Bays and dock settings are in config/docking.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('forklift_nav')
    params = os.path.join(share, 'config', 'docking.yaml')

    docking_server = Node(
        package='opennav_docking',
        executable='opennav_docking',
        name='docking_server',
        parameters=[params],
        output='screen',
    )
    lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_docking',
        parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['docking_server']}],
        output='screen',
    )
    return LaunchDescription([docking_server, lifecycle])
