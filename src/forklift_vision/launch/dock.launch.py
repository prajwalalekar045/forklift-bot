"""Marker detector and docking node. Start sim.launch.py first.

ros2 launch forklift_vision dock.launch.py
ros2 launch forklift_vision dock.launch.py angular_sign:=-1.0 fork_time:=5.0
ros2 topic pub --once /dock/command std_msgs/msg/String "{data: pick}"
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    angular_sign = DeclareLaunchArgument('angular_sign', default_value='1.0')
    fork_time = DeclareLaunchArgument('fork_time', default_value='3.0')
    dock_distance = DeclareLaunchArgument('dock_distance', default_value='0.875')

    return LaunchDescription([
        angular_sign, fork_time, dock_distance,
        Node(
            package='forklift_vision',
            executable='aruco_detector',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='forklift_vision',
            executable='docking',
            parameters=[{
                'use_sim_time': True,
                'angular_sign': ParameterValue(LaunchConfiguration('angular_sign'), value_type=float),
                'fork_time': ParameterValue(LaunchConfiguration('fork_time'), value_type=float),
                'dock_distance': ParameterValue(LaunchConfiguration('dock_distance'), value_type=float),
            }],
            output='screen',
        ),
    ])
