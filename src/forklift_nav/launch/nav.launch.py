"""Nav2 with AMCL on the prebuilt warehouse map. Start sim.launch.py first.

ros2 launch forklift_nav nav.launch.py                      # AWS small warehouse map (default)
ros2 launch forklift_nav nav.launch.py world:=warehouse     # map of the generated rack world
ros2 launch forklift_nav nav.launch.py map:=/path/to/other_map.yaml rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# world:=<key>  ->  prebuilt map in maps/ (same keys as sim.launch.py)
MAPS = {
    'small_warehouse': 'warehouse_map.yaml',
    'warehouse': 'warehouse.yaml',
}


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory('forklift_nav')
    nav2_share = get_package_share_directory('nav2_bringup')

    world = LaunchConfiguration('world').perform(context)
    if world not in MAPS:
        raise RuntimeError(f"world:='{world}' is not one of {sorted(MAPS)}")
    # map:= overrides the map that belongs to the world
    map_file = LaunchConfiguration('map').perform(context) or os.path.join(share, 'maps', MAPS[world])
    if not os.path.isfile(map_file):
        raise RuntimeError(f'map file not found: {map_file}')

    scan_filter = Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        parameters=[os.path.join(share, 'config', 'scan_filter.yaml')],
        output='screen',
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_file,
            'params_file': os.path.join(share, 'config', 'nav2_params.yaml'),
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_composition': 'False',
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(nav2_share, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return [scan_filter, nav2, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='small_warehouse',
                              description='small_warehouse (AWS) or warehouse (generated racks)'),
        DeclareLaunchArgument('map', default_value='',
                              description='map yaml; empty uses the map that belongs to world'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
