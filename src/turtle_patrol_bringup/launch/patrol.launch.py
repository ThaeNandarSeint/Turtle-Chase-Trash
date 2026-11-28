"""Start the whole turtle_patrol system.

    ros2 launch turtle_patrol_bringup patrol.launch.py
    ros2 launch turtle_patrol_bringup patrol.launch.py shape:=star chase_enabled:=false

A launch file is a Python script that returns a LaunchDescription: a list
of "actions" (start this node, declare this argument, ...) that `ros2 launch`
then carries out.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_nodes(context):
    """Build the node list once the launch arguments have values.

    An OpaqueFunction lets us read the arguments as plain strings. That way
    we only override a YAML value when the user actually passed the argument,
    so patrol_params.yaml stays the single source of defaults.
    """
    params_file = os.path.join(
        get_package_share_directory('turtle_patrol_bringup'),
        'config', 'patrol_params.yaml')

    overrides = {}
    shape = LaunchConfiguration('shape').perform(context)
    if shape:
        overrides['shape'] = shape
    chase = LaunchConfiguration('chase_enabled').perform(context)
    if chase:
        overrides['chase_enabled'] = chase.lower() in ('true', '1', 'yes')

    return [
        Node(package='turtlesim', executable='turtlesim_node', name='turtlesim'),
        Node(
            package='turtle_patrol',
            executable='trash_spawner',
            name='trash_spawner',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='turtle_patrol',
            executable='patrol_controller',
            name='patrol_controller',
            # Later entries win: YAML first, then any command-line overrides.
            parameters=[params_file, overrides],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'shape', default_value='',
            description='Patrol shape: square, triangle, circle or star '
                        '(empty = use patrol_params.yaml)'),
        DeclareLaunchArgument(
            'chase_enabled', default_value='',
            description='true/false: chase trash (empty = use patrol_params.yaml)'),
        OpaqueFunction(function=launch_nodes),
    ])
