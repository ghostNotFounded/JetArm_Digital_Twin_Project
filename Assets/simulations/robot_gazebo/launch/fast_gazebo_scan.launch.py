#!/usr/bin/env python3
"""
Fast Gazebo 3D Scanning & ROS 2 Bridge Launch
==============================================
Bridges the simulated depth camera's point cloud into ROS 2 and starts
fast_scan_bridge.py to stream it to Unity. Run it next to worlds.launch.py,
which starts Gazebo, robot_state_publisher and the image/camera_info bridge.
"""

import os
import sys

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

POINTS_TOPIC = '/depth_cam/points'


def find_bridge_script():
    """Locate fast_scan_bridge.py in the install space or the checkout, '' if absent."""
    try:
        installed = os.path.join(get_package_prefix('robot_gazebo'), 'lib', 'robot_gazebo', 'fast_scan_bridge.py')
        if os.path.isfile(installed):
            return installed
    except PackageNotFoundError:
        pass

    relative = os.path.join('vision_pipeline', 'fast_scan_bridge.py')
    directory = os.path.dirname(os.path.realpath(__file__))
    while True:
        candidate = os.path.join(directory, relative)
        if os.path.isfile(candidate):
            return candidate
        parent = os.path.dirname(directory)
        if parent == directory:
            return ''
        directory = parent


def launch_setup(context):
    stream_unity = LaunchConfiguration('stream_unity').perform(context).lower() in ('true', '1')
    unity_ip = LaunchConfiguration('unity_ip').perform(context)
    bridge_script = LaunchConfiguration('bridge_script').perform(context)

    nodes = [
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_depth_scan_bridge',
            arguments=[
                POINTS_TOPIC + '@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
            ],
            output='screen'
        )
    ]

    if stream_unity:
        if not os.path.isfile(bridge_script):
            raise RuntimeError(
                "fast_scan_bridge.py not found (looked for '%s'). Pass "
                "bridge_script:=/path/to/vision_pipeline/fast_scan_bridge.py "
                "or stream_unity:=false." % bridge_script)
        nodes.append(ExecuteProcess(
            cmd=[sys.executable, '-u', bridge_script,
                 '--ip', unity_ip, '--topic', POINTS_TOPIC, '--require-ros'],
            output='screen'
        ))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('stream_unity', default_value='true', description='Stream scans to Unity'),
        DeclareLaunchArgument('unity_ip', default_value='127.0.0.1', description='Unity IP address'),
        DeclareLaunchArgument('bridge_script', default_value=find_bridge_script(),
                              description='Path to vision_pipeline/fast_scan_bridge.py'),
        OpaqueFunction(function=launch_setup)
    ])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
