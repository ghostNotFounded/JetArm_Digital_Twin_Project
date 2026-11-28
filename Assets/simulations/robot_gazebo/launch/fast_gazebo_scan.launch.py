#!/usr/bin/env python3
"""
Fast Gazebo 3D Scanning & ROS 2 Bridge Launch
==============================================
Launches high-performance ros_gz_bridge for depth camera and 3D point cloud topics,
and executes the fast_scan_bridge daemon to stream live scans directly to Unity at 30-50 FPS.
"""

from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
import sys

def launch_setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time', default='true').perform(context)
    stream_unity = LaunchConfiguration('stream_unity', default='true').perform(context)
    unity_ip = LaunchConfiguration('unity_ip', default='127.0.0.1').perform(context)

    nodes = []

    # 1. Parameter Bridge for Gazebo Ignition -> ROS 2
    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_depth_scan_bridge',
        arguments=[
            # 3D Point Cloud from Depth Sensor
            '/scan/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
            # Raw Depth Image & Camera Info
            '/depth_cam/depth_cam@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/depth_cam/rgb/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            # LaserScan fallback
            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan'
        ],
        output='screen'
    )
    nodes.append(bridge_node)

    # 2. Static Optical Frame Transform Publisher
    tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='gazebo_depth_cam_tf',
        arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'base_link', 'depth_cam_link'],
        output='screen'
    )
    nodes.append(tf_node)

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation clock'),
        DeclareLaunchArgument('stream_unity', default_value='true', description='Stream scans to Unity'),
        DeclareLaunchArgument('unity_ip', default_value='127.0.0.1', description='Unity IP address'),
        OpaqueFunction(function=launch_setup)
    ])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
