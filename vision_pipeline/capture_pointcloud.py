#!/usr/bin/env python3
"""
Orbbec Gemini Depth Camera Point Cloud Saver
---------------------------------------------
Subscribes to ROS 2 PointCloud2 topic (/camera/depth/points)
and exports clean, colorized .ply files for Blender & Unity.
"""

import sys
import struct
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2


class PointCloudSaver(Node):
    def __init__(self, topic: str = "/camera/depth/points", output_file: str = "workspace_scan.ply"):
        super().__init__('pointcloud_saver')
        self.output_file = output_file
        self.subscription = self.create_subscription(
            PointCloud2,
            topic,
            self.listener_callback,
            10
        )
        self.get_logger().info(f"Listening for PointCloud2 on '{topic}'...")
        self.get_logger().info(f"Output will be saved to '{output_file}' on first valid frame.")

    def listener_callback(self, msg: PointCloud2):
        self.get_logger().info(f"Received point cloud: {msg.width}x{msg.height} points. Processing...")
        
        # Read points: x, y, z, and rgb if present
        field_names = [f.name for f in msg.fields]
        has_rgb = 'rgb' in field_names

        points_list = []
        colors_list = []

        for p in pc2.read_points(msg, skip_nans=True):
            x, y, z = float(p[0]), float(p[1]), float(p[2])
            # Filter zero or invalid distance
            if abs(x) < 1e-4 and abs(y) < 1e-4 and abs(z) < 1e-4:
                continue
            points_list.append((x, y, z))

            if has_rgb:
                # RGB is packed as a 32-bit float or uint32
                raw_rgb = p[field_names.index('rgb')]
                s = struct.pack('f', float(raw_rgb))
                i = struct.unpack('I', s)[0]
                r = (i >> 16) & 0xFF
                g = (i >> 8) & 0xFF
                b = i & 0xFF
                colors_list.append((r, g, b))
            else:
                colors_list.append((200, 200, 200))

        if not points_list:
            self.get_logger().warn("No valid points found in frame. Waiting for next...")
            return

        # Write to ASCII PLY
        self.get_logger().info(f"Writing {len(points_list)} points to '{self.output_file}'...")
        with open(self.output_file, 'w') as f:
            f.write("ply\n")
            f.write("format ascii 1.0\n")
            f.write(f"element vertex {len(points_list)}\n")
            f.write("property float x\n")
            f.write("property float y\n")
            f.write("property float z\n")
            f.write("property uchar red\n")
            f.write("property uchar green\n")
            f.write("property uchar blue\n")
            f.write("end_header\n")
            for (x, y, z), (r, g, b) in zip(points_list, colors_list):
                f.write(f"{x:.4f} {y:.4f} {z:.4f} {r} {g} {b}\n")

        self.get_logger().info(f"Successfully saved scan to '{self.output_file}'!")
        rclpy.shutdown()
        import os
        os._exit(0)


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else "/camera/depth/points"
    out = sys.argv[2] if len(sys.argv) > 2 else "workspace_scan.ply"
    rclpy.init()
    node = PointCloudSaver(topic=topic, output_file=out)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass


if __name__ == '__main__':
    main()
