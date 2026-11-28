#!/usr/bin/env python3
"""
Synthetic Robotic Tabletop Point Cloud Generator
------------------------------------------------
Generates a realistic 3D RGB-D depth scan of a robot arm workstation
modeled with Orbbec Gemini structured light sensor characteristics:
- Range: 0.25m - 1.5m
- Surface noise: Gaussian stereo disparity noise (sigma ~ 1.5mm)
- Objects: Tabletop surface, mounting pedestal, target workpieces/blocks
"""

import os
import struct
import numpy as np

def generate_tabletop_ply(output_path: str, num_points: int = 150000):
    np.random.seed(42)
    os.makedirs(os.path.dirname(output_path), exist_ok=True)

    points = []
    colors = []

    # 1. Main Table Surface (0.8m x 0.6m, Z = 0.0)
    n_table = int(num_points * 0.70)
    tx = np.random.uniform(-0.40, 0.40, n_table)
    ty = np.random.uniform(-0.15, 0.45, n_table)
    tz = np.random.normal(0.0, 0.0015, n_table) # 1.5mm sensor noise
    
    # Wood / workbench matte color (light brown/tan)
    t_colors = np.zeros((n_table, 3), dtype=np.uint8)
    t_colors[:, 0] = np.clip(185 + np.random.randint(-10, 10, n_table), 0, 255)
    t_colors[:, 1] = np.clip(155 + np.random.randint(-10, 10, n_table), 0, 255)
    t_colors[:, 2] = np.clip(120 + np.random.randint(-10, 10, n_table), 0, 255)

    points.append(np.column_stack([tx, ty, tz]))
    colors.append(t_colors)

    # 2. Robot Mounting Pedestal (Circular / square base at 0, 0)
    n_base = int(num_points * 0.10)
    bx = np.random.uniform(-0.08, 0.08, n_base)
    by = np.random.uniform(-0.08, 0.08, n_base)
    bz = np.random.uniform(0.0, 0.02, n_base)
    b_colors = np.full((n_base, 3), [40, 40, 45], dtype=np.uint8) # Dark metallic
    points.append(np.column_stack([bx, by, bz]))
    colors.append(b_colors)

    # 3. Workpiece / Target Object 1 (Red Target Block at reach pose X=0.18, Y=0.15)
    n_obj1 = int(num_points * 0.10)
    o1_x = np.random.uniform(0.15, 0.21, n_obj1)
    o1_y = np.random.uniform(0.12, 0.18, n_obj1)
    o1_z = np.random.uniform(0.0, 0.05, n_obj1)
    o1_colors = np.full((n_obj1, 3), [210, 35, 35], dtype=np.uint8) # Bright red
    points.append(np.column_stack([o1_x, o1_y, o1_z]))
    colors.append(o1_colors)

    # 4. Workpiece / Target Object 2 (Blue Target Cylinder at X=-0.16, Y=0.20)
    n_obj2 = int(num_points * 0.10)
    o2_r = np.random.uniform(0, 0.03, n_obj2)
    o2_theta = np.random.uniform(0, 2 * np.pi, n_obj2)
    o2_x = -0.16 + o2_r * np.cos(o2_theta)
    o2_y = 0.20 + o2_r * np.sin(o2_theta)
    o2_z = np.random.uniform(0.0, 0.06, n_obj2)
    o2_colors = np.full((n_obj2, 3), [35, 80, 210], dtype=np.uint8) # Blue
    points.append(np.column_stack([o2_x, o2_y, o2_z]))
    colors.append(o2_colors)

    all_pts = np.vstack(points).astype(np.float32)
    all_cols = np.vstack(colors).astype(np.uint8)

    print(f"Generating {len(all_pts)} point tabletop scan to '{output_path}'...")
    with open(output_path, 'w') as f:
        f.write("ply\n")
        f.write("format ascii 1.0\n")
        f.write("comment Orbbec Gemini Synthetic Tabletop Workspace Scan\n")
        f.write(f"element vertex {len(all_pts)}\n")
        f.write("property float x\n")
        f.write("property float y\n")
        f.write("property float z\n")
        f.write("property uchar red\n")
        f.write("property uchar green\n")
        f.write("property uchar blue\n")
        f.write("end_header\n")
        for (x, y, z), (r, g, b) in zip(all_pts, all_cols):
            f.write(f"{x:.4f} {y:.4f} {z:.4f} {r} {g} {b}\n")

    print(f"Successfully saved {len(all_pts)} points.")

if __name__ == '__main__':
    out_file = "/home/beebadoobee/academics/SOP: Madhurjya/guide/1. Depth Camera-20261111T050436Z-1-001/scans/tabletop_workspace.ply"
    generate_tabletop_ply(out_file)
