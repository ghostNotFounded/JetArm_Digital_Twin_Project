# JetArm 6-DOF Digital Twin, Reinforcement Learning & 3D Vision System

**Autonomous Robotic Manipulation, Real-Time Sub-20ms Telemetry, and Scan-to-Simulation Pipeline**  
*Academic Project: Study Oriented Project (SOP) | Prof. Madhurjya*  
*Target Platforms: Arch Linux Workstation & NVIDIA Jetson Orin Nano*

---

## 1. Project Overview

This repository provides a complete, end-to-end framework integrating:
1. **Physical Robotics:** A 6-DOF Hiwonder JetArm powered by an onboard **NVIDIA Jetson Orin Nano** and serial bus servos.
2. **3D Computer Vision:** An **Orbbec Gemini (SV1301S_U3)** active stereo structured-light depth camera streaming RGB-D point clouds over **ROS 2 Humble DDS**.
3. **Scan-to-Simulation Pipeline:** An automated pipeline that converts physical point cloud scans into watertight, game-ready 3D collision environments via **Blender Geometry Nodes**.
4. **Unity 6 Digital Twin:** A high-fidelity physics simulation using Unity's `ArticulationBody` system with zero gravity sag or oscillation.
5. **Reinforcement Learning (SAC):** A Soft Actor-Critic policy trained across 36 parallel arenas to execute static reaching and trajectory following.
6. **Sub-20ms Real-Time Telemetry (DeltaSync-6DOF):** A differential delta bridge replacing legacy 3-second delays with a 50 Hz microsecond streaming protocol.

---

## 2. Directory Structure

```
JetArm_Digital_Twin_Project/
├── README.md                          # Quickstart & Repository Overview
├── Assets/                            # Complete Unity 6 Digital Twin Project
│   ├── Scenes/                        # Unity Production Scenes
│   │   ├── SampleScene.unity          # Main Digital Twin & Telemetry Scene
│   │   └── Testing.unity              # Single-arm calibration & test bench
│   ├── TrainingArea.prefab            # JetArm 6-DOF Robot & Workspace Prefab
│   ├── Scripts/                       # C# Controllers & Bridges
│   │   ├── JetArmController.cs        # ArticulationBody Controller with On-Screen UI & Table Guard
│   │   ├── JetArmDeltaBridge.cs       # 50Hz Sub-20ms Differential Delta UDP Bridge
│   │   ├── ReachAgent.cs              # ML-Agents SAC Reinforcement Learning Agent
│   │   └── TouchRelay.cs              # Table & fingertip contact collision relay
│   ├── simulations/                   # Complete 3D Robot Meshes & URDF descriptions
│   └── ScannedEnvironment/            # Blender-reconstructed 3D meshes & materials
├── Packages/                          # Unity Package Manifest (ML-Agents, Input System, URDF)
├── ProjectSettings/                   # Unity Project Physics, Tags ("Table"), & Layers
├── bridge/                            # Telemetry & ROS 2 Middleware
│   ├── fast_jetarm_bridge.py          # Sub-20ms Differential Delta ROS 2 Bridge Daemon with Table Guard
│   ├── jetarm_servo_controller.py     # Safe Servo Controller with Hard Hardware Clamps
│   └── camera_view.rviz               # Pre-configured Zero-Click RViz2 Layout
├── vision_pipeline/                   # 3D Depth Camera & Scan-to-Unity
│   ├── capture_pointcloud.py          # Real-time ROS 2 PointCloud2 to .ply snapshot saver
│   ├── pointcloud_to_unity_mesh.py    # Headless Blender Geometry Nodes surface reconstructor
│   ├── render_studio_preview.py       # Automated 3D studio lighting & framing renderer
│   ├── create_tabletop_scan.py        # Synthetic Orbbec Gemini workspace scan generator
│   └── scans/                         # Physical & Synthetic .ply Point Clouds
│       └── real_scan.ply              # Captured 174k-point physical scan from lab
├── unity_assets/                      # Mirror of core assets, scenes & prefabs
└── models/                            # Trained RL & Kinematic Models
    ├── JetArmReach-459994.onnx        # Trained SAC Reach Model (460k steps)
    ├── jetarm_6dof.urdf               # URDF Robot Description with ArticulationBody specs
    └── config/
        └── jetarm_reach_sac.yaml      # ML-Agents SAC Training Hyperparameters
```

---

## 3. Quickstart Guide

### A. Launching the Depth Camera on the Jetson
1. Connect laptop Wi-Fi to the robot AP: `HW-26001136` (Password: `hiwonder`).
2. SSH into the Jetson:
```bash
ssh ubuntu@192.168.149.1
```
3. Launch the camera with USB 2.0 format overrides and LDP laser shut-off disabled:
```bash
bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/third_party_ros2/orbbec_ws/install/setup.bash
export ROS_DOMAIN_ID=1

ros2 launch orbbec_camera ob_camera.launch.py \
  depth_format:=Y11 \
  depth_width:=640 \
  depth_height:=400 \
  depth_fps:=30 \
  enable_ir:=false \
  enable_ldp:=false \
  depth_registration:=true \
  enable_point_cloud:=true \
  enable_colored_point_cloud:=true
```

### B. Monitoring & Capturing 3D Point Clouds on Arch Linux
1. Launch RViz2 (Wayland fix pre-applied):
```bash
QT_QPA_PLATFORM=xcb rviz2 -d bridge/camera_view.rviz
```
*(If the optical frame appears inverted, run:)*
```bash
ros2 run tf2_ros static_transform_publisher --roll 3.14159 --pitch 0 --yaw 0 --frame-id world --child-frame-id camera_depth_optical_frame
```
2. Capture a live 3D scan to file:
```bash
python3 vision_pipeline/capture_pointcloud.py /camera/depth/points vision_pipeline/scans/my_scan.ply
```

### C. Converting Scans into Unity 3D Meshes
Run the automated Blender reconstruction engine:
```bash
python3 vision_pipeline/pointcloud_to_unity_mesh.py vision_pipeline/scans/my_scan.ply unity_assets/ScannedEnvironment/MyScan/
```
This generates:
- `scanned_environment.fbx` (High-resolution visual mesh + low-poly collision mesh)
- `scanned_environment.obj`
- `scanned_environment_preview.png` (Studio-rendered preview)

### D. Running the Sub-20ms Telemetry Bridge
1. Start the fast asynchronous ROS 2 daemon on the workstation or Jetson:
```bash
python3 bridge/fast_jetarm_bridge.py
```
2. In Unity, attach `JetArmDeltaBridge.cs` to your robot arm GameObject.
3. As the arm moves in Unity, joint angle differences ($\Delta \mathbf{q} \ge 0.25^\circ$) are packed into 7-byte binary packets and executed in $< 20\,\text{ms}$ on hardware!

---

## 4. Hardware Troubleshooting Playbook

| Issue | Root Cause | Verified Solution |
|:---|:---|:---|
| **`Could not determine Jetson model`** | `Jetson.GPIO` library broken on Orin Nano | Do not use Hiwonder's `wifi.service`. Configure Wi-Fi via `nmcli` or use AP mode. |
| **`No valid point in point cloud`** | LDP safety circuit turned off the laser | Add `enable_ldp:=false` to launch command and keep targets $> 25\,\text{cm}$ away. |
| **`No matched video stream profile (Y14)`** | USB 2.0 bandwidth cannot carry raw `Y14` depth | Pass `depth_format:=Y11` and `enable_ir:=false` in the launch command. |
| **RViz2 crashes (`Invalid parentWindowHandle`)** | Wayland / GLX incompatibility | Run with `QT_QPA_PLATFORM=xcb rviz2`. |
| **RViz2 red error: `Frame [map] does not exist`** | Default frame is `map` instead of `camera_link` | Use `QT_QPA_PLATFORM=xcb rviz2 -f camera_link` or use `camera_view.rviz`. |
| **Arm takes 3-4s to update** | Hardcoded sleeps and `ros2 topic pub --once` CLI | Use `fast_jetarm_bridge.py` and `JetArmDeltaBridge.cs` (DeltaSync). |
| **Materials appear pink in Unity** | Unity Universal Render Pipeline (URP) shader mismatch | Set material shader to `Universal Render Pipeline / Lit`. |

---

## 5. Extending the Project

Refer to the complete LaTeX-compiled manual:  
**`docs/MASTER_PROJECT_MANUAL.pdf`**  
for in-depth mathematical formulations, Kinematic ArticulationBody setups, and closed-loop visual servoing guides.
