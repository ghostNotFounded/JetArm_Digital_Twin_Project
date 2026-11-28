#!/usr/bin/env python3
"""
JetArm 6-DOF ROS 2 Bus Servo Controller & Translator
----------------------------------------------------
Translates joint angles or pulse commands into smooth, rate-limited
ROS 2 BusServo messages (`ros_robot_controller_msgs/msg/ServosPosition`)
targeted at `/ros_robot_controller/bus_servo/set_position`.

Features:
1. Strict Hard Physical Limits: Clamps servo pulses and angles to prevent hardware damage.
2. Smooth 1.0s Duration & Rate Limiting: Enforces minimum 1.0s interval between updates.
3. Native rclpy Publisher + CLI fallback (`ros2 topic pub`).
4. Unity Bridge Mode: Listens for joint updates from Unity via UDP socket (port 9090).
5. CLI & Interactive Shell: Easily command single joints, all joints, or presets.
"""

import sys
import os
import time
import json
import socket
import argparse
import subprocess
from typing import List, Dict, Tuple, Optional

# ==============================================================================
# HARD PHYSICAL SAFETY SPECIFICATIONS
# ==============================================================================
# Hiwonder Bus Servos operate from 0 to 1000 pulse units (~0° to 240°).
# Center (0°) is 500. Scale is 1000 / 240 ≈ 4.1667 pulses per degree.
# Hard limits enforce physical boundaries so joints cannot crash into the chassis,
# hyper-extend, or burn out motors under stall.
SERVO_SAFETY_CONFIG = {
    1: {
        "name": "Base Yaw (Joint 1)",
        "center_pulse": 500,
        "min_pulse": 100,    # ~ -96°
        "max_pulse": 900,    # ~ +96°
        "min_deg": -96.0,
        "max_deg": 96.0,
        "invert": False,
    },
    2: {
        "name": "Shoulder Pitch (Joint 2)",
        "center_pulse": 500,
        "min_pulse": 150,    # ~ -84°
        "max_pulse": 850,    # ~ +84° (prevents crashing backward into base)
        "min_deg": -84.0,
        "max_deg": 84.0,
        "invert": False,
    },
    3: {
        "name": "Elbow Pitch (Joint 3)",
        "center_pulse": 500,
        "min_pulse": 150,    # ~ -84°
        "max_pulse": 850,    # ~ +84°
        "min_deg": -84.0,
        "max_deg": 84.0,
        "invert": False,
    },
    4: {
        "name": "Wrist Pitch (Joint 4)",
        "center_pulse": 500,
        "min_pulse": 150,    # ~ -84°
        "max_pulse": 850,    # ~ +84°
        "min_deg": -84.0,
        "max_deg": 84.0,
        "invert": False,
    },
    5: {
        "name": "Wrist Roll (Joint 5)",
        "center_pulse": 500,
        "min_pulse": 100,    # ~ -96°
        "max_pulse": 900,    # ~ +96°
        "min_deg": -96.0,
        "max_deg": 96.0,
        "invert": False,
    },
    10: {
        "name": "Gripper",
        "center_pulse": 500,
        "min_pulse": 180,    # Closed limit (prevents stall current)
        "max_pulse": 750,    # Open limit (prevents linkage mechanical jam)
        "min_deg": -40.0,
        "max_deg": 50.0,
        "invert": False,
    },
}

DEFAULT_DURATION = 1.0  # seconds
TOPIC_NAME = "/ros_robot_controller/bus_servo/set_position"
MSG_TYPE = "ros_robot_controller_msgs/msg/ServosPosition"

# Predefined safe poses (angles in degrees: [J1, J2, J3, J4, J5, Gripper])
PRESET_POSES = {
    "home":  {"angles": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "description": "Upright neutral zero position"},
    "ready": {"angles": [0.0, 25.0, -45.0, 20.0, 0.0, 0.0], "description": "Standby ready pose"},
    "reach": {"angles": [0.0, 40.0, -60.0, 20.0, 0.0, 25.0], "description": "Forward reach with open gripper"},
    "rest":  {"angles": [0.0, -60.0, 70.0, -10.0, 0.0, -30.0], "description": "Folded resting pose"},
}


class JetArmServoController:
    def __init__(self, use_ros2_node: bool = True):
        self.last_send_time = 0.0
        self.min_interval = DEFAULT_DURATION  # 1.0s rate limiting
        self.ros_node = None
        self.ros_publisher = None
        self.use_ros2_node = use_ros2_node

        if self.use_ros2_node:
            self._try_init_rclpy()

    def _try_init_rclpy(self):
        """Attempts to initialize native rclpy node for zero-overhead publishing."""
        try:
            import rclpy
            from rclpy.node import Node
            from ros_robot_controller_msgs.msg import ServosPosition

            if not rclpy.ok():
                rclpy.init(args=None)

            self.ros_node = Node("jetarm_servo_controller")
            self.ros_publisher = self.ros_node.create_publisher(ServosPosition, TOPIC_NAME, 10)
            print("[\033[92mROS 2\033[0m] Initialized native rclpy publisher on topic:", TOPIC_NAME)
        except Exception as e:
            print(f"[\033[93mNOTICE\033[0m] Native rclpy not loaded ({e}). Falling back to 'ros2 topic pub' CLI.")
            self.ros_node = None
            self.ros_publisher = None

    @staticmethod
    def angle_to_pulse(servo_id: int, angle_deg: float) -> int:
        """Converts joint angle (degrees) to servo pulse (0-1000) with safety clamping."""
        cfg = SERVO_SAFETY_CONFIG.get(servo_id, {
            "center_pulse": 500, "min_pulse": 100, "max_pulse": 900, "invert": False
        })

        # Apply inversion if needed
        eff_deg = -angle_deg if cfg["invert"] else angle_deg
        raw_pulse = cfg["center_pulse"] + round(eff_deg * (1000.0 / 240.0))

        # Clamp strictly to hard physical limits
        clamped_pulse = max(cfg["min_pulse"], min(cfg["max_pulse"], raw_pulse))
        if clamped_pulse != raw_pulse:
            print(f"  \033[93m[HARD LIMIT TRIGGERED]\033[0m Servo {servo_id} ({cfg['name']}): "
                  f"Requested angle {angle_deg:.1f}° -> pulse {raw_pulse} clamped to safe limit {clamped_pulse} "
                  f"[{cfg['min_pulse']}..{cfg['max_pulse']}]")

        return int(clamped_pulse)

    @staticmethod
    def clamp_pulse(servo_id: int, raw_pulse: int) -> int:
        """Clamps a raw pulse directly to the servo's hard physical limits."""
        cfg = SERVO_SAFETY_CONFIG.get(servo_id, {"min_pulse": 100, "max_pulse": 900, "name": f"ID {servo_id}"})
        clamped = max(cfg["min_pulse"], min(cfg["max_pulse"], raw_pulse))
        if clamped != raw_pulse:
            print(f"  \033[93m[HARD LIMIT TRIGGERED]\033[0m Servo {servo_id} ({cfg['name']}): "
                  f"Pulse {raw_pulse} clamped to safe limit {clamped} [{cfg['min_pulse']}..{cfg['max_pulse']}]")
        return int(clamped)

    def enforce_rate_limit(self, duration: float):
        """Ensures at least `duration` seconds have elapsed since the last transmission."""
        now = time.time()
        elapsed = now - self.last_send_time
        needed = duration
        if elapsed < needed:
            sleep_time = needed - elapsed
            # Smooth wait
            time.sleep(sleep_time)
        self.last_send_time = time.time()

    def build_pub_command(self, servo_positions: List[Dict[str, int]], duration: float = DEFAULT_DURATION) -> str:
        """
        Builds the exact `ros2 topic pub --once` shell command string.
        Format:
        ros2 topic pub --once /ros_robot_controller/bus_servo/set_position \
          ros_robot_controller_msgs/msg/ServosPosition \
          '{"duration": 1.0, "position":[{"id":1,"position":100}]}'
        """
        # Ensure all positions are safely clamped
        clamped_positions = []
        for item in servo_positions:
            s_id = item["id"]
            pos = self.clamp_pulse(s_id, item["position"])
            clamped_positions.append({"id": s_id, "position": pos})

        payload = {
            "duration": float(duration),
            "position": clamped_positions
        }
        json_payload = json.dumps(payload, separators=(',', ':'))
        cmd = f"ros2 topic pub --once {TOPIC_NAME} {MSG_TYPE} '{json_payload}'"
        return cmd

    def send_positions(self, servo_positions: List[Dict[str, int]], duration: float = DEFAULT_DURATION, print_cmd: bool = True) -> bool:
        """
        Sends the servo target positions, enforcing hard limits and the 1.0s pacing interval.
        Uses native rclpy if available, or subprocess `ros2 topic pub`.
        """
        # 1. Enforce smooth 1.0s pacing
        self.enforce_rate_limit(duration)

        # 2. Clamp all positions
        clamped_positions = []
        for item in servo_positions:
            s_id = item["id"]
            pos = self.clamp_pulse(s_id, item["position"])
            clamped_positions.append({"id": s_id, "position": pos})

        # 3. Print command or status
        cmd_str = self.build_pub_command(clamped_positions, duration)
        if print_cmd:
            print(f"\n[\033[96mCOMMAND\033[0m] Duration: {duration:.1f}s | Target Servos: {len(clamped_positions)}")
            print(f"\033[92m{cmd_str}\033[0m\n")

        # 4. Publish via native rclpy if available
        if self.ros_publisher is not None:
            try:
                import rclpy
                from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition

                # Wait for at least 1 matching subscriber (up to 3.0s, matching ros2 topic pub)
                if self.ros_publisher.get_subscription_count() == 0:
                    print("[\033[93mROS 2\033[0m] Waiting for subscriber on topic (up to 3.0s)...")
                    t_start = time.time()
                    while self.ros_publisher.get_subscription_count() == 0 and (time.time() - t_start < 3.0):
                        rclpy.spin_once(self.ros_node, timeout_sec=0.1)

                sub_count = self.ros_publisher.get_subscription_count()
                if sub_count == 0:
                    print(f"[\033[91mWARNING\033[0m] 0 subscribers found on '{TOPIC_NAME}'! Message may be lost. Check if robot node is running.")
                else:
                    print(f"[\033[92mROS 2\033[0m] Connected to {sub_count} matching subscriber(s).")

                msg = ServosPosition()
                msg.duration = float(duration)
                msg.position = [ServoPosition(id=p["id"], position=p["position"]) for p in clamped_positions]
                self.ros_publisher.publish(msg)

                # Spin to ensure DDS flushes the packet over the network before the process terminates
                t_flush = time.time() + 0.6
                while time.time() < t_flush:
                    rclpy.spin_once(self.ros_node, timeout_sec=0.05)

                print("[\033[92mSENT via rclpy\033[0m] Published packet delivered to DDS queue.")
                return True
            except Exception as e:
                print(f"[\033[91mERROR\033[0m] rclpy publish failed: {e}. Attempting CLI fallback...")

        # 5. CLI execution fallback
        try:
            # Source ROS 2 setup if not already in environment
            setup_cmd = (
                "source /opt/ros/humble/setup.bash 2>/dev/null && "
                "source /home/beebadoobee/ros2_ws/install/setup.bash 2>/dev/null && "
                f"{cmd_str}"
            )
            res = subprocess.run(["bash", "-c", setup_cmd], capture_output=True, text=True, timeout=5)
            if res.returncode == 0:
                print("[\033[92mSENT via CLI\033[0m] Executed 'ros2 topic pub --once' successfully.")
                return True
            else:
                print(f"[\033[91mCLI OUTPUT\033[0m] {res.stderr.strip() or res.stdout.strip()}")
                return False
        except Exception as e:
            print(f"[\033[91mEXECUTION ERROR\033[0m] Could not run command: {e}")
            return False

    def send_angles(self, angles: List[float], duration: float = DEFAULT_DURATION, print_cmd: bool = True) -> bool:
        """
        Translates an array of joint angles in degrees [J1, J2, J3, J4, J5, Gripper]
        into servo pulses and publishes them.
        """
        servo_ids = [1, 2, 3, 4, 5]
        if len(angles) >= 6:
            servo_ids.append(10)  # Gripper ID 10

        servo_positions = []
        for s_id, deg in zip(servo_ids, angles):
            pulse = self.angle_to_pulse(s_id, deg)
            servo_positions.append({"id": s_id, "position": pulse})

        return self.send_positions(servo_positions, duration=duration, print_cmd=print_cmd)

    def run_unity_bridge(self, port: int = 9090):
        """
        Runs a lightweight UDP server listening for pose updates from Unity.
        Receives JSON packets:
          {"duration": 1.0, "angles": [0, 25, -45, 20, 0, 0]}
        or
          {"duration": 1.0, "position": [{"id": 1, "position": 500}, ...]}
        Automatically paces updates to every 1.0s and clamps hard limits.
        """
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("0.0.0.0", port))
        print(f"\n==================================================================")
        print(f"🤖 JetArm Unity-to-ROS2 Bridge Listening on UDP port {port}")
        print(f"   Rate-limit: Every {self.min_interval:.1f}s | Hard limits: ACTIVE")
        print(f"==================================================================\n")

        try:
            while True:
                data, addr = sock.recvfrom(4096)
                try:
                    payload = json.loads(data.decode("utf-8"))
                    duration = float(payload.get("duration", DEFAULT_DURATION))

                    if "angles" in payload:
                        angles = payload["angles"]
                        print(f"[\033[94mUDP RECV\033[0m from {addr}] Joint Angles: {angles}")
                        self.send_angles(angles, duration=duration)
                    elif "position" in payload:
                        positions = payload["position"]
                        print(f"[\033[94mUDP RECV\033[0m from {addr}] Servo Positions: {positions}")
                        self.send_positions(positions, duration=duration)
                except Exception as ex:
                    print(f"[\033[91mBRIDGE PARSE ERROR\033[0m] {ex}")
        except KeyboardInterrupt:
            print("\nBridge terminated by user.")
        finally:
            sock.close()


def print_safety_limits_table():
    print("\n+-------------------------------------------------------------------------+")
    print("|                   JETARM HARD PHYSICAL SAFETY LIMITS                    |")
    print("+----+-------------------------+--------------+--------------+-------------+")
    print("| ID | Servo Joint             | Pulse Min    | Pulse Max    | Angle Range |")
    print("+----+-------------------------+--------------+--------------+-------------+")
    for s_id, cfg in SERVO_SAFETY_CONFIG.items():
        print(f"| {s_id:2d} | {cfg['name']:23s} | {cfg['min_pulse']:12d} | {cfg['max_pulse']:12d} | {cfg['min_deg']:5.1f}°..{cfg['max_deg']:4.1f}° |")
    print("+----+-------------------------+--------------+--------------+-------------+\n")


def main():
    parser = argparse.ArgumentParser(
        description="JetArm 6-DOF ROS 2 Bus Servo Translator & Safe Motion Controller",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  1. Single Servo Pulse with Safety Clamping & 1.0s Duration:
     python3 jetarm_servo_controller.py --servo 1 100 --duration 1.0

  2. Command All Joints by Degree Angles:
     python3 jetarm_servo_controller.py --angles 0 25 -45 20 0 0

  3. Send a Predefined Pose Preset:
     python3 jetarm_servo_controller.py --preset ready
     python3 jetarm_servo_controller.py --preset reach

  4. Only Print the 'ros2 topic pub' Command Without Executing:
     python3 jetarm_servo_controller.py --servo 1 100 --print-only

  5. Start Unity UDP Bridge (Smooth 1.0s updates from Unity):
     python3 jetarm_servo_controller.py --bridge --port 9090

  6. View Hard Safety Limits Table:
     python3 jetarm_servo_controller.py --limits
        """
    )

    parser.add_argument("--servo", nargs=2, type=int, metavar=("ID", "PULSE"), help="Command single servo ID and pulse value (e.g. --servo 1 100)")
    parser.add_argument("--angles", nargs="+", type=float, metavar="DEG", help="Joint angles in degrees: J1 J2 J3 J4 J5 [Gripper]")
    parser.add_argument("--preset", choices=list(PRESET_POSES.keys()), help=f"Predefined pose preset: {list(PRESET_POSES.keys())}")
    parser.add_argument("--duration", type=float, default=DEFAULT_DURATION, help="Movement duration in seconds (default: 1.0)")
    parser.add_argument("--print-only", action="store_true", help="Print the exact 'ros2 topic pub' command without executing")
    parser.add_argument("--bridge", action="store_true", help="Start background UDP socket bridge for Unity real-time control")
    parser.add_argument("--port", type=int, default=9090, help="UDP bridge port (default: 9090)")
    parser.add_argument("--limits", action="store_true", help="Display the hard physical limits table")
    parser.add_argument("--interactive", action="store_true", help="Start interactive posing shell")

    args = parser.parse_args()

    if args.limits:
        print_safety_limits_table()
        return

    controller = JetArmServoController(use_ros2_node=(not args.print_only))

    if args.bridge:
        controller.run_unity_bridge(port=args.port)
        return

    if args.servo:
        s_id, pulse = args.servo
        if args.print_only:
            cmd = controller.build_pub_command([{"id": s_id, "position": pulse}], duration=args.duration)
            print(f"\n\033[92m{cmd}\033[0m\n")
        else:
            controller.send_positions([{"id": s_id, "position": pulse}], duration=args.duration)
        return

    if args.angles:
        if args.print_only:
            positions = []
            s_ids = [1, 2, 3, 4, 5]
            if len(args.angles) >= 6:
                s_ids.append(10)
            for s_id, deg in zip(s_ids, args.angles):
                positions.append({"id": s_id, "position": controller.angle_to_pulse(s_id, deg)})
            cmd = controller.build_pub_command(positions, duration=args.duration)
            print(f"\n\033[92m{cmd}\033[0m\n")
        else:
            controller.send_angles(args.angles, duration=args.duration)
        return

    if args.preset:
        preset = PRESET_POSES[args.preset]
        print(f"[\033[94mPRESET\033[0m] Applying '{args.preset.upper()}' ({preset['description']}): {preset['angles']}")
        if args.print_only:
            positions = []
            for s_id, deg in zip([1, 2, 3, 4, 5, 10], preset["angles"]):
                positions.append({"id": s_id, "position": controller.angle_to_pulse(s_id, deg)})
            cmd = controller.build_pub_command(positions, duration=args.duration)
            print(f"\n\033[92m{cmd}\033[0m\n")
        else:
            controller.send_angles(preset["angles"], duration=args.duration)
        return

    if args.interactive:
        print_safety_limits_table()
        print("Enter joint angles (e.g. '0 25 -45 20 0 0'), servo command ('servo 1 500'), preset ('ready', 'home'), or 'quit':")
        while True:
            try:
                line = input("jetarm> ").strip()
                if not line or line in ["exit", "quit", "q"]:
                    break
                parts = line.split()
                if parts[0] == "servo" and len(parts) >= 3:
                    controller.send_positions([{"id": int(parts[1]), "position": int(parts[2])}], duration=args.duration)
                elif parts[0] in PRESET_POSES:
                    controller.send_angles(PRESET_POSES[parts[0]]["angles"], duration=args.duration)
                else:
                    angles = [float(p) for p in parts]
                    controller.send_angles(angles, duration=args.duration)
            except (ValueError, IndexError) as err:
                print(f"Invalid input: {err}")
            except KeyboardInterrupt:
                break
        return

    # Default action if no args provided: show help and print single servo test command
    parser.print_help()
    print("\n--- Example Output for: id=1, position=100 (Safe Clamping Applied) ---")
    cmd = controller.build_pub_command([{"id": 1, "position": 100}], duration=1.0)
    print(f"\033[92m{cmd}\033[0m\n")


if __name__ == "__main__":
    main()
