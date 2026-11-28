#!/usr/bin/env python3
"""
Fast JetArm Real-Time Telemetry Bridge Daemon (Sub-50ms / 20ms Target)
---------------------------------------------------------------------
Eliminates all blocking sleeps, discovery delays, and subprocess calls:
1. Persistent asynchronous rclpy publisher running in a background thread.
2. Dynamic time-optimal duration scaling: tau = max(0.02s, |delta_q| / 150 deg/s).
3. Differential Delta decoding with shadow state tracking.
4. Non-blocking UDP receiver on port 9090 supporting multi-arm array routing.
"""

import sys
import time
import json
import math
import socket
import struct
import threading
from typing import List, Dict, Tuple

# Hard Physical Safety Limits (Pulses 0-1000)
SERVO_SAFETY_CONFIG = {
    1: {"name": "Base Yaw (J1)",      "center": 500, "min": 100, "max": 900, "invert": False},
    2: {"name": "Shoulder Pitch (J2)","center": 500, "min": 150, "max": 850, "invert": False},
    3: {"name": "Elbow Pitch (J3)",   "center": 500, "min": 150, "max": 850, "invert": False},
    4: {"name": "Wrist Pitch (J4)",   "center": 500, "min": 150, "max": 850, "invert": False},
    5: {"name": "Wrist Roll (J5)",    "center": 500, "min": 100, "max": 900, "invert": False},
    10: {"name": "Gripper",           "center": 500, "min": 180, "max": 750, "invert": False},
}

# Standard Safe Home / Ready Pose Pulses (corresponds to {0°, 35°, -55°, -35°, 0°})
HOME_POSE_PULSES = [(1, 500), (2, 646), (3, 271), (4, 354), (5, 500), (10, 500)]

# Tabletop Forward Kinematics Safety Bounds (Meters)
L1_BASE_HEIGHT = 0.125
L2_SHOULDER = 0.115
L3_ELBOW = 0.095
L4_WRIST_TIP = 0.120
MIN_TABLE_CLEARANCE = 0.012  # 12 mm minimum safety clearance above tabletop plane

TOPIC_NAME = "/ros_robot_controller/bus_servo/set_position"
MAX_SAFE_VELOCITY = 150.0  # degrees / second
MIN_DURATION = 0.020       # 20ms hardware PWM floor
PULSES_PER_DEGREE = 1000.0 / 240.0  # 4.1667 pulses/deg


class FastJetArmBridge:
    def __init__(self, port: int = 9090):
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
        self.sock.bind(("0.0.0.0", port))
        self.sock.setblocking(False)

        # Shadow State: tracks the current physical pulse position for each servo ID
        self.shadow_state: Dict[int, int] = {
            1: 500, 2: 500, 3: 500, 4: 500, 5: 500, 10: 500
        }

        # Multi-arm shadow registry: robot_id -> {servo_id: pulse}
        self.multi_arm_shadow: Dict[int, Dict[int, int]] = {}

        self.last_send_time = 0.0
        self.current_duration = MIN_DURATION

        # Native ROS 2 rclpy Setup
        self.has_rclpy = False
        self.ros_node = None
        self.ros_publisher = None
        self._init_ros2_async()

    def _init_ros2_async(self):
        """Initializes native rclpy in a dedicated background worker thread."""
        try:
            import rclpy
            from rclpy.node import Node
            from ros_robot_controller_msgs.msg import ServosPosition

            if not rclpy.ok():
                rclpy.init(args=None)

            self.ros_node = Node("fast_jetarm_bridge")
            # Quality of Service: KeepLast(1) + Volatile for lowest telemetry jitter
            from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
            qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.ros_publisher = self.ros_node.create_publisher(ServosPosition, TOPIC_NAME, qos)

            # Spin in background daemon thread
            self.spin_thread = threading.Thread(target=rclpy.spin, args=(self.ros_node,), daemon=True)
            self.spin_thread.start()
            self.has_rclpy = True
            print(f"[\033[92mROS 2\033[0m] High-speed asynchronous publisher bound to '{TOPIC_NAME}'")
        except Exception as e:
            print(f"[\033[93mWARNING\033[0m] Native rclpy not loaded ({e}). Bridge running in simulation-link mode.")
            self.has_rclpy = False

    @staticmethod
    def clamp_pulse(s_id: int, pulse: int) -> int:
        cfg = SERVO_SAFETY_CONFIG.get(s_id, {"min": 100, "max": 900})
        return max(cfg["min"], min(cfg["max"], pulse))

    @staticmethod
    def angle_to_pulse(s_id: int, deg: float) -> int:
        cfg = SERVO_SAFETY_CONFIG.get(s_id, {"center": 500, "min": 100, "max": 900, "invert": False})
        eff_deg = -deg if cfg.get("invert", False) else deg
        raw = cfg["center"] + round(eff_deg * PULSES_PER_DEGREE)
        return max(cfg["min"], min(cfg["max"], int(raw)))

    def compute_dynamic_duration(self, target_positions: List[Tuple[int, int]]) -> float:
        """
        Dynamically calculates time-optimal duration based on max joint displacement.
        tau = max(tau_min, max(|delta_deg| / safe_speed))
        """
        max_delta_deg = 0.0
        for s_id, target_pulse in target_positions:
            cur_pulse = self.shadow_state.get(s_id, 500)
            delta_pulse = abs(target_pulse - cur_pulse)
            delta_deg = delta_pulse / PULSES_PER_DEGREE
            if delta_deg > max_delta_deg:
                max_delta_deg = delta_deg

        # Calculate time needed at max safe angular velocity (150 deg/s)
        time_needed = max_delta_deg / MAX_SAFE_VELOCITY
        return max(MIN_DURATION, time_needed)

    def check_tabletop_safety(self, servo_positions: List[Tuple[int, int]]) -> Tuple[bool, float]:
        """
        Calculates planar arm forward kinematics to ensure the end-effector
        and all links maintain safety clearance above the tabletop (Z >= MIN_TABLE_CLEARANCE).
        Returns (is_safe, min_clearance_z).
        """
        p2 = next((p for s, p in servo_positions if s == 2), self.shadow_state.get(2, 646))
        p3 = next((p for s, p in servo_positions if s == 3), self.shadow_state.get(3, 271))
        p4 = next((p for s, p in servo_positions if s == 4), self.shadow_state.get(4, 354))

        deg2 = (p2 - 500) / PULSES_PER_DEGREE
        deg3 = (p3 - 500) / PULSES_PER_DEGREE
        deg4 = (p4 - 500) / PULSES_PER_DEGREE

        rad2 = math.radians(deg2)
        rad3 = math.radians(deg3)
        rad4 = math.radians(deg4)

        z_elbow = L1_BASE_HEIGHT + L2_SHOULDER * math.cos(rad2)
        z_wrist = z_elbow + L3_ELBOW * math.cos(rad2 + rad3)
        z_tip = z_wrist + L4_WRIST_TIP * math.cos(rad2 + rad3 + rad4)

        min_z = min(z_elbow, z_wrist, z_tip)
        is_safe = min_z >= MIN_TABLE_CLEARANCE
        return is_safe, min_z

    def dispatch_positions(self, servo_positions: List[Tuple[int, int]], duration: float):
        """Immediately transmits position command to ROS 2 with tabletop guard verification."""
        is_safe, min_z = self.check_tabletop_safety(servo_positions)
        if not is_safe:
            print(f"[\033[91mTABLETOP SAFETY GUARD\033[0m] Commanded target breaches table boundary (Z = {min_z*1000.0:.1f}mm < {MIN_TABLE_CLEARANCE*1000.0:.1f}mm)! Motion blocked -> Resetting arm to Home Pose.")
            servo_positions = HOME_POSE_PULSES
            duration = max(0.35, duration)

        # 1. Update shadow state and clamp
        clamped_list = []
        for s_id, pos in servo_positions:
            c_pos = self.clamp_pulse(s_id, pos)
            self.shadow_state[s_id] = c_pos
            clamped_list.append((s_id, c_pos))

        # 2. Publish over native rclpy DDS
        if self.has_rclpy and self.ros_publisher is not None:
            try:
                from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition
                msg = ServosPosition()
                msg.duration = float(duration)
                msg.position = [ServoPosition(id=s_id, position=pos) for s_id, pos in clamped_list]
                self.ros_publisher.publish(msg)
            except Exception as ex:
                print(f"Publish error: {ex}")

    def handle_packet(self, data: bytes):
        """
        Decodes incoming UDP packet:
        1. Binary Delta Packet (Fastest, 4-10 bytes):
           Header: [RobotID: 1B] [Mask: 1B] [Deltas: int8 or int16 each]
        2. JSON Packet (Backward compatible):
           {"type":"delta", "deltas":{"1": +15, "2": -8}}
           or
           {"angles": [0, 25, -45, 20, 0, 0]}
        """
        t0 = time.perf_counter()

        # Check if Binary Delta Packet
        if len(data) >= 2 and data[0] == 0xAA:  # Magic sync byte
            robot_id = data[1]
            mask = data[2]
            idx = 3
            servo_ids = [1, 2, 3, 4, 5, 10]
            new_positions = []
            
            # Fetch arm shadow
            if robot_id not in self.multi_arm_shadow:
                self.multi_arm_shadow[robot_id] = dict(self.shadow_state)
            arm_shadow = self.multi_arm_shadow[robot_id]

            for i, s_id in enumerate(servo_ids):
                if mask & (1 << i):
                    delta = struct.unpack_from(">h", data, idx)[0] # 16-bit signed delta pulse
                    idx += 2
                    arm_shadow[s_id] = self.clamp_pulse(s_id, arm_shadow[s_id] + delta)
                    new_positions.append((s_id, arm_shadow[s_id]))

            duration = self.compute_dynamic_duration(new_positions)
            self.dispatch_positions(new_positions, duration)
            dt_ms = (time.perf_counter() - t0) * 1000.0
            print(f"[\033[92mBINARY DELTA\033[0m] Arm {robot_id} -> {len(new_positions)} joints | tau: {duration*1000:.1f}ms | Latency: {dt_ms:.2f}ms")
            return

        # Fallback: JSON packet
        try:
            payload = json.loads(data.decode("utf-8"))

            # Type 0: Explicit Home / Reset Command
            if payload.get("type") in ["home", "reset"] or payload.get("command") in ["home", "reset"]:
                self.dispatch_positions(HOME_POSE_PULSES, 0.40)
                print(f"[\033[93mRESET TO HOME\033[0m] Arm safely returned to Home Pose via command.")
                return
            
            # Type A: Explicit Delta Map
            if payload.get("type") == "delta":
                deltas = payload.get("deltas", {})
                new_positions = []
                for s_id_str, d_pulse in deltas.items():
                    s_id = int(s_id_str)
                    target = self.shadow_state.get(s_id, 500) + int(d_pulse)
                    new_positions.append((s_id, target))
                duration = self.compute_dynamic_duration(new_positions)
                self.dispatch_positions(new_positions, duration)
                dt_ms = (time.perf_counter() - t0) * 1000.0
                print(f"[\033[94mJSON DELTA\033[0m] {len(new_positions)} joints | tau: {duration*1000:.1f}ms | Latency: {dt_ms:.2f}ms")

            # Type B: Full Angles Array
            elif "angles" in payload:
                angles = payload["angles"]
                servo_ids = [1, 2, 3, 4, 5]
                if len(angles) >= 6: servo_ids.append(10)
                new_positions = [(s_id, self.angle_to_pulse(s_id, deg)) for s_id, deg in zip(servo_ids, angles)]
                
                # Dynamic duration scaling
                duration = payload.get("duration")
                if duration is None:
                    duration = self.compute_dynamic_duration(new_positions)
                else:
                    duration = max(MIN_DURATION, float(duration))

                self.dispatch_positions(new_positions, duration)
                dt_ms = (time.perf_counter() - t0) * 1000.0
                print(f"[\033[96mFULL ANGLES\033[0m] tau: {duration*1000:.1f}ms | Latency: {dt_ms:.2f}ms")

        except Exception as e:
            print(f"Packet parse error: {e}")

    def run(self):
        print("\n" + "="*65)
        print("⚡ Fast JetArm Sub-50ms Telemetry Bridge Running")
        print(f"   Listening on UDP port {self.port} | Mode: Async Non-Blocking")
        print("   Differential Delta Engine & Dynamic Duration Scaling: ACTIVE")
        print("="*65 + "\n")

        while True:
            try:
                data, addr = self.sock.recvfrom(2048)
                self.handle_packet(data)
            except BlockingIOError:
                time.sleep(0.001)  # 1ms polling floor for 1000 Hz capability
            except KeyboardInterrupt:
                print("\nBridge terminated cleanly.")
                break


if __name__ == "__main__":
    port_arg = int(sys.argv[1]) if len(sys.argv) > 1 else 9090
    bridge = FastJetArmBridge(port=port_arg)
    bridge.run()
