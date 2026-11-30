#!/usr/bin/env python3
"""
Fast 3D Scanning & Depth Bridge Daemon for Gazebo and Orbbec Camera
===================================================================
Replaces slow 5-second disk/Blender export pipelines with a real-time,
sub-50ms (30-50 Hz) in-memory point cloud streamer directly into Unity.

Features:
1. Vectorized NumPy PointCloud2 buffer extraction.
2. TF transform of every source into one fixed frame (base_link, ROS axes:
   X forward, Y left, Z up), then bounding box filter & voxel decimation.
3. Dual-Source ROS 2 listener:
   - Gazebo Ignition: /depth_cam/points
   - Physical Orbbec Gemini: /camera/depth/points
   - Built-in Mock/Playback mode for testing without active hardware.
4. Fast UDP Chunking Protocol (Port 9091) transmitting point deltas to Unity.
"""

import sys
import time
import math
import random
import socket
import struct
import threading
import argparse
import numpy as np
from typing import NamedTuple, Tuple

MAGIC_SYNC = b'\xBB\x5D'  # Sync header bytes (0x5C was the 8-bit chunk count protocol)
DEFAULT_PORT = 9091
GAZEBO_TOPIC = "/depth_cam/points"
SOURCE_TIMEOUT_S = 1.0      # Time without a usable frame before the fallback may stream
RATE_TOLERANCE = 0.5        # Fraction of a period a frame may arrive early
MAX_POINTS_PER_CHUNK = 150  # 10 + 150 * 9 bytes = 1360 bytes < standard MTU 1472
DEFAULT_MAX_POINTS = 24000  # 160 datagrams: one frame fits Linux's default 212992-byte rmem_max
BURST_PACKETS = 64          # Datagrams sent back to back before yielding to the receiver
BURST_PAUSE_S = 0.001
SCALE_MM = 10000.0          # 0.1mm integer precision

MIN_RANGE, MAX_RANGE = 0.15, 1.8   # Usable sensor range (m)
WORKSPACE_MIN = np.array([-1.8, -1.8, -0.5], dtype=np.float32)  # Target-frame box (m)
WORKSPACE_MAX = np.array([1.8, 1.8, 1.8], dtype=np.float32)
TF_WAIT_S = 0.12            # Longest wait, from arrival, for the transform at a cloud's stamp
MAX_PENDING = 5             # Clouds held while waiting for TF (covers TF_WAIT_S at 30 Hz)
MIN_CLOCK_RATE = 0.05       # Slowest simulation (real-time factor) the TF wait is stretched for
MAX_PERIOD_S = 10.0         # Longest camera period believed when judging whether it is gone
CLOCK_RESET_S = 1.0         # A stamp this far in the past means the clock restarted
WARN_INTERVAL_S = 2.0
MAX_DENSE_CELLS = 1 << 25   # Largest voxel table (128 MB of int32) before sorting instead

# One point on the wire: big-endian int16 x, y, z then uint8 r, g, b
POINT_DTYPE = np.dtype([("xyz", ">i2", (3,)), ("rgb", "u1", (3,))])

# Rotation from each camera axis convention to ROS body axes, for --no-tf
CAMERA_AXES = {
    "optical": np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=np.float32),
    "flu": np.eye(3, dtype=np.float32),
}


def quaternion_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float32)


WAIT = object()             # Result of _try_transform: not yet
NO_POINTS = np.zeros((0, 3), dtype=np.float32)
NO_COLORS = np.zeros((0, 3), dtype=np.uint8)


class PendingCloud(NamedTuple):
    msg: object
    topic: str
    arrival: float


class FastScanBridge:
    def __init__(self, 
                 target_ip: str = "127.0.0.1", 
                 port: int = DEFAULT_PORT,
                 voxel_size: float = 0.012,   # 12mm voxel grid
                 rate_hz: float = 30.0,
                 topic: str = "/camera/depth/points",
                 target_frame: str = "base_link",
                 max_points: int = DEFAULT_MAX_POINTS,
                 use_tf: bool = True,
                 camera_axes: str = "optical"):
        self.target_ip = target_ip
        self.port = port
        self.voxel_size = voxel_size
        self.rate_hz = rate_hz
        self.topic = topic
        self.target_frame = target_frame
        self.max_points = min(max_points, MAX_POINTS_PER_CHUNK * 0xFFFF)
        self.use_tf = use_tf
        self.camera_axes = camera_axes
        self.tf_buffer = None
        self.last_warning = {}

        # Non-blocking UDP Socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 131072)

        # Random start, so a restarted bridge does not reuse ids still buffered in Unity
        self.frame_id = random.randrange(0x10000)
        self.running = True
        self.next_due = {}
        self.active_topic = None
        self.primary_alive = -math.inf
        self.last_arrival = {}
        self.period = {}
        self.clock_rate = {}
        self.pending = []
        self.pending_ready = threading.Condition()
        self.min_interval = 1.0 / rate_hz

        # ROS 2 state
        self.has_ros2 = False
        self.node = None
        self.ros_thread = None

    def start_ros2(self):
        """Initializes the ROS 2 subscriber and processing threads."""
        try:
            import rclpy
            from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
            from rclpy.node import Node
            from sensor_msgs.msg import PointCloud2
            from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        except ImportError as ex:
            print(f"[\033[93mINFO\033[0m] Native ROS 2 not available ({ex}).")
            return

        # From here on ROS 2 is installed: a failure must not turn into a synthetic scan
        if self.use_tf:
            try:
                from tf2_ros import Buffer, TransformListener
            except ImportError as ex:
                sys.exit(f"tf2_ros is not available ({ex}). Install it, or use --no-tf for a bare camera.")

        if not rclpy.ok():
            rclpy.init()

        def spin(executor):
            try:
                executor.spin()
            except ExternalShutdownException:
                pass

        if self.use_tf:
            # Own node and thread, so TF keeps arriving while large clouds are received
            self.tf_node = Node("fast_scan_bridge_tf")
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self.tf_node)
            self.tf_executor = SingleThreadedExecutor()
            self.tf_executor.add_node(self.tf_node)
            threading.Thread(target=spin, args=(self.tf_executor,), daemon=True).start()

        self.node = Node("fast_scan_bridge")
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._subscribe(PointCloud2, self.topic, qos)
        topics = f"'{self.topic}'"

        # Fall back to the Gazebo depth camera. Not without TF: its axes differ from a real camera's
        if self.use_tf and self.topic != GAZEBO_TOPIC:
            self._subscribe(PointCloud2, GAZEBO_TOPIC, qos)
            topics += f" (fallback '{GAZEBO_TOPIC}')"

        threading.Thread(target=self._process_loop, daemon=True).start()
        self.ros_executor = SingleThreadedExecutor()
        self.ros_executor.add_node(self.node)
        self.ros_thread = threading.Thread(target=spin, args=(self.ros_executor,), daemon=True)
        self.ros_thread.start()
        self.has_ros2 = True
        print(f"[\033[92mROS 2\033[0m] Subscribed to {topics}")

    def _subscribe(self, msg_type, topic: str, qos):
        self.node.create_subscription(msg_type, topic, lambda msg: self._enqueue(msg, topic), qos)

    def _warn(self, key: str, text: str):
        """Prints a warning, at most once per WARN_INTERVAL_S for each key."""
        now = time.monotonic()
        if now - self.last_warning.get(key, -WARN_INTERVAL_S) >= WARN_INTERVAL_S:
            self.last_warning[key] = now
            print(f"[\033[93mWARN\033[0m] {text}")

    def _try_transform(self, cloud: "PendingCloud", now: float):
        """Rotation and translation taking a cloud into the target frame.

        Returns WAIT while the transform at the cloud's own stamp may still arrive,
        and None if the cloud cannot be placed at all.
        """
        if not self.use_tf:
            return CAMERA_AXES[self.camera_axes], np.zeros(3, dtype=np.float32)

        from rclpy.time import Time
        from tf2_ros import TransformException

        source, stamp = cloud.msg.header.frame_id, Time.from_msg(cloud.msg.header.stamp)
        try:
            if self.tf_buffer.can_transform(self.target_frame, source, stamp):
                tf = self.tf_buffer.lookup_transform(self.target_frame, source, stamp)
            else:
                tf = self.tf_buffer.lookup_transform(self.target_frame, source, Time())
                # Waiting only helps if TF is live and on the cloud's clock
                lag = (stamp - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
                if 0 <= lag < TF_WAIT_S * 2:
                    if now < cloud.arrival + self._tf_wait(cloud.topic):
                        return WAIT
                elif self.tf_buffer.can_transform(self.target_frame, source, stamp):
                    return WAIT   # It arrived between the two calls; look it up next time
                self._warn("tf_stale", f"No TF at the stamp of '{source}' clouds ({lag:.3f}s newer than TF); "
                                       "using the latest. Points may lag while the arm moves.")
        except TransformException as ex:
            self._warn("tf_missing", f"Dropping clouds: no TF {self.target_frame} <- '{source}' ({ex}). "
                                     "Start robot_state_publisher, or use --no-tf for a bare camera.")
            return None
        q, t = tf.transform.rotation, tf.transform.translation
        return quaternion_to_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z], dtype=np.float32)

    def _tf_wait(self, topic: str) -> float:
        """Wall time to wait for TF, longer when a simulation runs below real time."""
        return TF_WAIT_S / self.clock_rate.get(topic, 1.0)

    def _track_clock(self, msg, topic: str, now: float):
        """Follows a topic's period and clock rate, and notices when its clock restarts."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        previous = self.last_arrival.get(topic)
        self.last_arrival[topic] = (now, stamp)
        if previous is None:
            return
        wall, elapsed = now - previous[0], stamp - previous[1]
        self.period[topic] = min(wall, MAX_PERIOD_S)
        if elapsed < -CLOCK_RESET_S:
            # The simulation or bag restarted. tf2 would reject all new transforms as
            # old, so drop its history (static TF survives) and the old clouds.
            print("[\033[92mROS 2\033[0m] Clock went backwards; clearing TF history")
            self.clock_rate.pop(topic, None)
            with self.pending_ready:
                self.pending = [c for c in self.pending if c.topic != topic]
            if self.tf_buffer is not None:
                self.tf_buffer.clear()
        elif elapsed > 0 and wall > 0:
            rate = min(max(elapsed / wall, MIN_CLOCK_RATE), 1.0)
            self.clock_rate[topic] = 0.8 * self.clock_rate.get(topic, 1.0) + 0.2 * rate

    def _source_allowed(self, topic: str, now: float) -> bool:
        """The requested topic always wins; the fallback only fills in while it yields no frames."""
        if topic == self.topic:
            return True
        # A slow camera or a low --rate is not a missing one
        timeout = max(SOURCE_TIMEOUT_S, 3 * self.min_interval, 3 * self.period.get(self.topic, SOURCE_TIMEOUT_S))
        return now - self.primary_alive >= timeout

    def _frame_due(self, topic: str, now: float) -> bool:
        """Rate limit against a running deadline, so arrival jitter does not drop frames."""
        due = self.next_due.get(topic, 0.0)
        if now < due - RATE_TOLERANCE * self.min_interval:
            return False
        # Advance by one period to keep the average rate; restart after a gap
        self.next_due[topic] = max(due, now - self.min_interval) + self.min_interval
        return True

    def _enqueue(self, msg, topic):
        """Subscription callback: hands the cloud to the processing thread."""
        now = time.monotonic()
        self._track_clock(msg, topic, now)
        if self._source_allowed(topic, now) and self._frame_due(topic, now):
            with self.pending_ready:
                self.pending.append(PendingCloud(msg, topic, now))
                del self.pending[:-MAX_PENDING]
                self.pending_ready.notify()

    def _next_cloud(self, newest: bool):
        """Takes a cloud whose transform is known, or (None, None) if none is ready yet."""
        now = time.monotonic()
        with self.pending_ready:
            snapshot = list(self.pending)
        clouds = [c for c in snapshot if self._source_allowed(c.topic, now)]
        ready, unplaceable = [], []
        for cloud in clouds:
            transform = self._try_transform(cloud, now)
            if transform is None:
                unplaceable.append(cloud)
            elif transform is not WAIT:
                ready.append((cloud, transform))

        chosen, transform = (ready[-1] if newest else ready[0]) if ready else (None, None)
        with self.pending_ready:
            # Forget unplaceable clouds, and those whose source is no longer allowed
            done = {id(c) for c in unplaceable} | ({id(c) for c in snapshot} - {id(c) for c in clouds})
            if chosen is not None:
                done.update(id(c) for c in clouds if c.topic == chosen.topic and c.arrival <= chosen.arrival)
            self.pending = [c for c in self.pending if id(c) not in done]
        return chosen, transform

    def _process_loop(self):
        busy = False   # True right after a frame, when ready clouds mean we are falling behind
        while self.running:
            with self.pending_ready:
                self.pending_ready.wait_for(lambda: self.pending)
            # Several clouds becoming ready at once after a wait (one TF message can complete
            # two) are drawn in order; clouds that piled up while processing are skipped.
            cloud, transform = self._next_cloud(newest=busy)
            busy = cloud is not None
            if cloud is None:
                time.sleep(0.001)   # waiting for TF
                continue
            if self._process_cloud(cloud.msg, transform):
                if cloud.topic == self.topic:
                    self.primary_alive = time.monotonic()
                if cloud.topic != self.active_topic:
                    self.active_topic = cloud.topic
                    print(f"[\033[92mROS 2\033[0m] Streaming from '{cloud.topic}'")

    def _process_cloud(self, msg, transform) -> bool:
        """High-speed vectorized PointCloud2 unpacker.

        True if the cloud was shown, which includes an empty one: a camera seeing
        nothing in range is alive, and Unity must clear the previous scan.
        """
        t_start = time.perf_counter()

        # Fast byte buffer extraction using numpy structured array
        try:
            point_step = msg.point_step
            num_points = msg.width * msg.height
            if num_points == 0:
                self.stream_point_cloud(NO_POINTS, NO_COLORS)
                return True

            # Find field offsets
            offset_x = 0
            offset_y = 4
            offset_z = 8
            offset_rgb = -1
            for f in msg.fields:
                if f.name == 'x': offset_x = f.offset
                elif f.name == 'y': offset_y = f.offset
                elif f.name == 'z': offset_z = f.offset
                elif f.name == 'rgb': offset_rgb = f.offset

            # Vectorized float32 extraction
            # strides honour row padding; nothing is copied until a field is ravelled
            end = '>' if msg.is_bigendian else '<'
            # some drivers leave row_step unset
            row_step = msg.row_step
            if row_step < msg.width * point_step or row_step * msg.height > len(msg.data):
                row_step = msg.width * point_step
            strides = (row_step, point_step)

            def field(offset, dtype):
                return np.ndarray((msg.height, msg.width), dtype, msg.data, offset, strides).ravel()

            x = field(offset_x, end + 'f4')
            y = field(offset_y, end + 'f4')
            z = field(offset_z, end + 'f4')

            rotation, translation = transform

            # Sensor range filter (NaN and inf compare false), independent of axis convention
            with np.errstate(invalid='ignore', over='ignore'):
                dist_sq = x * x + y * y + z * z
                valid = np.flatnonzero((dist_sq > MIN_RANGE ** 2) & (dist_sq < MAX_RANGE ** 2))

            # Into the target frame, then workspace boundary filter
            # (3, N) layout: each axis is contiguous, which is much faster than (N, 3)
            xyz = rotation @ np.stack((x[valid], y[valid], z[valid])) + translation[:, None]
            if self.use_tf:   # the box is around base_link; a bare camera has only the range limit
                inside = np.ones(xyz.shape[1], dtype=bool)
                for axis in range(3):
                    inside &= (xyz[axis] > WORKSPACE_MIN[axis]) & (xyz[axis] < WORKSPACE_MAX[axis])
                if not inside.all():
                    xyz, valid = xyz[:, inside], valid[inside]
            pts = xyz.T

            if len(pts) == 0:
                self.stream_point_cloud(NO_POINTS, NO_COLORS)
                return True

            # Colors
            if offset_rgb != -1:
                rgb = field(offset_rgb, end + 'u4')[valid]
                r = (rgb >> 16) & 0xFF
                g = (rgb >> 8) & 0xFF
                b = rgb & 0xFF
            else:
                # Height-based synthetic color map (electric cyan to amber)
                norm_z = np.clip(pts[:, 2] / 0.8, 0.0, 1.0)
                r = (norm_z * 240).astype(np.uint8)
                g = ((1.0 - np.abs(norm_z - 0.5) * 2.0) * 220).astype(np.uint8)
                b = ((1.0 - norm_z) * 255).astype(np.uint8)

            cols = np.column_stack((r, g, b))

            # Voxel Grid Decimation in Memory (< 5ms)
            pts_decimated, cols_decimated = self.voxel_grid_filter(pts, cols, self.voxel_size)

            # Transmit to Unity
            sent = self.stream_point_cloud(pts_decimated, cols_decimated)
            dt_ms = (time.perf_counter() - t_start) * 1000.0
            print(f"[\033[92mFAST SCAN\033[0m] Frame {self.frame_id}: {sent} points streamed | Processing: {dt_ms:.2f}ms")
            return True

        except Exception as e:
            print(f"Scan unpack error: {e}")
            return False

    @staticmethod
    def voxel_grid_filter(points: np.ndarray, colors: np.ndarray, voxel_size: float) -> Tuple[np.ndarray, np.ndarray]:
        """Fast vectorized voxel grid downsampling using integer hashing."""
        if len(points) == 0:
            return points, colors
        keys = np.zeros(len(points), dtype=np.int64)
        cells = 1
        for axis in range(3):
            coords = np.floor(points[:, axis] / voxel_size).astype(np.int64)
            low, size = int(coords.min()), int(np.ptp(coords)) + 1
            keys = keys * size + (coords - low)
            cells *= size

        if cells <= MAX_DENSE_CELLS:
            # Each point writes its index into its voxel's slot; the last writer wins.
            # Only written slots are read back, so the table needs no initialization.
            order = np.arange(len(points), dtype=np.int32)
            slots = np.empty(cells, dtype=np.int32)
            slots[keys] = order
            kept = np.flatnonzero(slots[keys] == order)
        else:
            _, kept = np.unique(keys, return_index=True)
        return points[kept], colors[kept]

    def stream_point_cloud(self, points: np.ndarray, colors: np.ndarray) -> int:
        """Packs points into MTU-safe binary UDP chunks, returns the number of points sent."""
        total_pts = len(points)

        if total_pts > self.max_points:
            # Subsample evenly over the whole cloud, so no region is lost
            keep = np.linspace(0, total_pts - 1, self.max_points).astype(np.int64)
            self._warn("subsample", f"Subsampled {total_pts} points to {self.max_points}; "
                                    "raise --voxel or --max-points.")
            points, colors = points[keep], colors[keep]
            total_pts = self.max_points

        wire = np.empty(total_pts, dtype=POINT_DTYPE)
        wire["xyz"] = np.clip(np.rint(points * SCALE_MM), -32767, 32767)
        wire["rgb"] = colors

        self.frame_id = (self.frame_id + 1) & 0xFFFF
        total_chunks = max(1, int(math.ceil(total_pts / MAX_POINTS_PER_CHUNK)))  # empty frame: one empty chunk

        for chunk_idx in range(total_chunks):
            start = chunk_idx * MAX_POINTS_PER_CHUNK
            end = min(start + MAX_POINTS_PER_CHUNK, total_pts)
            count = end - start

            # Chunk Header: [MAGIC(2B), FrameID(2B), ChunkIdx(2B), TotalChunks(2B), Count(2B)] = 10 bytes
            header = struct.pack(">2sHHHH", MAGIC_SYNC, self.frame_id, chunk_idx, total_chunks, count)
            
            packet = header + wire[start:end].tobytes()
            self.sock.sendto(packet, (self.target_ip, self.port))
            if chunk_idx % BURST_PACKETS == BURST_PACKETS - 1 and chunk_idx + 1 < total_chunks:
                time.sleep(BURST_PAUSE_S)
        return total_pts

    def run_mock_simulation_stream(self):
        """Generates real-time synthetic scanning stream when physical camera / Gazebo is idle."""
        print("\n" + "="*70)
        print("⚡ Fast 3D Scanning Bridge Running in Real-Time Synthetic Mode")
        print(f"   Streaming to Unity: {self.target_ip}:{self.port} at {self.rate_hz} Hz")
        print("   Voxel resolution: {:.1f}mm | Sub-second latency: < 15ms".format(self.voxel_size * 1000.0))
        print("="*70 + "\n")

        # Scene is in the target frame (Z up), like the transformed ROS clouds
        # Table dimensions
        tx, ty = np.meshgrid(np.linspace(-0.35, 0.35, 55), np.linspace(-0.25, 0.25, 40))
        tz = np.zeros_like(tx) + 0.0  # tabletop surface

        # Obstacle box 1
        bx1, by1 = np.meshgrid(np.linspace(0.10, 0.22, 15), np.linspace(-0.12, 0.02, 15))
        bz1 = np.zeros_like(bx1) + 0.08

        # Obstacle cylinder / target
        theta = np.linspace(0, 2*np.pi, 25)
        h = np.linspace(0, 0.12, 12)
        theta_grid, h_grid = np.meshgrid(theta, h)
        cx = -0.15 + 0.04 * np.cos(theta_grid)
        cy = 0.08 + 0.04 * np.sin(theta_grid)
        cz = h_grid

        static_pts = np.vstack([
            np.column_stack((tx.ravel(), ty.ravel(), tz.ravel())),
            np.column_stack((bx1.ravel(), by1.ravel(), bz1.ravel())),
            np.column_stack((cx.ravel(), cy.ravel(), cz.ravel()))
        ])

        angle = 0.0
        while self.running:
            t0 = time.perf_counter()
            angle += 0.04

            # Dynamic moving object simulating robot arm reach or human hand
            mx = 0.0 + 0.12 * math.cos(angle)
            my = 0.15 + 0.08 * math.sin(angle * 1.5)
            mz = 0.10 + 0.05 * math.sin(angle * 2.0)
            
            ball_theta = np.linspace(0, 2*np.pi, 16)
            ball_phi = np.linspace(-np.pi/2, np.pi/2, 8)
            bt, bp = np.meshgrid(ball_theta, ball_phi)
            dyn_x = mx + 0.035 * np.cos(bp) * np.cos(bt)
            dyn_y = my + 0.035 * np.cos(bp) * np.sin(bt)
            dyn_z = mz + 0.035 * np.sin(bp)
            dynamic_pts = np.column_stack((dyn_x.ravel(), dyn_y.ravel(), dyn_z.ravel()))

            frame_pts = np.vstack([static_pts, dynamic_pts])
            
            # Add subtle sensor noise (+- 1mm)
            frame_pts += np.random.normal(0, 0.001, frame_pts.shape)

            # Colors
            norm_z = np.clip(frame_pts[:, 2] / 0.20, 0.0, 1.0)
            r = (norm_z * 220 + 20).astype(np.uint8)
            g = ((1.0 - norm_z) * 180 + 40).astype(np.uint8)
            b = (np.ones_like(norm_z) * 230).astype(np.uint8)
            cols = np.column_stack((r, g, b))

            pts_filtered, cols_filtered = self.voxel_grid_filter(frame_pts, cols, self.voxel_size)
            self.stream_point_cloud(pts_filtered, cols_filtered)

            elapsed = time.perf_counter() - t0
            sleep_time = max(0.0, (1.0 / self.rate_hz) - elapsed)
            time.sleep(sleep_time)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Fast 3D Scanning & Depth Bridge for Gazebo/Orbbec to Unity")
    parser.add_argument("--ip", default="127.0.0.1", help="Target Unity IP address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"Target Unity UDP port (default: {DEFAULT_PORT})")
    parser.add_argument("--topic", default="/camera/depth/points", help="ROS 2 PointCloud2 topic")
    parser.add_argument("--voxel", type=float, default=0.012, help="Voxel downsampling size in meters (default: 0.012 = 12mm)")
    parser.add_argument("--rate", type=float, default=30.0, help="Publish rate in Hz (default: 30.0)")
    parser.add_argument("--mock", action="store_true", help="Run synthetic simulation stream directly")
    parser.add_argument("--max-points", type=int, default=DEFAULT_MAX_POINTS, help=f"Most points sent per frame (default: {DEFAULT_MAX_POINTS}). For more, raise net.core.rmem_max on the Unity machine")
    parser.add_argument("--target-frame", default="base_link", help="TF frame clouds are transformed into (default: base_link)")
    parser.add_argument("--no-tf", action="store_true", help="Skip TF and show the cloud relative to the camera (bare camera, no robot TF)")
    parser.add_argument("--camera-axes", choices=sorted(CAMERA_AXES), default="optical", help="Cloud axis convention, only used with --no-tf (default: optical)")
    parser.add_argument("--require-ros", action="store_true", help="Exit instead of falling back to the synthetic stream when ROS 2 is unavailable")
    args = parser.parse_args()

    bridge = FastScanBridge(target_ip=args.ip, port=args.port, voxel_size=args.voxel, rate_hz=args.rate, topic=args.topic,
                            target_frame=args.target_frame, max_points=args.max_points,
                            use_tf=not args.no_tf, camera_axes=args.camera_axes)
    
    if args.mock:
        bridge.run_mock_simulation_stream()
    else:
        bridge.start_ros2()
        if bridge.has_ros2:
            print(f"Listening for ROS 2 PointCloud2 on '{args.topic}'. Press Ctrl+C to terminate.")
            try:
                # rclpy's SIGTERM handler ends the spin thread without raising here
                while bridge.ros_thread.is_alive():
                    bridge.ros_thread.join(0.5)
            except KeyboardInterrupt:
                pass
            print("Bridge terminated.")
        elif args.require_ros:
            sys.exit("ROS 2 is not available and --require-ros was given.")
        else:
            print("No ROS 2 found. Falling back to real-time synthetic simulation stream...")
            bridge.run_mock_simulation_stream()
