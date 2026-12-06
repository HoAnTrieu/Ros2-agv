"""
Production-grade Narrow ROS 2 Bridge for Mobile Teleop.
Features:
- Map -> base_footprint coordinate composition via tf2_ros Buffer & TransformListener
  validating actual ROS timestamp freshness (TF age must be >=0 and <1s).
- Direct extraction of Map Origin Yaw from quaternion orientation.
- Native rclpy graph inspection for competing /cmd_vel publishers.
  Humble endpoint_gid fallback: unique node name + namespace with exactly one endpoint matching;
  duplicate name counts foreign; fail-closed on graph errors.
- Cheap bounded managed-process health checker callable wired from process manager.
- Freshness barrier on mode transition: invalidates old odom/map and gates readiness
  until live managed process and fresh odom arrive strictly after transition.
- Synchronous health drop latching before next publish.
- Clean shutdown order: executor shutdown, join all threads, then destroy node.
"""

import math
import os
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry, OccupancyGrid
    import tf2_ros
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class MobileRosBridge:
    def __init__(
        self,
        dry_run: bool = False,
        publish_rate_hz: float = 25.0,
        node_name: Optional[str] = None,
        namespace: str = "/agv_teleop",
    ):
        self.dry_run = dry_run
        self.publish_rate_hz = publish_rate_hz
        self.node_name = node_name or f"agv_mobile_bridge_{os.getpid()}"
        self.node_namespace = namespace
        self._lock = threading.Lock()

        # Telemetry & Freshness
        self._ros_connected = False
        self._dry_run_ros_ok = False  # Test hook for dry-run readiness evaluation
        self._last_odom_time = 0.0
        self._last_map_time = 0.0
        self._last_tf_stamp = 0.0  # Real ROS transform timestamp in seconds

        # Transition barrier: any mode switch sets transition_stamp, rejecting any older odom
        self._transition_barrier_stamp = 0.0

        # Health & Competitor states
        self._competing_publisher_detected = False
        self._competing_details: Optional[str] = None
        self._stack_ready = False
        self._managed_mode_alive = False

        # Callable from ProcessManager for cheap bounded process health monitoring
        self.managed_process_checker: Optional[Callable[[], bool]] = None

        # Pose: x, y, yaw, frame, timestamp
        self._pose_x = 0.0
        self._pose_y = 0.0
        self._pose_yaw = 0.0
        self._pose_frame = "odom"
        self._pose_stamp = 0.0

        # Authentic Map State (OccupancyGrid -> PNG, no synthetic)
        self._map_meta: Optional[Dict[str, Any]] = None
        self._map_png: Optional[bytes] = None
        self._map_seq: int = 0
        self._map_stamp: float = 0.0

        # Velocity provider callback: callable returning {'vx': float, 'vy': float, 'wz': float}
        self.cmd_provider = None

        # Health change callback: called immediately on health drop to latch STOP before next publish
        self.on_health_change: Optional[Callable[[bool], None]] = None

        # ROS objects
        self.node: Optional[Any] = None
        self.executor: Optional[Any] = None
        self.pub_cmd_vel: Optional[Any] = None
        self.tf_buffer: Optional[Any] = None
        self.tf_listener: Optional[Any] = None

        self._running = False
        self.spin_thread: Optional[threading.Thread] = None
        self.pub_thread: Optional[threading.Thread] = None
        self.health_thread: Optional[threading.Thread] = None

        if HAS_ROS2 and not self.dry_run:
            self._start_ros()

    def set_managed_process_checker(self, checker: Optional[Callable[[], bool]]) -> None:
        """Wire cheap bounded process-manager managed-session health callable."""
        with self._lock:
            self.managed_process_checker = checker

    def is_managed_alive(self) -> bool:
        """Checks if managed mode process is currently alive; fails closed on error."""
        with self._lock:
            checker = self.managed_process_checker
            fallback = self._managed_mode_alive

        if checker is not None:
            try:
                return bool(checker())
            except Exception:
                return False  # Fail-closed on checker failure
        return fallback

    def set_managed_mode_alive(self, alive: bool) -> None:
        """Reflects launch ack; synchronously notifies callback and latches False on health drop."""
        callback = None
        with self._lock:
            self._managed_mode_alive = alive
            if not alive:
                was_ready = self._stack_ready
                self._stack_ready = False
                # Always notify if callback exists and managed mode became dead
                callback = self.on_health_change
        if callback is not None:
            try:
                callback(False)
            except Exception:
                pass

    def reset_transition_barrier(self) -> None:
        """
        Called during mode switch: invalidates prior odom/map, establishes barrier,
        and synchronously drops readiness before any transition commands proceed.
        """
        callback = None
        with self._lock:
            now = time.monotonic()
            self._transition_barrier_stamp = now
            self._last_odom_time = 0.0
            self._last_map_time = 0.0
            self._last_tf_stamp = 0.0
            was_ready = self._stack_ready
            self._stack_ready = False
            self._pose_stamp = 0.0
            self._map_meta = None
            self._map_png = None
            if was_ready:
                callback = self.on_health_change
        if callback is not None:
            try:
                callback(False)
            except Exception:
                pass

    def evaluate_readiness(self, now: Optional[float] = None) -> bool:
        """
        Evaluates current stack readiness against all lifecycle invariants:
        1. ROS connection active (or dry_run test hook).
        2. Live managed process (via managed_process_checker if wired, else _managed_mode_alive).
        3. Fresh odom strictly received AFTER transition barrier and age in [0.0, 1.0).
        4. No competing publisher detected.
        Synchronously latches on_health_change callback on health loss before returning.
        """
        live_clock = now is None
        if now is None:
            now = time.monotonic()

        managed_alive = self.is_managed_alive()
        # Process inspection may block while the executor receives newer odometry.
        # Re-sample after inspection so fresh arrivals cannot appear future-dated.
        if live_clock:
            now = time.monotonic()

        callback = None
        health_changed = False
        new_ready = False

        with self._lock:
            ros_ok = self._ros_connected or (self.dry_run and self._dry_run_ros_ok)
            if live_clock:
                now = time.monotonic()
            fresh_odom = (
                (self._last_odom_time > self._transition_barrier_stamp)
                and (0.0 <= (now - self._last_odom_time) < 1.0)
            )
            new_ready = (
                ros_ok
                and managed_alive
                and fresh_odom
                and not self._competing_publisher_detected
            )
            health_changed = (self._stack_ready != new_ready)
            self._stack_ready = new_ready
            callback = self.on_health_change

        if health_changed and callback is not None:
            try:
                callback(new_ready)
            except Exception:
                pass

        return new_ready

    def _start_ros(self) -> None:
        try:
            dds_path = os.path.expanduser("~/dds/cyclonedds.xml")
            if "CYCLONEDDS_URI" not in os.environ and os.path.exists(dds_path):
                os.environ.setdefault("CYCLONEDDS_URI", "file://" + dds_path)
            os.environ.setdefault("ROS_DOMAIN_ID", "42")
            os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")

            if not rclpy.ok():
                rclpy.init(args=None)

            self.node = Node(self.node_name, namespace=self.node_namespace)

            sensor_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
            )
            reliable_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )
            map_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )

            # Publishers
            self.pub_cmd_vel = self.node.create_publisher(Twist, "/cmd_vel", reliable_qos)

            # Subscribers
            self.node.create_subscription(Odometry, "/odometry/filtered", self._on_odom, reliable_qos)
            self.node.create_subscription(Odometry, "/wheel/odom_raw", self._on_raw_odom, sensor_qos)
            self.node.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)

            # TF2 Listener
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)

            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)

            self._running = True
            self.spin_thread = threading.Thread(target=self._spin_worker, daemon=True, name="MobileRosSpin")
            self.spin_thread.start()

            self.pub_thread = threading.Thread(target=self._publish_worker, daemon=True, name="MobileRosPub")
            self.pub_thread.start()

            self.health_thread = threading.Thread(target=self._health_worker, daemon=True, name="MobileRosHealth")
            self.health_thread.start()

            self._ros_connected = True
        except Exception as e:
            self._ros_connected = False
            print(f"[MobileRosBridge] Could not initialize ROS 2 bridge: {e}")

    def _spin_worker(self) -> None:
        try:
            if self.executor:
                self.executor.spin()
        except Exception:
            pass

    def _publish_worker(self) -> None:
        interval = 1.0 / self.publish_rate_hz
        while self._running:
            start = time.monotonic()
            # Synchronously evaluate readiness before publish; latches callback immediately on loss
            self.evaluate_readiness()

            if self.pub_cmd_vel is not None and self.cmd_provider is not None:
                cmd = self.cmd_provider()
                with self._lock:
                    is_safe_to_publish = (
                        not self.dry_run
                        and self._stack_ready
                        and not self._competing_publisher_detected
                    )
                    has_competing = self._competing_publisher_detected

                if is_safe_to_publish:
                    msg = Twist()
                    msg.linear.x = float(cmd.get("vx", 0.0))
                    msg.linear.y = float(cmd.get("vy", 0.0))
                    msg.angular.z = float(cmd.get("wz", 0.0))
                    try:
                        self.pub_cmd_vel.publish(msg)
                    except Exception:
                        pass
                elif not has_competing and not self.dry_run:
                    # When health drops but NO competing publisher, publish zero twist once
                    msg = Twist()
                    try:
                        self.pub_cmd_vel.publish(msg)
                    except Exception:
                        pass
            elapsed = time.monotonic() - start
            time.sleep(max(0.001, interval - elapsed))

    def _inspect_cmd_vel_publishers(self) -> Tuple[bool, Optional[str]]:
        """
        Inspects /cmd_vel publishers with fail-closed graph error handling.
        Uses publisher endpoint_gid if available; otherwise matches unique node name + namespace
        and enforces exactly one matching endpoint (duplicate name counts foreign).
        """
        if self.node is None or self.pub_cmd_vel is None:
            return False, None

        try:
            publishers = self.node.get_publishers_info_by_topic("/cmd_vel")
        except Exception as e:
            # Fail closed on graph inspection exception
            return True, f"ROS graph inspection exception: {e}"

        try:
            # Check if endpoint_gid is available on publisher or handle
            self_gid = getattr(self.pub_cmd_vel, "endpoint_gid", None)
            if self_gid is None and hasattr(self.pub_cmd_vel, "handle"):
                self_gid = getattr(self.pub_cmd_vel.handle, "endpoint_gid", None)

            foreign_pubs: List[str] = []
            if self_gid is not None:
                for p in publishers:
                    p_gid = getattr(p, "endpoint_gid", None)
                    if p_gid != self_gid:
                        foreign_pubs.append(f"{getattr(p, 'node_name', 'unknown')} (gid={p_gid})")
            else:
                # endpoint_gid not available on rclpy Publisher in Humble.
                # Use unique node name with namespace and ensure exactly one matching endpoint.
                my_name = self.node.get_name()
                my_ns = self.node.get_namespace()
                matched_self_count = 0

                for p in publishers:
                    p_name = getattr(p, "node_name", "")
                    p_ns = getattr(p, "node_namespace", "")
                    if p_name == my_name and p_ns.rstrip("/") == my_ns.rstrip("/"):
                        matched_self_count += 1
                        if matched_self_count > 1:
                            # Duplicate node name counts foreign (don't mistake own endpoint)
                            foreign_pubs.append(f"{p_name} (duplicate endpoint)")
                    else:
                        foreign_pubs.append(f"{p_name} ({p_ns})")

                # If our own publisher was not listed at all, fail closed
                if matched_self_count == 0 and len(publishers) > 0:
                    foreign_pubs.append("own endpoint not identified in graph")

            if foreign_pubs:
                return True, f"Foreign /cmd_vel publishers active: {', '.join(foreign_pubs)}"
            return False, None
        except Exception as e:
            # Fail closed on any resolution error
            return True, f"Publisher identity resolution error: {e}"

    def _health_worker(self) -> None:
        """Periodic background health checker (10Hz). Evaluates competing publishers & TF freshness."""
        while self._running:
            start = time.monotonic()
            now = time.monotonic()

            # 1. Native ROS 2 graph inspection for /cmd_vel publishers
            competing, comp_details = self._inspect_cmd_vel_publishers()

            # 2. Query TF2 buffer for map -> base_footprint (or base_link) with transform timestamp freshness
            if self.node is not None and self.tf_buffer is not None:
                try:
                    time_zero = rclpy.time.Time() if HAS_ROS2 else None
                    for target_frame in ("base_footprint", "base_link"):
                        if self.tf_buffer.can_transform("map", target_frame, time_zero):
                            t = self.tf_buffer.lookup_transform("map", target_frame, time_zero)
                            stamp_sec = t.header.stamp.sec + (t.header.stamp.nanosec * 1e-9)
                            clock_now_msg = self.node.get_clock().now().to_msg()
                            clock_now_sec = clock_now_msg.sec + (clock_now_msg.nanosec * 1e-9)
                            tf_age_sec = clock_now_sec - stamp_sec

                            # TF age must be >= 0.0 and < 1.0s (reject negative or stale TF)
                            if 0.0 <= tf_age_sec < 1.0:
                                tr = t.transform.translation
                                rot = t.transform.rotation
                                with self._lock:
                                    self._pose_x = tr.x
                                    self._pose_y = tr.y
                                    self._pose_yaw = quaternion_to_yaw(rot.x, rot.y, rot.z, rot.w)
                                    self._pose_frame = "map"
                                    self._pose_stamp = now
                                    self._last_tf_stamp = stamp_sec
                                break
                except Exception:
                    pass

            with self._lock:
                self._competing_publisher_detected = competing
                self._competing_details = comp_details

            # Evaluate stack readiness and synchronously notify on health drop
            self.evaluate_readiness()

            elapsed = time.monotonic() - start
            time.sleep(max(0.01, 0.1 - elapsed))

    def _on_odom(self, msg: Any) -> None:
        with self._lock:
            now = time.monotonic()
            if now < self._transition_barrier_stamp:
                return
            self._last_odom_time = now
            # Use odom pose only when fresh TF map pose is not available
            if (now - self._pose_stamp > 1.0) or self._pose_frame != "map":
                pos = msg.pose.pose.position
                ori = msg.pose.pose.orientation
                self._pose_x = pos.x
                self._pose_y = pos.y
                self._pose_yaw = quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w)
                self._pose_frame = "odom"
                self._pose_stamp = now

    def _on_raw_odom(self, msg: Any) -> None:
        with self._lock:
            now = time.monotonic()
            if now < self._transition_barrier_stamp:
                return
            if (now - self._last_odom_time > 1.0) and (now - self._pose_stamp > 1.0):
                pos = msg.pose.pose.position
                ori = msg.pose.pose.orientation
                self._pose_x = pos.x
                self._pose_y = pos.y
                self._pose_yaw = quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w)
                self._pose_frame = "odom"
                self._pose_stamp = now

    def _on_map(self, msg: Any) -> None:
        with self._lock:
            if time.monotonic() < self._transition_barrier_stamp:
                return
        try:
            import numpy as np
            import cv2

            w = msg.info.width
            h = msg.info.height
            res = msg.info.resolution
            ox = msg.info.origin.position.x
            oy = msg.info.origin.position.y
            oq = msg.info.origin.orientation
            origin_yaw = quaternion_to_yaw(oq.x, oq.y, oq.z, oq.w)

            data = np.array(msg.data, dtype=np.int8).reshape((h, w))
            rgba = np.zeros((h, w, 4), dtype=np.uint8)

            rgba[data == 0] = [40, 40, 40, 200]
            wall_mask = data > 50
            rgba[wall_mask] = [255, 200, 0, 255]

            rgba = np.flipud(rgba)
            ret, buf = cv2.imencode(".png", rgba, [cv2.IMWRITE_PNG_COMPRESSION, 2])
            if ret:
                with self._lock:
                    now = time.monotonic()
                    self._last_map_time = now
                    self._map_meta = {
                        "available": True,
                        "width": int(w),
                        "height": int(h),
                        "resolution": float(res),
                        "origin": [float(ox), float(oy), round(origin_yaw, 3)],
                        "seq": self._map_seq + 1,
                        "age_s": 0.0,
                    }
                    self._map_png = buf.tobytes()
                    self._map_seq += 1
                    self._map_stamp = now
        except Exception:
            pass

    def get_pose(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            if self._pose_stamp == 0.0:
                return None
            return {
                "x": round(self._pose_x, 3),
                "y": round(self._pose_y, 3),
                "yaw": round(self._pose_yaw, 3),
                "frame": self._pose_frame,
                "age_s": round(time.monotonic() - self._pose_stamp, 2),
            }

    def get_map_meta(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            if not self._map_meta or self._map_stamp == 0.0:
                return None
            meta = dict(self._map_meta)
            meta["age_s"] = round(time.monotonic() - self._map_stamp, 2)
            return meta

    def get_map_png(self) -> Optional[bytes]:
        with self._lock:
            return self._map_png

    def is_connected(self) -> bool:
        if self.dry_run:
            with self._lock:
                return self._dry_run_ros_ok
        return self._ros_connected

    def is_stack_ready(self) -> bool:
        with self._lock:
            return self._stack_ready

    def check_competing_publisher(self) -> Tuple[bool, Optional[str]]:
        if self.dry_run:
            with self._lock:
                return self._competing_publisher_detected, self._competing_details
        with self._lock:
            return self._competing_publisher_detected, self._competing_details

    def shutdown(self) -> None:
        """
        Orderly shutdown:
        1. Set running flag to False.
        2. Publish zero twist if real ROS.
        3. Shutdown executor to wake and stop spin worker.
        4. Join all background threads (pub_thread, health_thread, spin_thread).
        5. Destroy node after all threads are cleanly joined.
        """
        self._running = False

        if not self.dry_run and self.pub_cmd_vel is not None:
            try:
                stop_msg = Twist()
                self.pub_cmd_vel.publish(stop_msg)
            except Exception:
                pass

        if self.executor is not None:
            try:
                self.executor.shutdown()
            except Exception:
                pass

        # Join worker threads before destroying node
        for th in [self.pub_thread, self.health_thread, self.spin_thread]:
            if th is not None and th.is_alive():
                try:
                    th.join(timeout=1.0)
                except Exception:
                    pass

        if self.node is not None:
            try:
                self.node.destroy_node()
            except Exception:
                pass
