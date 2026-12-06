"""
Production ROS 2 Bridge for AGV Mecanum Web SCADA (FastAPI + rclpy Humble).
Integrates real hardware ROS 2 topics on Raspberry Pi 4 (CycloneDDS ROS_DOMAIN_ID=42).

Subscribes to:
- /odometry/filtered & /wheel/odom_raw (nav_msgs/msg/Odometry): X, Y, Yaw, Vx, Vy, Wz
- /amcl_pose (geometry_msgs/msg/PoseWithCovarianceStamped): AMCL Global Warehouse Pose
- /scan (sensor_msgs/msg/LaserScan): RPLIDAR C1 Front Obstacle & Min Distance
- /imu/data_raw (sensor_msgs/msg/Imu): IMU BNO055 Orientation

Publishes to:
- /cmd_vel (geometry_msgs/msg/Twist): Real-time Mecanum 4-wheel velocity commands
- /goal_pose (geometry_msgs/msg/PoseStamped): Nav2 2D Navigation Goals (Touch-to-Go)

Features:
- Dedicated background rclpy MultiThreadedExecutor thread.
- Mecanum Inverse Kinematics (Lx=0.080m, Ly=0.095m, R=0.0394m) for RPM monitoring.
- E-Stop Safety Interlock: Zero-velocity continuous broadcast.
- Zero-downtime fallback: runs in simulation/mock mode if ROS 2 is not present (e.g. Windows unit tests).
"""

import math
import os
import threading
import time
from typing import Any, Dict, Optional, Tuple

try:
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import LaserScan, Imu
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False


def _quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Converts quaternion (x, y, z, w) to 2D heading yaw in radians."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class ROS2Bridge:
    _instance: Optional["ROS2Bridge"] = None
    _lock = threading.Lock()

    def __init__(self):
        self.is_estop = False
        self.nav2_status = "IDLE"
        self.current_floor_profile = "san_gym"

        # Telemetry state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.rpm = {"fl": 0.0, "fr": 0.0, "rl": 0.0, "rr": 0.0}
        self.battery_voltage = 12.2
        self.imu_yaw = 0.0
        self.lidar_min_dist = 1.45
        self.lidar_points = []
        self.low_battery_count = 0
        self.current_goal: Optional[Tuple[float, float, float]] = None

        # Digital Twin & Actuator (X-Y-Z Lifter & Clamp)
        self.lift_z = 0.2
        self.is_clamped = False

        # Live SLAM Mapping Cache
        self.live_map_meta: Optional[Dict[str, Any]] = None
        self.live_map_png: Optional[bytes] = None
        self.live_map_seq: int = 0

        self._state_lock = threading.Lock()
        self.ros_node: Optional[Any] = None
        self.pub_cmd_vel: Optional[Any] = None
        self.pub_goal_pose: Optional[Any] = None
        self.pub_initial_pose: Optional[Any] = None
        self.executor: Optional[Any] = None
        self.spin_thread: Optional[threading.Thread] = None
        self.is_connected_to_ros = False

        # Physical Constants for Mecanum AGV
        self.lx = 0.080   # Half-wheelbase (m)
        self.ly = 0.095   # Half-track (m)
        self.r = 0.0394   # Wheel radius (m)
        self.lx_ly = self.lx + self.ly

        # Initialize ROS 2 Node if available
        if HAS_ROS2:
            dds_path = os.path.expanduser("~/dds/cyclonedds.xml")
            if "CYCLONEDDS_URI" not in os.environ and os.path.exists(dds_path):
                os.environ["CYCLONEDDS_URI"] = "file://" + dds_path
            os.environ.setdefault("ROS_DOMAIN_ID", "42")
            os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
            self._init_ros2_node()

    @classmethod
    def get_instance(cls) -> "ROS2Bridge":
        with cls._lock:
            if cls._instance is None:
                cls._instance = ROS2Bridge()
            return cls._instance

    def _init_ros2_node(self) -> None:
        """Initializes rclpy node and starts background executor."""
        try:
            if not rclpy.ok():
                rclpy.init(args=None)

            self.ros_node = Node("agv_scada_bridge")

            # QoS profiles
            sensor_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=5
            )
            reliable_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10
            )

            # Publishers
            self.pub_cmd_vel = self.ros_node.create_publisher(Twist, "/cmd_vel", reliable_qos)
            self.pub_goal_pose = self.ros_node.create_publisher(PoseStamped, "/goal_pose", reliable_qos)
            self.pub_initial_pose = self.ros_node.create_publisher(PoseWithCovarianceStamped, "/initialpose", reliable_qos)

            # Subscribers
            self.ros_node.create_subscription(Odometry, "/odometry/filtered", self._on_odom, reliable_qos)
            self.ros_node.create_subscription(Odometry, "/wheel/odom_raw", self._on_raw_odom, sensor_qos)
            self.ros_node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl_pose, reliable_qos)
            self.ros_node.create_subscription(LaserScan, "/scan", self._on_scan, sensor_qos)
            self.ros_node.create_subscription(Imu, "/imu/data_raw", self._on_imu, sensor_qos)
            self.ros_node.create_subscription(OccupancyGrid, "/map", self._on_map_grid, sensor_qos)

            # Start Background MultiThreadedExecutor
            self.executor = MultiThreadedExecutor()
            self.executor.add_node(self.ros_node)
            self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
            self.spin_thread.start()
            self.is_connected_to_ros = True
            self.ros_node.get_logger().info("✓ AGV SCADA ROS 2 Bridge Node initialized and spinning.")
        except Exception as e:
            self.is_connected_to_ros = False
            # Fall back to simulation without halting backend
            print(f"[ROS2Bridge] Warning: ROS 2 node init fallback: {e}")

    # -------------------------------------------------------------------------
    # ROS 2 Callbacks
    # -------------------------------------------------------------------------
    def _on_odom(self, msg: Any) -> None:
        with self._state_lock:
            self.x = msg.pose.pose.position.x
            self.y = msg.pose.pose.position.y
            q = msg.pose.pose.orientation
            self.yaw = _quaternion_to_yaw(q.x, q.y, q.z, q.w)
            self.vx = msg.twist.twist.linear.x
            self.vy = msg.twist.twist.linear.y
            self.wz = msg.twist.twist.angular.z
            self._update_wheel_rpms(self.vx, self.vy, self.wz)

    def _on_raw_odom(self, msg: Any) -> None:
        # If filtered odom is not received, use raw wheel odom as fallback
        with self._state_lock:
            if self.x == 0.0 and self.y == 0.0:
                self.x = msg.pose.pose.position.x
                self.y = msg.pose.pose.position.y
                q = msg.pose.pose.orientation
                self.yaw = _quaternion_to_yaw(q.x, q.y, q.z, q.w)

    def _on_amcl_pose(self, msg: Any) -> None:
        with self._state_lock:
            # Update global position from AMCL localization
            self.x = msg.pose.pose.position.x
            self.y = msg.pose.pose.position.y
            q = msg.pose.pose.orientation
            self.yaw = _quaternion_to_yaw(q.x, q.y, q.z, q.w)

    def _on_scan(self, msg: Any) -> None:
        valid_ranges = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        pts = []
        if getattr(msg, "ranges", None):
            angle_min = getattr(msg, "angle_min", -math.pi)
            angle_inc = getattr(msg, "angle_increment", (2 * math.pi) / max(1, len(msg.ranges)))
            # Downsample to ~120-150 representative obstacle points around 360 degrees
            step = max(1, len(msg.ranges) // 150)
            for i in range(0, len(msg.ranges), step):
                r = msg.ranges[i]
                if msg.range_min < r < msg.range_max and not math.isinf(r) and not math.isnan(r):
                    th = angle_min + i * angle_inc
                    # In robot frame: x is forward, y is left
                    lx = r * math.cos(th)
                    ly = r * math.sin(th)
                    pts.append([round(lx, 2), round(ly, 2)])

        with self._state_lock:
            if valid_ranges:
                self.lidar_min_dist = min(valid_ranges)
            self.lidar_points = pts

    def _on_imu(self, msg: Any) -> None:
        q = msg.orientation
        yaw = _quaternion_to_yaw(q.x, q.y, q.z, q.w)
        with self._state_lock:
            self.imu_yaw = yaw

    def _on_map_grid(self, msg: Any) -> None:
        """Processes dynamic live map from SLAM Toolbox and converts to Cyber RGBA PNG."""
        try:
            import numpy as np
            import cv2
            w = msg.info.width
            h = msg.info.height
            res = msg.info.resolution
            ox = msg.info.origin.position.x
            oy = msg.info.origin.position.y

            data = np.array(msg.data, dtype=np.int8).reshape((h, w))
            rgba = np.zeros((h, w, 4), dtype=np.uint8)

            # Free space (0): dark navy floor
            rgba[data == 0] = [42, 23, 15, 170]
            # Occupied (100): Cyber Cyan glowing walls
            wall_mask = (data > 50)
            rgba[wall_mask] = [255, 240, 0, 255]
            # Halo for walls
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
            wall_halo = cv2.dilate(wall_mask.astype(np.uint8), kernel) > 0
            rgba[wall_halo & ~wall_mask] = [200, 160, 0, 85]

            # Invert vertically to match image coordinates
            rgba = np.flipud(rgba)

            ret, buf = cv2.imencode(".png", rgba, [cv2.IMWRITE_PNG_COMPRESSION, 2])
            if ret:
                with self._state_lock:
                    self.live_map_meta = {
                        "id": "live_slam",
                        "name": "BẢN ĐỒ SLAM ĐANG QUÉT (LIVE SCANNING)",
                        "width": w,
                        "height": h,
                        "resolution": res,
                        "origin": [ox, oy, 0.0],
                        "seq": self.live_map_seq + 1,
                    }
                    self.live_map_png = buf.tobytes()
                    self.live_map_seq += 1
        except Exception:
            pass

    def send_initial_pose(self, x: float, y: float, yaw: float) -> bool:
        """Publishes 2D Pose Estimate to /initialpose for AMCL localization (RViz2 feature)."""
        with self._state_lock:
            self.x = float(x)
            self.y = float(y)
            self.yaw = float(yaw)

            if self.pub_initial_pose is not None and HAS_ROS2 and self.ros_node is not None:
                pose_msg = PoseWithCovarianceStamped()
                pose_msg.header.frame_id = "map"
                pose_msg.header.stamp = self.ros_node.get_clock().now().to_msg()
                pose_msg.pose.pose.position.x = float(x)
                pose_msg.pose.pose.position.y = float(y)
                pose_msg.pose.pose.position.z = 0.0

                # Quaternion from yaw
                pose_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
                pose_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

                # Standard AMCL covariance (0.25m position variance, 0.068 rad heading variance)
                cov = [0.0] * 36
                cov[0] = 0.25   # X var
                cov[7] = 0.25   # Y var
                cov[35] = 0.068 # Yaw var
                pose_msg.pose.covariance = cov

                self.pub_initial_pose.publish(pose_msg)
                return True
            return True

    # -------------------------------------------------------------------------
    # Telemetry & Kinematics
    # -------------------------------------------------------------------------
    def _update_wheel_rpms(self, vx: float, vy: float, wz: float) -> None:
        rad_to_rpm = 60.0 / (2.0 * math.pi)
        w_fl = (vx - vy - self.lx_ly * wz) / self.r
        w_fr = (vx + vy + self.lx_ly * wz) / self.r
        w_rl = (vx + vy - self.lx_ly * wz) / self.r
        w_rr = (vx - vy + self.lx_ly * wz) / self.r

        self.rpm = {
            "fl": w_fl * rad_to_rpm,
            "fr": w_fr * rad_to_rpm,
            "rl": w_rl * rad_to_rpm,
            "rr": w_rr * rad_to_rpm,
        }

    def get_telemetry(self) -> Dict[str, Any]:
        with self._state_lock:
            return {
                "x": round(self.x, 3),
                "y": round(self.y, 3),
                "yaw": round(self.yaw, 3),
                "vx": round(self.vx, 3),
                "vy": round(self.vy, 3),
                "wz": round(self.wz, 3),
                "rpm": {k: round(v, 1) for k, v in self.rpm.items()},
                "battery_voltage": round(self.battery_voltage, 2),
                "imu_yaw": round(self.imu_yaw, 2),
                "lidar_min_dist": round(self.lidar_min_dist, 2),
                "lidar_points": self.lidar_points,
                "nav2_status": self.nav2_status,
                "is_estop": self.is_estop,
                "floor_profile": self.current_floor_profile,
                "ros2_connected": self.is_connected_to_ros,
                "lift_z": round(self.lift_z, 2),
                "is_clamped": self.is_clamped,
            }

    def set_actuator(self, lift_z: Optional[float] = None, is_clamped: Optional[bool] = None) -> None:
        with self._state_lock:
            if lift_z is not None:
                self.lift_z = max(0.0, min(1.0, float(lift_z)))
            if is_clamped is not None:
                self.is_clamped = bool(is_clamped)

    def send_velocity(self, vx: float, vy: float, wz: float) -> None:
        with self._state_lock:
            if self.is_estop:
                # E-stop is active: publish zero velocity to ROS 2 if available
                if self.pub_cmd_vel is not None and HAS_ROS2:
                    twist = Twist()
                    self.pub_cmd_vel.publish(twist)
                return

            # Safety clamping for Mecanum chassis
            self.vx = max(-0.50, min(0.50, vx))
            self.vy = max(-0.50, min(0.50, vy))
            self.wz = max(-1.50, min(1.50, wz))

            self._update_wheel_rpms(self.vx, self.vy, self.wz)

            # Publish real Twist to ROS 2 topic /cmd_vel
            if self.pub_cmd_vel is not None and HAS_ROS2:
                twist = Twist()
                twist.linear.x = float(self.vx)
                twist.linear.y = float(self.vy)
                twist.angular.z = float(self.wz)
                self.pub_cmd_vel.publish(twist)

    def emergency_stop(self) -> None:
        with self._state_lock:
            self.is_estop = True
            self.vx = 0.0
            self.vy = 0.0
            self.wz = 0.0
            self.rpm = {"fl": 0.0, "fr": 0.0, "rl": 0.0, "rr": 0.0}
            if self.nav2_status in ("NAVIGATING", "NAVIGATING_TO_DOCK"):
                self.nav2_status = "CANCELED"

            # Publish zero Twist immediately to stop physical wheels
            if self.pub_cmd_vel is not None and HAS_ROS2:
                self.pub_cmd_vel.publish(Twist())

    def reset_estop(self) -> None:
        with self._state_lock:
            self.is_estop = False

    def navigate_to(self, x: float, y: float, yaw: float) -> bool:
        with self._state_lock:
            if self.is_estop:
                return False
            self.current_goal = (x, y, yaw)
            self.nav2_status = "NAVIGATING"

            # Publish Nav2 Goal Pose to ROS 2
            if self.pub_goal_pose is not None and HAS_ROS2 and self.ros_node is not None:
                goal_msg = PoseStamped()
                goal_msg.header.frame_id = "map"
                goal_msg.header.stamp = self.ros_node.get_clock().now().to_msg()
                goal_msg.pose.position.x = float(x)
                goal_msg.pose.position.y = float(y)
                goal_msg.pose.orientation.z = math.sin(yaw / 2.0)
                goal_msg.pose.orientation.w = math.cos(yaw / 2.0)
                self.pub_goal_pose.publish(goal_msg)
            return True

    def cancel_navigation(self) -> bool:
        with self._state_lock:
            self.current_goal = None
            self.nav2_status = "IDLE"
            self.vx = 0.0
            self.vy = 0.0
            self.wz = 0.0
            if self.pub_cmd_vel is not None and HAS_ROS2:
                self.pub_cmd_vel.publish(Twist())
            return True

    def navigate_to_dock(self, dock_pose: Tuple[float, float, float]) -> bool:
        with self._state_lock:
            if self.is_estop:
                return False
            self.current_goal = dock_pose
            self.nav2_status = "NAVIGATING_TO_DOCK"
            if self.pub_goal_pose is not None and HAS_ROS2 and self.ros_node is not None:
                x, y, yaw = dock_pose
                goal_msg = PoseStamped()
                goal_msg.header.frame_id = "map"
                goal_msg.header.stamp = self.ros_node.get_clock().now().to_msg()
                goal_msg.pose.position.x = float(x)
                goal_msg.pose.position.y = float(y)
                goal_msg.pose.orientation.z = math.sin(yaw / 2.0)
                goal_msg.pose.orientation.w = math.cos(yaw / 2.0)
                self.pub_goal_pose.publish(goal_msg)
            return True

    def set_battery_voltage(self, voltage: float) -> None:
        with self._state_lock:
            self.battery_voltage = voltage
            if self.battery_voltage < 10.8:
                self.low_battery_count += 1
                if self.low_battery_count >= 3 and self.nav2_status != "NAVIGATING_TO_DOCK":
                    self.nav2_status = "NAVIGATING_TO_DOCK"
            else:
                self.low_battery_count = 0
