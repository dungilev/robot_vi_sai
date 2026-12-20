"""
ROS_UTILS.PY — Lop nen Node va cac ham tien ich dung chung cho ROS 2 Nodes.
"""
import math
import os
from typing import Any, Dict, List, Sequence, Tuple, Type

import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion, Twist, Vector3
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from .kinematics import quat_to_yaw
from .logging_utils import resolve_results_dir, write_csv_if_nonempty


def latched_qos(depth: int = 1) -> QoSProfile:
    """QoS Transient Local giup RViz nhan duoc /reference_path ke ca khi mo sau node."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """Chuyen goc yaw (rad) thanh geometry_msgs/Quaternion (quay quanh truc Z)."""
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def make_pose_stamped(
    x: float,
    y: float,
    yaw: float,
    stamp,
    frame_id: str = 'odom',
) -> PoseStamped:
    """Tao geometry_msgs/PoseStamped 2D tren mat phang XY."""
    pose = PoseStamped()
    pose.header.stamp = stamp
    pose.header.frame_id = frame_id
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation = yaw_to_quaternion(yaw)
    return pose


def build_path_msg(poses: Sequence[PoseStamped], stamp, frame_id: str = 'odom') -> Path:
    """Dong goi danh sach PoseStamped thanh nav_msgs/Path."""
    path = Path()
    path.header.stamp = stamp
    path.header.frame_id = frame_id
    path.poses = list(poses)
    return path


def extract_odom_2d(msg: Odometry) -> Tuple[float, float, float]:
    """Trich xuat (x, y, phi) tu thong diep nav_msgs/Odometry."""
    pos = msg.pose.pose.position
    ori = msg.pose.pose.orientation
    return float(pos.x), float(pos.y), quat_to_yaw(ori.x, ori.y, ori.z, ori.w)


def _cast_param(value: Any, default: Any) -> Any:
    if isinstance(default, bool):
        return bool(value)
    if isinstance(default, float):
        return float(value)
    if isinstance(default, int):
        return int(value)
    if isinstance(default, str):
        return str(value)
    if isinstance(default, list):
        return [float(v) for v in value]
    return value


class BaseDiffDriveNode(Node):
    """Lop nen chung cho cac Node dieu khien robot vi sai (odom, cmd_vel, Path, error, CSV)."""

    COMMON_DEFAULTS: Dict[str, Any] = {
        'r': 0.10,
        'L': 0.50,
        'v_max': 0.80,
        'w_max': 3.00,
        'Ts': 0.033,
        'enable_csv_log': True,
        'output_dir': '',
        'shutdown_on_finish': False,
        'path_publish_dt': 0.10,
    }

    def __init__(self, node_name: str, extra_defaults: Dict[str, Any]):
        super().__init__(node_name)

        defaults = {**self.COMMON_DEFAULTS, **extra_defaults}
        for key, default in defaults.items():
            self.declare_parameter(key, default)
            setattr(self, key, _cast_param(self.get_parameter(key).value, default))

        if self.Ts <= 0.0 or self.v_max <= 0.0 or self.w_max <= 0.0:
            raise ValueError("Ts, v_max va w_max phai lon hon 0.")

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_phi = 0.0
        self.current_v = 0.0
        self.current_w = 0.0
        self.odom_received = False
        self.should_exit = False
        self.wait_count = 0

        self.finished = False
        self.stop_burst_remaining = 0
        self.last_log_time = -1.0
        self.last_path_time = -1.0
        self.log_data: List[List[float]] = []
        self.actual_poses: List[PoseStamped] = []
        self.start_time = None
        self.csv_saved = False

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.ref_path_pub = self.create_publisher(Path, '/reference_path', latched_qos(1))
        self.actual_path_pub = self.create_publisher(Path, '/actual_path', 10)
        self.err_pub = self.create_publisher(Vector3, '/tracking_error', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.timer = self.create_timer(self.Ts, self._on_timer)

    def reset_mission(self) -> None:
        """Dat lai trang thai nhiem vu de chay luot moi."""
        self.finished = False
        self.stop_burst_remaining = 0
        self.last_log_time = -1.0
        self.last_path_time = -1.0
        self.log_data.clear()
        self.actual_poses.clear()
        self.start_time = None
        self.csv_saved = False

    def publish_reference_path(self) -> None:
        """Lop con ghi de de xuat quy dao tham chieu len /reference_path."""

    def csv_spec(self) -> Tuple[str, Sequence[str]]:
        """Lop con tra ve (ten_file_csv, danh_sach_cot)."""
        raise NotImplementedError

    def step_control(self, t: float, stamp) -> None:
        """Lop con thuc thi mot buoc dieu khien tai thoi diem t."""
        raise NotImplementedError

    def odom_callback(self, msg: Odometry) -> None:
        self.current_x, self.current_y, self.current_phi = extract_odom_2d(msg)
        self.current_v = float(msg.twist.twist.linear.x)
        self.current_w = float(msg.twist.twist.angular.z)
        if not self.odom_received:
            self.odom_received = True
            self.publish_reference_path()
            self.get_logger().info(
                f"[KET NOI GAZEBO THANH CONG] /odom ban dau: "
                f"x={self.current_x:.3f}, y={self.current_y:.3f}, phi={self.current_phi:.3f} rad."
            )

    def _on_timer(self) -> None:
        if not self.odom_received:
            self.wait_count += 1
            ticks_per_sec = max(1, int(round(1.0 / self.Ts)))
            if self.wait_count % ticks_per_sec == 0:
                self.get_logger().info("Dang cho robot spawn vao Gazebo de nhan /odom...")
            return

        if self.finished:
            if self.stop_burst_remaining > 0:
                self.cmd_pub.publish(Twist())
                self.stop_burst_remaining -= 1
            elif self.shutdown_on_finish:
                self.should_exit = True
            return

        clock_now = self.get_clock().now()
        now = clock_now.nanoseconds * 1e-9
        if self.start_time is None:
            self.start_time = now
        self.step_control(now - self.start_time, clock_now.to_msg())

    def publish_cmd_vel(self, v_cmd: float, w_cmd: float) -> None:
        twist = Twist()
        twist.linear.x = float(v_cmd)
        twist.angular.z = float(w_cmd)
        self.cmd_pub.publish(twist)

    def publish_error(self, x: float, y: float, z: float) -> None:
        vec = Vector3()
        vec.x = float(x)
        vec.y = float(y)
        vec.z = float(z)
        self.err_pub.publish(vec)

    def record_actual_path(self, t: float, stamp, force: bool = False, max_points: int = 2000) -> None:
        if not force and self.last_path_time >= 0.0 and (t - self.last_path_time) < self.path_publish_dt:
            return
        self.last_path_time = t
        self.actual_poses.append(make_pose_stamped(self.current_x, self.current_y, self.current_phi, stamp))
        if len(self.actual_poses) > max_points:
            del self.actual_poses[0]
        self.actual_path_pub.publish(build_path_msg(self.actual_poses, stamp))

    def should_log_status(self, t: float, interval: float = 1.0) -> bool:
        if self.last_log_time < 0.0 or (t - self.last_log_time) >= interval:
            self.last_log_time = t
            return True
        return False

    def complete_mission(self, t: float, stamp, message: str) -> None:
        self.cmd_pub.publish(Twist())
        self.finished = True
        self.stop_burst_remaining = 4
        self.record_actual_path(t, stamp, force=True)
        self.get_logger().info(message)
        self.save_csv()

    def save_csv(self) -> None:
        if not self.enable_csv_log or self.csv_saved or not self.log_data:
            return
        try:
            filename, headers = self.csv_spec()
            csv_path = os.path.join(resolve_results_dir(self.output_dir), filename)
            if write_csv_if_nonempty(csv_path, headers, self.log_data):
                self.csv_saved = True
                self.get_logger().info(f"Da luu {len(self.log_data)} dong du lieu vao: {csv_path}")
        except Exception as exc:
            self.get_logger().warn(f"Khong the luu CSV: {exc}")


def run_node(node_cls: Type[BaseDiffDriveNode], args=None) -> None:
    """Khoi tao, spin va don dep ROS 2 Node chuan."""
    rclpy.init(args=args)
    node = node_cls()
    try:
        while rclpy.ok() and not node.should_exit:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_csv()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
