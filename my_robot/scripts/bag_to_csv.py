#!/usr/bin/env python3
"""
BAG_TO_CSV.PY — Trich xuat du lieu tu ros2 bag (/odom, /cmd_vel, /tracking_error) ra CSV
giup tach viec ghi log ra khoi luong dieu khien thoi gian thuc (Pha 2).

Vi du su dung:
  1. Ghi bag khi chay thi nghiem:
     ros2 bag record /odom /cmd_vel /tracking_error /tf /clock -o bags/circle_linear
  2. Chuyen bag sang CSV tuong thich voi plot_results.py:
     python3 scripts/bag_to_csv.py bags/circle_linear --mode tracking --trajectory circle --controller linear
     python3 scripts/bag_to_csv.py bags/goto_pose --mode go_to_goal --gtg-mode pose --goal-x 3.0 --goal-y 2.0
"""
import argparse
import math
import os
import sys
from typing import List, Optional, Tuple

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from my_robot.kinematics import inverse_kinematics, kanayama_err, quat_to_yaw
from my_robot.logging_utils import resolve_results_dir, write_csv_if_nonempty
from my_robot.trajectories import get_trajectory_duration, get_trajectory_point


def detect_storage_id(bag_path: str) -> str:
    """Tu dong nhan dien storage_id ('sqlite3' hoac 'mcap') tu metadata.yaml."""
    meta_path = os.path.join(bag_path, 'metadata.yaml')
    if os.path.isfile(meta_path):
        with open(meta_path, 'r', encoding='utf-8') as f:
            for line in f:
                if 'storage_identifier:' in line:
                    return line.split(':', 1)[1].strip().strip('"\'')
    return 'sqlite3'


def read_bag_records(bag_path: str) -> Tuple[List[Tuple[float, float, float, float]], List[Tuple[float, float, float]]]:
    """Doc /odom va /cmd_vel tu ROS 2 bag."""
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as exc:
        raise RuntimeError(
            "Thieu thu vien doc ROS 2 bag (rosbag2_py/rclpy/rosidl_runtime_py). "
            "Hay source /opt/ros/humble/setup.bash va cai ros-humble-rosbag2-py."
        ) from exc

    reader = rosbag2_py.SequentialReader()
    storage_id = detect_storage_id(bag_path)
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr',
    )
    reader.open(storage_options, converter_options)

    type_map = {info.name: info.type for info in reader.get_all_topics_and_types()}
    msg_classes = {name: get_message(t) for name, t in type_map.items() if name in ('/odom', '/cmd_vel')}

    odom_samples: List[Tuple[float, float, float, float]] = []
    cmd_samples: List[Tuple[float, float, float]] = []

    while reader.has_next():
        topic, data, timestamp_ns = reader.read_next()
        if topic not in msg_classes:
            continue
        msg = deserialize_message(data, msg_classes[topic])
        if topic == '/odom':
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            t_sec = (stamp_ns if stamp_ns > 0 else timestamp_ns) * 1e-9
            pos = msg.pose.pose.position
            ori = msg.pose.pose.orientation
            odom_samples.append((t_sec, float(pos.x), float(pos.y), quat_to_yaw(ori.x, ori.y, ori.z, ori.w)))
        elif topic == '/cmd_vel':
            cmd_samples.append((timestamp_ns * 1e-9, float(msg.linear.x), float(msg.angular.z)))

    return odom_samples, cmd_samples


def match_latest_cmd(t_sec: float, cmd_samples: List[Tuple[float, float, float]], idx: int) -> Tuple[float, float, int]:
    """Tim lenh /cmd_vel gan nhat truoc hoac tai thoi diem t_sec."""
    while idx + 1 < len(cmd_samples) and cmd_samples[idx + 1][0] <= t_sec:
        idx += 1
    if not cmd_samples:
        return 0.0, 0.0, idx
    _, v_cmd, w_cmd = cmd_samples[idx]
    return v_cmd, w_cmd, idx


def export_tracking_csv(
    odom_samples: List[Tuple[float, float, float, float]],
    cmd_samples: List[Tuple[float, float, float]],
    trajectory: str,
    controller: str,
    out_dir: str,
    r: float,
    L: float,
    v_max: float,
    w_max: float,
) -> Optional[str]:
    if not odom_samples:
        return None
    T_end = get_trajectory_duration(trajectory)
    t0 = odom_samples[0][0]
    cmd_idx = 0
    rows = []

    for t_raw, x, y, phi in odom_samples:
        t = t_raw - t0
        if t < 0.0 or t > T_end:
            continue
        v_cmd, w_cmd, cmd_idx = match_latest_cmd(t_raw, cmd_samples, cmd_idx)
        pt = get_trajectory_point(trajectory, t)
        ex, ey, ephi, ed = kanayama_err(pt['xr'], pt['yr'], pt['phir'], x, y, phi)
        wR, wL, v_sat, w_sat = inverse_kinematics(v_cmd, w_cmd, r=r, L=L, v_max=v_max, w_max=w_max)
        rows.append([
            t, x, y, phi,
            pt['xr'], pt['yr'], pt['phir'], pt['vr'], pt['wr'],
            ex, ey, ephi, ed,
            v_sat, w_sat, wL, wR,
        ])

    csv_path = os.path.join(out_dir, f'{trajectory}_{controller}.csv')
    headers = [
        't', 'x', 'y', 'phi',
        'xr', 'yr', 'phir', 'vr', 'wr',
        'ex', 'ey', 'ephi', 'ed',
        'v_cmd', 'w_cmd', 'wL', 'wR',
    ]
    return csv_path if write_csv_if_nonempty(csv_path, headers, rows) else None


def export_go_to_goal_csv(
    odom_samples: List[Tuple[float, float, float, float]],
    cmd_samples: List[Tuple[float, float, float]],
    gtg_mode: str,
    goal_x: float,
    goal_y: float,
    goal_phi: float,
    out_dir: str,
) -> Optional[str]:
    if not odom_samples:
        return None
    t0 = odom_samples[0][0]
    cmd_idx = 0
    rows = []

    for t_raw, x, y, phi in odom_samples:
        t = t_raw - t0
        v_cmd, w_cmd, cmd_idx = match_latest_cmd(t_raw, cmd_samples, cmd_idx)
        dist = math.hypot(goal_x - x, goal_y - y)
        rows.append([t, x, y, phi, goal_x, goal_y, goal_phi, dist, v_cmd, w_cmd])

    csv_path = os.path.join(out_dir, f'goto_{gtg_mode}.csv')
    headers = ['t', 'x', 'y', 'phi', 'goal_x', 'goal_y', 'goal_phi', 'dist', 'v_cmd', 'w_cmd']
    return csv_path if write_csv_if_nonempty(csv_path, headers, rows) else None


def main():
    parser = argparse.ArgumentParser(description='Chuyen doi ROS 2 bag sang CSV tuong thich plot_results.py')
    parser.add_argument('bag_path', help='Duong dan thu muc ros2 bag')
    parser.add_argument('--mode', choices=['tracking', 'go_to_goal'], required=True)
    parser.add_argument('--trajectory', default='circle', choices=['circle', 'figure8'])
    parser.add_argument('--controller', default='linear', choices=['linear', 'lyapunov', 'fuzzy'])
    parser.add_argument('--gtg-mode', default='pose', choices=['position', 'pose'])
    parser.add_argument('--goal-x', type=float, default=3.0)
    parser.add_argument('--goal-y', type=float, default=2.0)
    parser.add_argument('--goal-phi', type=float, default=0.0)
    parser.add_argument('--output-dir', default='', help='Thu muc luu CSV (mac dinh ./results)')
    parser.add_argument('--r', type=float, default=0.10)
    parser.add_argument('--L', type=float, default=0.50)
    parser.add_argument('--v-max', type=float, default=0.80)
    parser.add_argument('--w-max', type=float, default=3.00)
    args = parser.parse_args()

    odom_samples, cmd_samples = read_bag_records(args.bag_path)
    out_dir = resolve_results_dir(args.output_dir)

    if args.mode == 'tracking':
        out_path = export_tracking_csv(
            odom_samples, cmd_samples,
            args.trajectory, args.controller, out_dir,
            args.r, args.L, args.v_max, args.w_max,
        )
    else:
        out_path = export_go_to_goal_csv(
            odom_samples, cmd_samples,
            args.gtg_mode, args.goal_x, args.goal_y, args.goal_phi, out_dir,
        )

    if out_path:
        print(f"[OK] Da xuat CSV tu rosbag vao: {out_path}")
    else:
        print("[Canh bao] Khong co mau /odom trong bag de xuat CSV.")


if __name__ == '__main__':
    main()

