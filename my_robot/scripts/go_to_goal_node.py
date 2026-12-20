#!/usr/bin/env python3
"""
GO_TO_GOAL_NODE.PY — Node dieu khien robot den diem dich (Do an 3)
Ho tro:
  - Mode 'position': Go-to-Position (Eq. 3.13) — den vi tri, khong yeu cau huong
  - Mode 'pose'    : Go-to-Pose (Eq. 3.15) — den dung vi tri va can chinh huong dich
  - Topic quan sat : /reference_path, /actual_path (nav_msgs/Path), /tracking_error (Vector3)
  - Nhan dich dong : /goal_pose (PoseStamped tu RViz 2D Goal Pose)
"""
from typing import Any, Dict, List, Tuple

from geometry_msgs.msg import PoseStamped

from my_robot.controllers import ctrl_go_to_goal
from my_robot.kinematics import inverse_kinematics, quat_to_yaw
from my_robot.ros_utils import (
    BaseDiffDriveNode,
    build_path_msg,
    make_pose_stamped,
    run_node,
)


class GoToGoalNode(BaseDiffDriveNode):
    """Node dieu khien robot di chuyen den diem/huong muc tieu."""

    DEFAULTS: Dict[str, Any] = {
        'goal_x': 3.0,
        'goal_y': 2.0,
        'goal_phi': 0.0,
        'mode': 'pose',
        'r_shift': 0.30,
        'goal_tol': 0.02,
        'phi_tol': 0.05,
        'k_v_gtg': 0.8,
        'k_w_pos': 3.5,
        'k_w_pose': 4.0,
        'k_phi_align': 2.5,
        'enable_goal_pose_sub': True,
    }

    def __init__(self) -> None:
        super().__init__('go_to_goal_node', self.DEFAULTS)
        if self.mode not in ('position', 'pose'):
            raise ValueError(f"Tham so mode='{self.mode}' khong hop le (chi ho tro 'position' hoac 'pose').")

        self.aligning_heading = False
        if self.enable_goal_pose_sub:
            self.goal_sub = self.create_subscription(
                PoseStamped, '/goal_pose', self.goal_pose_callback, 10
            )

        self.get_logger().info(
            f"=== KHOI DONG GO-TO-GOAL: Mode='{self.mode}', "
            f"Dich=({self.goal_x:.2f}, {self.goal_y:.2f}, {self.goal_phi:.2f} rad), Ts={self.Ts}s ==="
        )

    def csv_spec(self) -> Tuple[str, List[str]]:
        return (
            f'goto_{self.mode}.csv',
            ['t', 'x', 'y', 'phi', 'goal_x', 'goal_y', 'goal_phi', 'dist', 'v_cmd', 'w_cmd', 'v_act', 'w_act'],
        )

    def publish_reference_path(self) -> None:
        stamp = self.get_clock().now().to_msg()
        sx = self.current_x if self.odom_received else 0.0
        sy = self.current_y if self.odom_received else 0.0
        sphi = self.current_phi if self.odom_received else 0.0
        poses = [
            make_pose_stamped(sx, sy, sphi, stamp),
            make_pose_stamped(self.goal_x, self.goal_y, self.goal_phi, stamp),
        ]
        self.ref_path_pub.publish(build_path_msg(poses, stamp))

    def goal_pose_callback(self, msg: PoseStamped) -> None:
        frame = msg.header.frame_id.strip()
        if frame and frame not in ('odom', 'map'):
            self.get_logger().warn(f"Nhan /goal_pose trong frame '{frame}', he thong dang dung frame 'odom'.")

        ori = msg.pose.orientation
        self.goal_x = float(msg.pose.position.x)
        self.goal_y = float(msg.pose.position.y)
        self.goal_phi = quat_to_yaw(ori.x, ori.y, ori.z, ori.w)

        self.reset_mission()
        self.aligning_heading = False
        self.publish_reference_path()
        self.get_logger().info(
            f"[MUC TIEU MOI TU /goal_pose] Dich=({self.goal_x:.2f}, {self.goal_y:.2f}, {self.goal_phi:.2f} rad)"
        )

    def step_control(self, t: float, stamp) -> None:
        res = ctrl_go_to_goal(
            self.current_x, self.current_y, self.current_phi,
            self.goal_x, self.goal_y, self.goal_phi,
            mode=self.mode, r_shift=self.r_shift,
            goal_tol=self.goal_tol, phi_tol=self.phi_tol,
            k_v=self.k_v_gtg, k_w_pos=self.k_w_pos,
            k_w_pose=self.k_w_pose, k_phi_align=self.k_phi_align,
            aligning_heading=self.aligning_heading,
        )
        self.aligning_heading = res.aligning_heading
        self.publish_error(res.dist, res.angle_err, res.heading_err)

        if res.reached:
            self.log_data.append([
                t, self.current_x, self.current_y, self.current_phi,
                self.goal_x, self.goal_y, self.goal_phi,
                res.dist, 0.0, 0.0,
                self.current_v, self.current_w,
            ])
            self.complete_mission(
                t, stamp,
                f"[HOAN THANH] Robot da den dich: x={self.current_x:.3f}, y={self.current_y:.3f}, "
                f"phi={self.current_phi:.3f} rad (lech goc {res.heading_err:.3f} rad) sau {t:.2f}s!",
            )
            return

        _, _, v_cmd, w_cmd = inverse_kinematics(
            res.v_cmd, res.w_cmd, r=self.r, L=self.L, v_max=self.v_max, w_max=self.w_max,
        )
        self.publish_cmd_vel(v_cmd, w_cmd)
        self.record_actual_path(t, stamp)

        if self.should_log_status(t):
            phase = 'CAN CHINH GOC' if self.aligning_heading else 'DI CHUYEN'
            self.get_logger().info(
                f"t={t:.1f}s [{phase}] | Vi tri: ({self.current_x:.2f}, {self.current_y:.2f}, {self.current_phi:.2f}) | "
                f"dist={res.dist:.3f}m, heading_err={res.heading_err:.3f}rad | v={v_cmd:.2f}, w={w_cmd:.2f}"
            )

        self.log_data.append([
            t, self.current_x, self.current_y, self.current_phi,
            self.goal_x, self.goal_y, self.goal_phi,
            res.dist, v_cmd, w_cmd,
            self.current_v, self.current_w,
        ])


def main(args=None) -> None:
    run_node(GoToGoalNode, args)


if __name__ == '__main__':
    main()
