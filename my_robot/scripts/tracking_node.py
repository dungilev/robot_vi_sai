#!/usr/bin/env python3
"""
TRACKING_NODE.PY — Node dieu khien robot bam quy dao (Do an 3)
Ho tro:
  - 2 Quy dao: 'circle' (25s) hoac 'figure8' (30s)
  - 3 Bo dieu khien: 'linear', 'lyapunov', 'fuzzy'
  - Topic quan sat: /reference_path, /actual_path (nav_msgs/Path), /tracking_error (Vector3: ex, ey, ephi)
  - Xuat CSV an toan sau khi ket thuc quy dao (hoac ho tro ghi ros2 bag)
"""
from typing import Any, Dict, List, Tuple

from my_robot.controllers import ctrl_fuzzy, ctrl_linear, ctrl_lyapunov
from my_robot.kinematics import inverse_kinematics, kanayama_err
from my_robot.ros_utils import (
    BaseDiffDriveNode,
    build_path_msg,
    make_pose_stamped,
    run_node,
)
from my_robot.trajectories import (
    get_trajectory_duration,
    get_trajectory_point,
    sample_trajectory_path,
)

VALID_CONTROLLERS = ('linear', 'lyapunov', 'fuzzy')


class TrackingNode(BaseDiffDriveNode):
    """Node dieu khien robot bam quy dao tham chieu."""

    DEFAULTS: Dict[str, Any] = {
        'trajectory': 'circle',
        'controller': 'linear',
        'use_constant_linear_gains': True,
        'Kx_lin': 3.0,
        'Kphi_lin': 3.0,
        'Ky_lin': 15.0,
        'zeta': 0.9,
        'g': 85.0,
        'Kx_fuzzy': 1.5,
        'ey_max': 0.20,
        'ep_max': 0.40,
        'dw_rules': [-2.5, -1.5, -0.2, -1.2, 0.0, 1.2, 0.2, 1.5, 2.5],
    }

    def __init__(self) -> None:
        super().__init__('tracking_node', self.DEFAULTS)
        if self.controller not in VALID_CONTROLLERS:
            raise ValueError(f"Bo dieu khien '{self.controller}' khong hop le (chon: {VALID_CONTROLLERS}).")
        if len(self.dw_rules) != 9:
            raise ValueError(f"dw_rules phai co dung 9 phan tu, nhan duoc {len(self.dw_rules)}.")

        self.T_end = get_trajectory_duration(self.trajectory)
        self.publish_reference_path()

        self.get_logger().info(
            f"=== KHOI DONG TRACKING NODE: Quy dao='{self.trajectory}' (T={self.T_end:.0f}s), "
            f"Bo dieu khien='{self.controller}', Ts={self.Ts}s ==="
        )

    def csv_spec(self) -> Tuple[str, List[str]]:
        return (
            f'{self.trajectory}_{self.controller}.csv',
            [
                't', 'x', 'y', 'phi', 'xr', 'yr', 'phir', 'vr', 'wr',
                'ex', 'ey', 'ephi', 'ed', 'v_cmd', 'w_cmd', 'wL', 'wR',
                'v_act', 'w_act',
            ],
        )

    def publish_reference_path(self) -> None:
        stamp = self.get_clock().now().to_msg()
        pts = sample_trajectory_path(self.trajectory, dt=0.2)
        poses = [make_pose_stamped(p['xr'], p['yr'], p['phir'], stamp) for p in pts]
        self.ref_path_pub.publish(build_path_msg(poses, stamp))

    def compute_control_law(
        self, ex: float, ey: float, ephi: float, vr: float, wr: float
    ) -> Tuple[float, float]:
        if self.controller == 'linear':
            return ctrl_linear(
                ex, ey, ephi, vr, wr,
                use_constant_gains=self.use_constant_linear_gains,
                Kx_lin=self.Kx_lin, Kphi_lin=self.Kphi_lin, Ky_lin=self.Ky_lin,
                zeta=self.zeta, g=self.g,
            )
        if self.controller == 'lyapunov':
            return ctrl_lyapunov(ex, ey, ephi, vr, wr, zeta=self.zeta, g=self.g)
        return ctrl_fuzzy(
            ex, ey, ephi, vr, wr,
            Kx_fuzzy=self.Kx_fuzzy, ey_max=self.ey_max, ep_max=self.ep_max,
            dw_rules=self.dw_rules,
        )

    def step_control(self, t: float, stamp) -> None:
        if t >= self.T_end:
            self.complete_mission(
                t, stamp,
                f"[HOAN THANH] Da hoan thanh quy dao {self.trajectory} sau {t:.2f}s!",
            )
            return

        pt = get_trajectory_point(self.trajectory, t)
        xr, yr, phir, vr, wr = pt['xr'], pt['yr'], pt['phir'], pt['vr'], pt['wr']
        ex, ey, ephi, ed = kanayama_err(
            xr, yr, phir, self.current_x, self.current_y, self.current_phi
        )
        self.publish_error(ex, ey, ephi)

        v_val, w_val = self.compute_control_law(ex, ey, ephi, vr, wr)
        wR, wL, v_sat, w_sat = inverse_kinematics(
            v_val, w_val, r=self.r, L=self.L, v_max=self.v_max, w_max=self.w_max,
        )
        self.publish_cmd_vel(v_sat, w_sat)
        self.record_actual_path(t, stamp)

        if self.should_log_status(t):
            self.get_logger().info(
                f"t={t:.1f}/{self.T_end:.0f}s | Robot: ({self.current_x:.2f}, {self.current_y:.2f}) | "
                f"Dat: ({xr:.2f}, {yr:.2f}) | ed={ed:.3f}m | v={v_sat:.2f}, w={w_sat:.2f}"
            )

        self.log_data.append([
            t, self.current_x, self.current_y, self.current_phi,
            xr, yr, phir, vr, wr,
            ex, ey, ephi, ed,
            v_sat, w_sat, wL, wR,
            self.current_v, self.current_w,
        ])


def main(args=None) -> None:
    run_node(TrackingNode, args)


if __name__ == '__main__':
    main()
