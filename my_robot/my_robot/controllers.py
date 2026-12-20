"""
CONTROLLERS.PY — 3 Bo dieu khien bam quy dao (Do an 3)
Chuyen doi 100% tu cac file MATLAB:
  1. ctrl_linear.m    — Bo dieu khien Tuyen tinh (Listing 3.8)
  2. ctrl_lyapunov.m  — Bo dieu khien Phi tuyen Lyapunov (Eq. 3.47)
  3. ctrl_fuzzy.m     — Bo dieu khien Mo Takagi-Sugeno 9 luat (TS-0)
(Bo qua PID theo yeu cau cua nguoi dung)
"""
import math
from typing import List, NamedTuple, Optional, Tuple

from .kinematics import wrap_to_pi


class GoToGoalResult(NamedTuple):
    """Ket qua mot buoc dieu khien Go-to-Goal."""

    v_cmd: float
    w_cmd: float
    dist: float
    angle_err: float
    heading_err: float
    reached: bool
    aligning_heading: bool


def ctrl_linear(
    ex: float, ey: float, ephi: float,
    vr: float, wr: float,
    use_constant_gains: bool = True,
    Kx_lin: float = 3.0,
    Kphi_lin: float = 3.0,
    Ky_lin: float = 15.0,
    zeta: float = 0.9,
    g: float = 85.0
) -> Tuple[float, float]:
    """
    Bo dieu khien Tuyen tinh (Eq. 3.40, 3.41, 3.42):
      v_cmd = vr * cos(ephi) + Kx * ex
      w_cmd = wr + Ky * ey + Kphi * ephi
    """
    if use_constant_gains:
        Kx = Kx_lin
        Kphi = Kphi_lin
        Ky = Ky_lin
    else:
        Kx = 2.0 * zeta * math.sqrt(wr ** 2 + g * (vr ** 2))
        Kphi = Kx
        Ky = g * vr

    v_cmd = vr * math.cos(ephi) + Kx * ex
    w_cmd = wr + Ky * ey + Kphi * ephi
    return v_cmd, w_cmd


def ctrl_lyapunov(
    ex: float, ey: float, ephi: float,
    vr: float, wr: float,
    zeta: float = 0.9,
    g: float = 85.0
) -> Tuple[float, float]:
    """
    Bo dieu khien Phi tuyen Lyapunov (Eq. 3.47):
      Kx   = 2 * zeta * sqrt(wr^2 + g * vr^2)
      Kphi = Kx
      Ky   = g
      v_cmd = vr * cos(ephi) + Kx * ex
      w_cmd = wr + Ky * vr * sinc(ephi) * ey + Kphi * ephi
    Luu y: sinc trong MATLAB la sin(pi*x)/(pi*x).
    Do do sinc(ephi / pi) trong MATLAB = sin(ephi) / ephi!
    """
    Kx = 2.0 * zeta * math.sqrt(wr ** 2 + g * (vr ** 2))
    Kphi = Kx
    Ky = g

    # Tinh sin(ephi) / ephi tranh chia cho 0
    if abs(ephi) < 1e-6:
        sinc_val = 1.0 - (ephi ** 2) / 6.0
    else:
        sinc_val = math.sin(ephi) / ephi

    v_cmd = vr * math.cos(ephi) + Kx * ex
    w_cmd = wr + Ky * vr * sinc_val * ey + Kphi * ephi
    return v_cmd, w_cmd


def ctrl_fuzzy(
    ex: float, ey: float, ephi: float,
    vr: float, wr: float,
    Kx_fuzzy: float = 1.5,
    ey_max: float = 0.20,
    ep_max: float = 0.40,
    dw_rules: Optional[List[float]] = None
) -> Tuple[float, float]:
    """
    Bo dieu khien Mo Takagi-Sugeno 9 luat (Zero-order TS):
      - 2 dau vao: sai so ngang ey va sai so goc ephi
      - 3 tap mo: Negative (N), Zero (Z), Positive (P) dang tam giac/hinh thang
      - 9 hang so don tri dw_rules (3x3)
      - Dau ra: delta_w giai mo trung binh trong so
      - v_cmd = vr * cos(ephi) + Kx_fuzzy * ex
      - w_cmd = wr + delta_w
    """
    if dw_rules is None:
        # Bang 9 luat chuan trong params.m:
        # [ey_N: (-2.5, -1.5, -0.2), ey_Z: (-1.2, 0.0, 1.2), ey_P: (0.2, 1.5, 2.5)]
        dw_rules = [
            -2.5, -1.5, -0.2,
            -1.2,  0.0,  1.2,
             0.2,  1.5,  2.5
        ]
    elif len(dw_rules) != 9:
        raise ValueError(f"dw_rules phai co dung 9 phan tu (3x3), nhan duoc {len(dw_rules)}.")

    # 1. Mo hoa sai so ngang ey
    mu_ey_N = max(0.0, min(1.0, -ey / ey_max))
    mu_ey_Z = max(0.0, 1.0 - abs(ey) / ey_max)
    mu_ey_P = max(0.0, min(1.0, ey / ey_max))
    mu_ey = [mu_ey_N, mu_ey_Z, mu_ey_P]

    # 2. Mo hoa sai so goc ephi
    mu_ep_N = max(0.0, min(1.0, -ephi / ep_max))
    mu_ep_Z = max(0.0, 1.0 - abs(ephi) / ep_max)
    mu_ep_P = max(0.0, min(1.0, ephi / ep_max))
    mu_ep = [mu_ep_N, mu_ep_Z, mu_ep_P]

    # 3. Tinh do kich hoat tung luat (tich t-norm) va giai mo trung binh trong so
    sum_w_rule = 0.0
    sum_weight = 0.0

    idx = 0
    for i in range(3):
        for j in range(3):
            w_ij = mu_ey[i] * mu_ep[j]
            rule_val = dw_rules[idx]
            sum_w_rule += w_ij * rule_val
            sum_weight += w_ij
            idx += 1

    delta_w = sum_w_rule / (sum_weight + 1e-6)

    v_cmd = vr * math.cos(ephi) + Kx_fuzzy * ex
    w_cmd = wr + delta_w
    return v_cmd, w_cmd


def ctrl_go_to_goal(
    x: float,
    y: float,
    phi: float,
    goal_x: float,
    goal_y: float,
    goal_phi: float,
    mode: str = 'pose',
    r_shift: float = 0.30,
    goal_tol: float = 0.02,
    phi_tol: float = 0.05,
    k_v: float = 0.8,
    k_w_pos: float = 3.5,
    k_w_pose: float = 4.0,
    k_phi_align: float = 2.5,
    aligning_heading: bool = False,
) -> GoToGoalResult:
    """
    Bo dieu khien Go-to-Goal (position: Eq. 3.13, pose: Eq. 3.15).
    Voi mode='pose', chi dung han khi ca sai so vi tri <= goal_tol va
    sai so goc cuoi |goal_phi - phi| <= phi_tol (co tre hysteresis chong rung).
    """
    if mode not in ('position', 'pose'):
        raise ValueError(f"Khong ho tro mode Go-to-Goal: {mode}")

    dx = goal_x - x
    dy = goal_y - y
    dist = math.hypot(dx, dy)
    heading_err = wrap_to_pi(goal_phi - phi)
    phi_target = math.atan2(dy, dx) if dist > 1e-9 else goal_phi
    target_err = wrap_to_pi(phi_target - phi)

    if mode == 'position':
        if dist <= goal_tol:
            return GoToGoalResult(0.0, 0.0, dist, 0.0, heading_err, True, False)
        if math.cos(target_err) >= 0.0:
            v_cmd = k_v * dist
            angle_err = target_err
        else:
            v_cmd = -k_v * dist
            angle_err = wrap_to_pi(target_err + math.pi)
        w_cmd = k_w_pos * angle_err
        return GoToGoalResult(v_cmd, w_cmd, dist, angle_err, heading_err, False, False)

    # mode == 'pose': dung vung tre de xoay can chinh huong cuoi on dinh trong Gazebo
    align_exit_tol = max(goal_tol * 2.5, goal_tol + 0.03)
    if dist <= goal_tol or (aligning_heading and dist <= align_exit_tol):
        if abs(heading_err) <= phi_tol:
            return GoToGoalResult(0.0, 0.0, dist, heading_err, heading_err, True, False)
        return GoToGoalResult(0.0, k_phi_align * heading_err, dist, heading_err, heading_err, False, True)

    alpha = wrap_to_pi(phi_target - goal_phi)
    beta = math.atan(r_shift / max(dist, 1e-6))
    if alpha < 0.0:
        beta = -beta

    angle_offset = alpha if abs(alpha) < abs(beta) else beta
    ephi = wrap_to_pi(phi_target - phi + angle_offset)

    v_cmd = k_v * dist
    w_cmd = k_w_pose * ephi
    return GoToGoalResult(v_cmd, w_cmd, dist, ephi, heading_err, False, False)

