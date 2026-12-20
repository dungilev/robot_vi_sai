"""
METRICS.PY — Tinh chi so danh gia & mo phong chuan dong hoc MATLAB (khong phu thuoc rclpy).
Dung chung cho plot_results.py, compare_matlab_ros.py va unit test.
"""
import math
from typing import Any, Dict, Optional

import numpy as np

from .controllers import ctrl_fuzzy, ctrl_go_to_goal, ctrl_linear, ctrl_lyapunov
from .kinematics import forward_kinematics, inverse_kinematics, kanayama_err, wrap_to_pi
from .trajectories import get_initial_pose, get_trajectory_duration, get_trajectory_point


def load_csv_dict(filepath: str) -> Optional[Dict[str, np.ndarray]]:
    """Doc file CSV thanh dict {ten_cot: np.ndarray}, tra ve None neu file rong."""
    raw = np.genfromtxt(filepath, delimiter=',', names=True)
    if raw.dtype.names is None:
        return None
    arr = np.atleast_1d(raw)
    if arr.size == 0:
        return None
    return {name: np.asarray(arr[name], dtype=float) for name in arr.dtype.names}


def simulate_ideal_tracking(
    traj_type: str,
    controller: str,
    params: Optional[Dict[str, Any]] = None,
) -> Dict[str, np.ndarray]:
    """
    Mo phong dong hoc ly tuong (tich phan diem giua) dong bo 100% voi
    Matlab/scripts/so_sanh_quy_dao.m de lam moc so sanh voi ROS 2 / Gazebo.
    """
    p = params or {}
    r = float(p.get('r', 0.10))
    L = float(p.get('L', 0.50))
    v_max = float(p.get('v_max', 0.80))
    w_max = float(p.get('w_max', 3.00))
    Ts = float(p.get('Ts', 0.033))

    use_const = bool(p.get('use_constant_linear_gains', True))
    Kx_lin = float(p.get('Kx_lin', 3.0))
    Kphi_lin = float(p.get('Kphi_lin', 3.0))
    Ky_lin = float(p.get('Ky_lin', 15.0))
    zeta = float(p.get('zeta', 0.9))
    g = float(p.get('g', 85.0))
    Kx_fuzzy = float(p.get('Kx_fuzzy', 1.5))
    ey_max = float(p.get('ey_max', 0.20))
    ep_max = float(p.get('ep_max', 0.40))
    dw_rules = p.get('dw_rules', None)

    T_end = get_trajectory_duration(traj_type)
    n_steps = int(math.floor(T_end / Ts + 1e-9)) + 1
    t_arr = np.arange(n_steps, dtype=float) * Ts

    x, y, phi = get_initial_pose(traj_type)
    rows = []

    for k, tk in enumerate(t_arr):
        pt = get_trajectory_point(traj_type, float(tk))
        xr, yr, phir, vr, wr = pt['xr'], pt['yr'], pt['phir'], pt['vr'], pt['wr']
        ex, ey, ephi, ed = kanayama_err(xr, yr, phir, x, y, phi)

        if controller == 'linear':
            v_cmd, w_cmd = ctrl_linear(
                ex, ey, ephi, vr, wr,
                use_constant_gains=use_const,
                Kx_lin=Kx_lin, Kphi_lin=Kphi_lin, Ky_lin=Ky_lin,
                zeta=zeta, g=g,
            )
        elif controller == 'lyapunov':
            v_cmd, w_cmd = ctrl_lyapunov(ex, ey, ephi, vr, wr, zeta=zeta, g=g)
        elif controller == 'fuzzy':
            v_cmd, w_cmd = ctrl_fuzzy(
                ex, ey, ephi, vr, wr,
                Kx_fuzzy=Kx_fuzzy, ey_max=ey_max, ep_max=ep_max,
                dw_rules=dw_rules,
            )
        else:
            raise ValueError(f"Khong ho tro bo dieu khien: {controller}")

        wR, wL, _, _ = inverse_kinematics(v_cmd, w_cmd, r=r, L=L, v_max=v_max, w_max=w_max)
        v_eff, w_eff = forward_kinematics(wL, wR, r=r, L=L)
        rows.append([
            tk, x, y, phi,
            xr, yr, phir, vr, wr,
            ex, ey, ephi, ed,
            v_eff, w_eff, wL, wR,
        ])

        if k < n_steps - 1:
            phi_mid = phi + w_eff * Ts * 0.5
            x += v_eff * Ts * math.cos(phi_mid)
            y += v_eff * Ts * math.sin(phi_mid)
            phi = wrap_to_pi(phi + w_eff * Ts)

    cols = [
        't', 'x', 'y', 'phi', 'xr', 'yr', 'phir', 'vr', 'wr',
        'ex', 'ey', 'ephi', 'ed', 'v_cmd', 'w_cmd', 'wL', 'wR',
    ]
    mat = np.asarray(rows, dtype=float)
    return {name: mat[:, idx] for idx, name in enumerate(cols)}


def simulate_ideal_go_to_goal(
    mode: str,
    params: Optional[Dict[str, Any]] = None,
    x0: float = 0.0,
    y0: float = 0.0,
    phi0: float = math.pi / 2.0,
    T_max: float = 15.0,
) -> Dict[str, np.ndarray]:
    """
    Mo phong Go-to-Goal ly tuong dong bo voi Matlab/scripts/go_to_goal.m
    va controllers.py de lam moc so sanh voi ROS 2 / Gazebo.
    """
    p = params or {}
    goal_x = float(p.get('goal_x', 3.0))
    goal_y = float(p.get('goal_y', 2.0))
    goal_phi = float(p.get('goal_phi', 0.0))
    r = float(p.get('r', 0.10))
    L = float(p.get('L', 0.50))
    v_max = float(p.get('v_max', 0.80))
    w_max = float(p.get('w_max', 3.00))
    Ts = float(p.get('Ts', 0.033))
    r_shift = float(p.get('r_shift', 0.30))
    goal_tol = float(p.get('goal_tol', 0.02))
    phi_tol = float(p.get('phi_tol', 0.05))
    k_v = float(p.get('k_v_gtg', 0.8))
    k_w_pos = float(p.get('k_w_pos', 3.5))
    k_w_pose = float(p.get('k_w_pose', 4.0))
    k_phi_align = float(p.get('k_phi_align', 2.5))

    n_steps = int(math.floor(T_max / Ts + 1e-9)) + 1
    t_arr = np.arange(n_steps, dtype=float) * Ts

    x, y, phi = x0, y0, phi0
    aligning_heading = False
    rows = []

    for k, tk in enumerate(t_arr):
        res = ctrl_go_to_goal(
            x, y, phi, goal_x, goal_y, goal_phi,
            mode=mode, r_shift=r_shift,
            goal_tol=goal_tol, phi_tol=phi_tol,
            k_v=k_v, k_w_pos=k_w_pos,
            k_w_pose=k_w_pose, k_phi_align=k_phi_align,
            aligning_heading=aligning_heading,
        )
        aligning_heading = res.aligning_heading

        if res.reached:
            rows.append([tk, x, y, phi, goal_x, goal_y, goal_phi, res.dist, 0.0, 0.0])
            break

        _, _, v_sat, w_sat = inverse_kinematics(
            res.v_cmd, res.w_cmd, r=r, L=L, v_max=v_max, w_max=w_max,
        )
        rows.append([tk, x, y, phi, goal_x, goal_y, goal_phi, res.dist, v_sat, w_sat])

        if k < n_steps - 1:
            phi_mid = phi + w_sat * Ts * 0.5
            x += v_sat * Ts * math.cos(phi_mid)
            y += v_sat * Ts * math.sin(phi_mid)
            phi = wrap_to_pi(phi + w_sat * Ts)

    cols = ['t', 'x', 'y', 'phi', 'goal_x', 'goal_y', 'goal_phi', 'dist', 'v_cmd', 'w_cmd']
    mat = np.asarray(rows, dtype=float)
    return {name: mat[:, idx] for idx, name in enumerate(cols)}


def _timing_and_sat_stats(
    t: np.ndarray,
    v_cmd: np.ndarray,
    w_cmd: np.ndarray,
    v_max: float,
    w_max: float,
) -> Dict[str, float]:
    dt = np.diff(t) if t.size >= 2 else np.array([], dtype=float)
    pos_dt = dt[dt > 0.0]
    dt_mean_ms = float(np.mean(pos_dt) * 1000.0) if pos_dt.size else float('nan')
    dt_std_ms = float(np.std(pos_dt) * 1000.0) if pos_dt.size else float('nan')

    v_sat_pct = float(np.mean(np.abs(v_cmd) >= (v_max - 1e-3)) * 100.0) if v_cmd.size else 0.0
    w_sat_pct = float(np.mean(np.abs(w_cmd) >= (w_max - 1e-3)) * 100.0) if w_cmd.size else 0.0

    if t.size >= 2 and w_cmd.size == t.size:
        valid = dt > 1e-6
        tv_w = float(np.mean(np.abs(np.diff(w_cmd)[valid]) / dt[valid])) if np.any(valid) else 0.0
    else:
        tv_w = 0.0

    return {
        'dt_mean_ms': dt_mean_ms,
        'dt_std_ms': dt_std_ms,
        'v_sat_pct': v_sat_pct,
        'w_sat_pct': w_sat_pct,
        'tv_w': tv_w,
    }


def _velocity_lag_stats(data: Dict[str, np.ndarray]) -> Dict[str, float]:
    if 'v_act' in data and 'w_act' in data:
        v_lag = float(np.sqrt(np.mean((data['v_cmd'] - data['v_act']) ** 2)))
        w_lag = float(np.sqrt(np.mean((data['w_cmd'] - data['w_act']) ** 2)))
        return {'v_lag_rmse': v_lag, 'w_lag_rmse': w_lag}
    return {'v_lag_rmse': float('nan'), 'w_lag_rmse': float('nan')}


def compute_tracking_metrics(
    data: Dict[str, np.ndarray],
    v_max: float = 0.80,
    w_max: float = 3.00,
    ss_time: float = 3.0,
    settle_tol: float = 0.05,
) -> Dict[str, float]:
    """Tinh 4 chi so bao cao (MAE_ss, RMSE_all, Max_ss, IAE) va chi so chan doan."""
    t = data['t']
    ed = data['ed']
    ss_mask = t >= ss_time
    ed_ss = ed[ss_mask] if np.any(ss_mask) else ed

    rmse_all = float(np.sqrt(np.mean(ed ** 2)))
    rmse_ss = float(np.sqrt(np.mean(ed_ss ** 2)))
    mae_ss = float(np.mean(ed_ss))
    max_ss = float(np.max(ed_ss))
    iae = float(np.trapz(ed, t)) if t.size >= 2 else 0.0

    above = np.where(ed > settle_tol)[0]
    if above.size == 0:
        t_settle = float(t[0])
    elif above[-1] == ed.size - 1:
        t_settle = float('nan')
    else:
        t_settle = float(t[above[-1] + 1])

    metrics: Dict[str, float] = {
        'n_samples': float(t.size),
        'duration': float(t[-1] - t[0]) if t.size >= 2 else 0.0,
        'mae_ss': mae_ss,
        'rmse_all': rmse_all,
        'rmse_ss': rmse_ss,
        'max_ss': max_ss,
        'iae': iae,
        't_settle': t_settle,
    }
    metrics.update(_timing_and_sat_stats(t, data['v_cmd'], data['w_cmd'], v_max, w_max))
    metrics.update(_velocity_lag_stats(data))
    return metrics


def compute_gtg_metrics(
    data: Dict[str, np.ndarray],
    v_max: float = 0.80,
    w_max: float = 3.00,
) -> Dict[str, float]:
    """Tinh chi so danh gia cho Go-to-Goal (t_end, dist_end, |ephi_end|, path_len)."""
    t = data['t']
    x = data['x']
    y = data['y']
    phi = data['phi']
    goal_phi = float(data['goal_phi'][-1])

    t_end = float(t[-1] - t[0]) if t.size >= 2 else 0.0
    dist_end = float(data['dist'][-1])
    ephi_end_abs = float(abs(wrap_to_pi(goal_phi - float(phi[-1]))))
    path_len = float(np.sum(np.hypot(np.diff(x), np.diff(y)))) if t.size >= 2 else 0.0

    metrics: Dict[str, float] = {
        'n_samples': float(t.size),
        't_end': t_end,
        'dist_end': dist_end,
        'ephi_end_abs': ephi_end_abs,
        'path_len': path_len,
    }
    metrics.update(_timing_and_sat_stats(t, data['v_cmd'], data['w_cmd'], v_max, w_max))
    metrics.update(_velocity_lag_stats(data))
    return metrics

