#!/usr/bin/env python3
"""
COMPARE_MATLAB_ROS.PY — So sanh dinh luong MATLAB (dong hoc ly tuong) vs ROS 2 / Gazebo.
  - Doc CSV tu Matlab/results/ (neu chua co se tu mo phong moc ly tuong tu config/params.yaml).
  - Doc CSV tu ~/ros2_ws/results/ (hoac --ros-dir).
  - Xuat bang comparison_summary.csv, bao cao comparison_report.md va anh chong do thi 300 DPI.
"""
import argparse
import csv
import math
import os
import sys
from typing import Any, Dict, List, Optional, Tuple

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from my_robot.logging_utils import discover_results_dir
from my_robot.metrics import (
    compute_gtg_metrics,
    compute_tracking_metrics,
    load_csv_dict,
    simulate_ideal_go_to_goal,
    simulate_ideal_tracking,
)

TRACKING_CASES = [
    ('circle', 'linear', 'Circle - Linear'),
    ('circle', 'lyapunov', 'Circle - Lyapunov'),
    ('circle', 'fuzzy', 'Circle - Fuzzy TS'),
    ('figure8', 'linear', 'Figure8 - Linear'),
    ('figure8', 'lyapunov', 'Figure8 - Lyapunov'),
    ('figure8', 'fuzzy', 'Figure8 - Fuzzy TS'),
]
GTG_CASES = [
    ('position', 'Go-to-Position'),
    ('pose', 'Go-to-Pose'),
]


def load_robot_params(pkg_root: str) -> Dict[str, Any]:
    params_path = os.path.join(pkg_root, 'config', 'params.yaml')
    with open(params_path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return dict(data.get('/**', {}).get('ros__parameters', {}))


def _fmt(val: float, digits: int = 5) -> str:
    if val is None or not math.isfinite(val):
        return 'N/A'
    return f'{val:.{digits}f}'


def _delta_and_pct(mat_val: float, ros_val: float) -> Tuple[float, float]:
    if not (math.isfinite(mat_val) and math.isfinite(ros_val)):
        return float('nan'), float('nan')
    delta = ros_val - mat_val
    pct = (delta / abs(mat_val) * 100.0) if abs(mat_val) > 1e-9 else float('nan')
    return delta, pct


def _diagnose_tracking(mat_m: Dict[str, float], ros_m: Dict[str, float]) -> str:
    reasons: List[str] = []
    d_rmse, pct = _delta_and_pct(mat_m['rmse_all'], ros_m['rmse_all'])
    if math.isfinite(d_rmse):
        if d_rmse > 1e-4:
            reasons.append(f'RMSE toan cuc tang {_fmt(d_rmse, 4)} m ({_fmt(pct, 1)}%)')
        elif d_rmse < -1e-4:
            reasons.append(f'RMSE toan cuc giam {_fmt(abs(d_rmse), 4)} m ({_fmt(abs(pct), 1)}%)')
        else:
            reasons.append('RMSE toan cuc gan nhu tuong duong')

    if math.isfinite(ros_m['w_lag_rmse']) and ros_m['w_lag_rmse'] > 0.05:
        reasons.append(f'tre van toc goc (w_lag={ros_m["w_lag_rmse"]:.3f} rad/s) do quan tinh/gioi han gia toc banh')
    if math.isfinite(ros_m['v_lag_rmse']) and ros_m['v_lag_rmse'] > 0.03:
        reasons.append(f'tre van toc dai (v_lag={ros_m["v_lag_rmse"]:.3f} m/s)')
    if ros_m['w_sat_pct'] > 5.0 or ros_m['v_sat_pct'] > 5.0:
        reasons.append(f'cham bao hoa (v_sat={ros_m["v_sat_pct"]:.1f}%, w_sat={ros_m["w_sat_pct"]:.1f}%)')
    if math.isfinite(ros_m['dt_std_ms']) and ros_m['dt_std_ms'] > 3.0:
        reasons.append(f'jitter chu ky lay mau (dt_std={ros_m["dt_std_ms"]:.2f} ms)')
    if ros_m['tv_w'] > mat_m['tv_w'] * 1.25 and mat_m['tv_w'] > 1e-3:
        reasons.append('lenh w dao dong hon MATLAB do tre vong kin')
    return '; '.join(reasons)


def _plot_tracking_overlay(
    title: str,
    mat_d: Dict[str, np.ndarray],
    ros_d: Optional[Dict[str, np.ndarray]],
    out_path: str,
) -> None:
    _, axes = plt.subplots(2, 2, figsize=(13, 8.5))
    ax_xy, ax_ed = axes[0, 0], axes[0, 1]
    ax_v, ax_w = axes[1, 0], axes[1, 1]

    ax_xy.plot(mat_d['xr'], mat_d['yr'], 'k:', linewidth=1.8, label='Quy dao chuan')
    ax_xy.plot(mat_d['x'], mat_d['y'], 'b--', linewidth=1.8, label='MATLAB (ly tuong)')
    if ros_d is not None:
        ax_xy.plot(ros_d['x'], ros_d['y'], 'r-', linewidth=1.6, label='ROS 2 / Gazebo')
    ax_xy.set_xlabel('x (m)')
    ax_xy.set_ylabel('y (m)')
    ax_xy.set_title(f'Quy dao XY: {title}')
    ax_xy.axis('equal')
    ax_xy.grid(True)
    ax_xy.legend(loc='best')

    ax_ed.plot(mat_d['t'], mat_d['ed'], 'b--', linewidth=1.6, label='MATLAB')
    if ros_d is not None:
        ax_ed.plot(ros_d['t'], ros_d['ed'], 'r-', linewidth=1.6, label='ROS 2 / Gazebo')
    ax_ed.set_xlabel('Thoi gian t (s)')
    ax_ed.set_ylabel('ed (m)')
    ax_ed.set_title('Sai so khoang cach ed(t)')
    ax_ed.grid(True)
    ax_ed.legend(loc='best')

    ax_v.plot(mat_d['t'], mat_d['vr'], 'k:', linewidth=1.2, label='vr (Dat)')
    ax_v.plot(mat_d['t'], mat_d['v_cmd'], 'b--', linewidth=1.4, label='v MATLAB')
    if ros_d is not None:
        ax_v.plot(ros_d['t'], ros_d['v_cmd'], 'r-', linewidth=1.4, label='v_cmd ROS')
        if 'v_act' in ros_d:
            ax_v.plot(ros_d['t'], ros_d['v_act'], 'g-.', linewidth=1.2, label='v_act /odom')
    ax_v.set_xlabel('Thoi gian t (s)')
    ax_v.set_ylabel('v (m/s)')
    ax_v.set_title('Van toc dai v(t)')
    ax_v.grid(True)
    ax_v.legend(loc='best')

    ax_w.plot(mat_d['t'], mat_d['wr'], 'k:', linewidth=1.2, label='wr (Dat)')
    ax_w.plot(mat_d['t'], mat_d['w_cmd'], 'b--', linewidth=1.4, label='w MATLAB')
    if ros_d is not None:
        ax_w.plot(ros_d['t'], ros_d['w_cmd'], 'r-', linewidth=1.4, label='w_cmd ROS')
        if 'w_act' in ros_d:
            ax_w.plot(ros_d['t'], ros_d['w_act'], 'g-.', linewidth=1.2, label='w_act /odom')
    ax_w.set_xlabel('Thoi gian t (s)')
    ax_w.set_ylabel('omega (rad/s)')
    ax_w.set_title('Van toc goc omega(t)')
    ax_w.grid(True)
    ax_w.legend(loc='best')

    plt.tight_layout()
    plt.savefig(out_path, dpi=300)
    plt.close()


def _plot_gtg_overlay(
    title: str,
    mat_d: Dict[str, np.ndarray],
    ros_d: Optional[Dict[str, np.ndarray]],
    out_path: str,
) -> None:
    _, (ax_xy, ax_d, ax_v) = plt.subplots(1, 3, figsize=(15, 4.8))

    ax_xy.plot(mat_d['x'], mat_d['y'], 'b--', linewidth=1.8, label='MATLAB (ly tuong)')
    if ros_d is not None:
        ax_xy.plot(ros_d['x'], ros_d['y'], 'r-', linewidth=1.6, label='ROS 2 / Gazebo')
    ax_xy.plot(mat_d['goal_x'][-1], mat_d['goal_y'][-1], 'k*', markersize=11, label='Dich')
    ax_xy.set_xlabel('x (m)')
    ax_xy.set_ylabel('y (m)')
    ax_xy.set_title(f'Quy dao XY: {title}')
    ax_xy.axis('equal')
    ax_xy.grid(True)
    ax_xy.legend(loc='best')

    ax_d.plot(mat_d['t'], mat_d['dist'], 'b--', linewidth=1.6, label='MATLAB')
    if ros_d is not None:
        ax_d.plot(ros_d['t'], ros_d['dist'], 'r-', linewidth=1.6, label='ROS 2 / Gazebo')
    ax_d.set_xlabel('Thoi gian t (s)')
    ax_d.set_ylabel('Khoang cach dich (m)')
    ax_d.set_title('Sai so vi tri dist(t)')
    ax_d.grid(True)
    ax_d.legend(loc='best')

    ax_v.plot(mat_d['t'], mat_d['v_cmd'], 'b--', linewidth=1.4, label='v MATLAB')
    ax_v.plot(mat_d['t'], mat_d['w_cmd'], 'c--', linewidth=1.2, label='w MATLAB')
    if ros_d is not None:
        ax_v.plot(ros_d['t'], ros_d['v_cmd'], 'r-', linewidth=1.4, label='v_cmd ROS')
        ax_v.plot(ros_d['t'], ros_d['w_cmd'], 'm-', linewidth=1.2, label='w_cmd ROS')
    ax_v.set_xlabel('Thoi gian t (s)')
    ax_v.set_ylabel('v (m/s), omega (rad/s)')
    ax_v.set_title('Tin hieu dieu khien')
    ax_v.grid(True)
    ax_v.legend(loc='best')

    plt.tight_layout()
    plt.savefig(out_path, dpi=300)
    plt.close()


def _load_or_sim_tracking(
    traj: str,
    ctrl: str,
    matlab_dir: str,
    params: Dict[str, Any],
    force_sim: bool,
) -> Tuple[Dict[str, np.ndarray], str]:
    csv_path = os.path.join(matlab_dir, f'{traj}_{ctrl}.csv')
    if not force_sim and os.path.isfile(csv_path):
        loaded = load_csv_dict(csv_path)
        if loaded is not None:
            return loaded, 'matlab_csv'
    return simulate_ideal_tracking(traj, ctrl, params), 'ideal_sim'


def _load_or_sim_gtg(
    mode: str,
    matlab_dir: str,
    params: Dict[str, Any],
    force_sim: bool,
) -> Tuple[Dict[str, np.ndarray], str]:
    csv_path = os.path.join(matlab_dir, f'goto_{mode}.csv')
    if not force_sim and os.path.isfile(csv_path):
        loaded = load_csv_dict(csv_path)
        if loaded is not None:
            return loaded, 'matlab_csv'
    return simulate_ideal_go_to_goal(mode, params), 'ideal_sim'


def main() -> None:
    parser = argparse.ArgumentParser(description='So sanh MATLAB (ly tuong) vs ROS 2 / Gazebo')
    parser.add_argument('--ros-dir', default='', help='Thu muc chua CSV xuat tu Gazebo/ROS 2')
    parser.add_argument('--matlab-dir', default='', help='Thu muc chua CSV xuat tu MATLAB (mac dinh ../Matlab/results)')
    parser.add_argument('--out-dir', default='', help='Thu muc xuat bao cao & anh so sanh')
    parser.add_argument('--simulate-baseline', action='store_true', help='Bo qua CSV MATLAB, dung mo phong dong hoc ly tuong')
    parser.add_argument('--baseline-only', action='store_true', help='Chi tinh va xuat moc ly tuong (khong can CSV ROS)')
    args = parser.parse_args()

    pkg_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
    params = load_robot_params(pkg_root)
    v_max = float(params.get('v_max', 0.80))
    w_max = float(params.get('w_max', 3.00))

    default_matlab_dir = os.path.abspath(os.path.join(pkg_root, '..', 'Matlab', 'results'))
    matlab_dir = os.path.abspath(os.path.expanduser(args.matlab_dir)) if args.matlab_dir else default_matlab_dir
    ros_dir = discover_results_dir(args.ros_dir, package_root=pkg_root) if not args.baseline_only else ''
    out_dir = (
        os.path.abspath(os.path.expanduser(args.out_dir))
        if args.out_dir
        else os.path.join(ros_dir if ros_dir else matlab_dir, 'comparison')
    )
    os.makedirs(out_dir, exist_ok=True)

    summary_rows: List[Dict[str, Any]] = []
    md_lines: List[str] = [
        '# Bao cao so sanh MATLAB (dong hoc ly tuong) vs ROS 2 / Gazebo',
        '',
        f'- Nguon ROS 2: `{ros_dir or "(khong dung --baseline-only)"}`',
        f'- Nguon MATLAB: `{matlab_dir}`',
        '',
        '## 1. Bam quy dao (Trajectory Tracking)',
        '',
        '| Kich ban | Nguon chuan | Metric | MATLAB | ROS 2 | Delta (ROS-MATLAB) | Thay doi (%) |',
        '|---|---|---|---:|---:|---:|---:|',
    ]
    diag_lines: List[str] = []

    print('=== SO SANH BAM QUY DAO ===')
    for traj, ctrl, label in TRACKING_CASES:
        mat_d, src = _load_or_sim_tracking(traj, ctrl, matlab_dir, params, args.simulate_baseline)
        mat_m = compute_tracking_metrics(mat_d, v_max=v_max, w_max=w_max)

        ros_d = None
        ros_m = None
        if not args.baseline_only:
            ros_path = os.path.join(ros_dir, f'{traj}_{ctrl}.csv')
            if os.path.isfile(ros_path):
                ros_d = load_csv_dict(ros_path)
                if ros_d is not None:
                    ros_m = compute_tracking_metrics(ros_d, v_max=v_max, w_max=w_max)

        for key, m_label in (
            ('mae_ss', 'MAE xac lap (m)'),
            ('rmse_all', 'RMSE toan cuc (m)'),
            ('max_ss', 'Max Err xac lap (m)'),
            ('iae', 'IAE (m.s)'),
        ):
            r_val = ros_m[key] if ros_m else float('nan')
            delta, pct = _delta_and_pct(mat_m[key], r_val)
            md_lines.append(
                f'| {label} | {src} | {m_label} | {_fmt(mat_m[key])} | {_fmt(r_val)} | {_fmt(delta)} | {_fmt(pct, 1)} |'
            )
            summary_rows.append({
                'case': f'{traj}_{ctrl}',
                'baseline_src': src,
                'metric': key,
                'matlab': mat_m[key],
                'ros': r_val,
                'delta': delta,
                'pct': pct,
            })

        if ros_m is not None:
            note = _diagnose_tracking(mat_m, ros_m)
            diag_lines.append(
                f'- **{label}**: {note} | `dt={_fmt(ros_m["dt_mean_ms"], 1)}+/-{_fmt(ros_m["dt_std_ms"], 2)} ms`, '
                f'`TV_w`: {_fmt(mat_m["tv_w"], 2)} -> {_fmt(ros_m["tv_w"], 2)} rad/s, '
                f'`t_settle`: {_fmt(mat_m["t_settle"], 2)} -> {_fmt(ros_m["t_settle"], 2)} s.'
            )
            print(
                f'[{label}] RMSE: MATLAB={_fmt(mat_m["rmse_all"], 4)} vs ROS={_fmt(ros_m["rmse_all"], 4)} | '
                f'MAE_ss: {_fmt(mat_m["mae_ss"], 4)} vs {_fmt(ros_m["mae_ss"], 4)} | '
                f'IAE: {_fmt(mat_m["iae"], 4)} vs {_fmt(ros_m["iae"], 4)}'
            )
        else:
            print(
                f'[{label} ({src})] RMSE={_fmt(mat_m["rmse_all"], 4)} | '
                f'MAE_ss={_fmt(mat_m["mae_ss"], 4)} | Max_ss={_fmt(mat_m["max_ss"], 4)} | '
                f'IAE={_fmt(mat_m["iae"], 4)} | (chua co CSV ROS)'
            )

        out_png = os.path.join(out_dir, f'Compare_{traj}_{ctrl}.png')
        _plot_tracking_overlay(label, mat_d, ros_d, out_png)

    md_lines.extend([
        '',
        '### Chan doan nguyen nhan thay doi (Tracking)',
        '',
        *(diag_lines or ['- Chua co CSV ROS 2 de chan doan.']),
        '',
        '## 2. Dieu khien toi diem / tu the dich (Go-to-Goal)',
        '',
        '| Che do | Nguon chuan | Metric | MATLAB | ROS 2 | Delta (ROS-MATLAB) | Thay doi (%) |',
        '|---|---|---|---:|---:|---:|---:|',
    ])

    print('\n=== SO SANH GO-TO-GOAL ===')
    for mode, label in GTG_CASES:
        mat_d, src = _load_or_sim_gtg(mode, matlab_dir, params, args.simulate_baseline)
        mat_m = compute_gtg_metrics(mat_d, v_max=v_max, w_max=w_max)

        ros_d = None
        ros_m = None
        if not args.baseline_only:
            ros_path = os.path.join(ros_dir, f'goto_{mode}.csv')
            if os.path.isfile(ros_path):
                ros_d = load_csv_dict(ros_path)
                if ros_d is not None:
                    ros_m = compute_gtg_metrics(ros_d, v_max=v_max, w_max=w_max)

        for key, m_label in (
            ('t_end', 'Thoi gian toi dich (s)'),
            ('dist_end', 'Sai so vi tri cuoi (m)'),
            ('ephi_end_abs', 'Sai so goc cuoi (rad)'),
            ('path_len', 'Chieu dai duong di (m)'),
        ):
            r_val = ros_m[key] if ros_m else float('nan')
            delta, pct = _delta_and_pct(mat_m[key], r_val)
            md_lines.append(
                f'| {label} | {src} | {m_label} | {_fmt(mat_m[key])} | {_fmt(r_val)} | {_fmt(delta)} | {_fmt(pct, 1)} |'
            )
            summary_rows.append({
                'case': f'goto_{mode}',
                'baseline_src': src,
                'metric': key,
                'matlab': mat_m[key],
                'ros': r_val,
                'delta': delta,
                'pct': pct,
            })

        if ros_m is not None:
            print(
                f'[{label}] t_end: MATLAB={_fmt(mat_m["t_end"], 2)}s vs ROS={_fmt(ros_m["t_end"], 2)}s | '
                f'dist_end={_fmt(ros_m["dist_end"], 4)}m | |ephi_end|={_fmt(ros_m["ephi_end_abs"], 4)}rad'
            )
        else:
            print(
                f'[{label} ({src})] t_end={_fmt(mat_m["t_end"], 2)}s | '
                f'dist_end={_fmt(mat_m["dist_end"], 4)}m | |ephi_end|={_fmt(mat_m["ephi_end_abs"], 4)}rad | '
                f'path_len={_fmt(mat_m["path_len"], 3)}m'
            )

        out_png = os.path.join(out_dir, f'Compare_GoToGoal_{mode}.png')
        _plot_gtg_overlay(label, mat_d, ros_d, out_png)

    csv_out = os.path.join(out_dir, 'comparison_summary.csv')
    with open(csv_out, 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=['case', 'baseline_src', 'metric', 'matlab', 'ros', 'delta', 'pct'])
        writer.writeheader()
        writer.writerows(summary_rows)

    md_out = os.path.join(out_dir, 'comparison_report.md')
    with open(md_out, 'w', encoding='utf-8') as f:
        f.write('\n'.join(md_lines) + '\n')

    print(f'\n[OK] Da xuat bao cao va do thi so sanh tai: {out_dir}')
    print(f'  - {csv_out}')
    print(f'  - {md_out}')


if __name__ == '__main__':
    main()

