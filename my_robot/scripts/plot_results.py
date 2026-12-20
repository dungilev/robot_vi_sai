#!/usr/bin/env python3
"""
PLOT_RESULTS.PY — Ve do thi ket qua mo phong thuc nghiem trong Gazebo (Do an 3)
Doc cac file CSV va xuat cac anh PNG chat luong cao dua vao Bao cao:
  - Hinh_4_1_GoToGoal_Gazebo.png
  - Hinh_4_2_QuyDaoTron_Gazebo.png
  - Hinh_4_3_TinHieu_Tron_Gazebo.png
  - Hinh_4_4_QuyDaoSo8_Gazebo.png
  - Hinh_4_5_TinHieu_So8_Gazebo.png
Cach chay:
  python3 scripts/plot_results.py
  python3 scripts/plot_results.py --results-dir ~/ros2_ws/results
"""
import argparse
import os
import sys

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from my_robot.logging_utils import discover_results_dir
from my_robot.metrics import compute_gtg_metrics, compute_tracking_metrics, load_csv_dict


def load_csv(filepath):
    """Doc file CSV thanh dict cot -> numpy array, hoac None neu file rong."""
    data = load_csv_dict(filepath)
    if data is None:
        print(f"[Canh bao] File rong (chi co header), bo qua: {filepath}")
    return data


def plot_go_to_goal(results_dir):
    f_pos = os.path.join(results_dir, 'goto_position.csv')
    f_pose = os.path.join(results_dir, 'goto_pose.csv')

    d_pos = load_csv(f_pos) if os.path.exists(f_pos) else None
    d_pose = load_csv(f_pose) if os.path.exists(f_pose) else None

    if d_pos is None and d_pose is None:
        print("[Bo qua] Chua co du lieu Go-to-Goal hop le.")
        return

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5))

    if d_pos is not None:
        ax1.plot(d_pos['x'], d_pos['y'], 'b--', linewidth=1.8, label='Go-to-Position (Khong huong)')
    if d_pose is not None:
        ax1.plot(d_pose['x'], d_pose['y'], 'r-', linewidth=2.0, label='Go-to-Pose (Huong dich 0°)')
        ax2.plot(d_pose['t'], d_pose['v_cmd'], 'b-', linewidth=1.8, label='v(t) (m/s)')
        ax2.plot(d_pose['t'], d_pose['w_cmd'], 'r-.', linewidth=1.8, label='ω(t) (rad/s)')
    elif d_pos is not None:
        ax2.plot(d_pos['t'], d_pos['v_cmd'], 'b--', linewidth=1.5, label='v(t) Go-to-Position (m/s)')
        ax2.plot(d_pos['t'], d_pos['w_cmd'], 'c-.', linewidth=1.5, label='ω(t) Go-to-Position (rad/s)')

    ax1.quiver(0.0, 0.0, 0.0, 0.4, angles='xy', scale_units='xy', scale=1, color='g', width=0.015, label='Xuat phat (90°)')
    ax1.quiver(3.0, 2.0, 0.5, 0.0, angles='xy', scale_units='xy', scale=1, color='k', width=0.015, label='Dich (0°)')
    ax1.set_xlabel('Toa do x (m)')
    ax1.set_ylabel('Toa do y (m)')
    ax1.set_title('Quy dao di chuyen trong Gazebo (Hinh 4.1)')
    ax1.legend(loc='upper left')
    ax1.grid(True)
    ax1.axis('equal')

    ax2.set_xlabel('Thoi gian t (s)')
    ax2.set_ylabel('Tin hieu van toc')
    ax2.set_title('Dap ung van toc v(t) va omega(t)')
    ax2.legend(loc='upper right')
    ax2.grid(True)

    plt.tight_layout()
    out_path = os.path.join(results_dir, 'Hinh_4_1_GoToGoal_Gazebo.png')
    plt.savefig(out_path, dpi=300)
    plt.close()
    print(f"[OK] Da xuat do thi: {out_path}")

    for label, d in (('Go-to-Position', d_pos), ('Go-to-Pose', d_pose)):
        if d is not None:
            m = compute_gtg_metrics(d)
            print(
                f"  [{label}] t_end={m['t_end']:.2f}s | dist_end={m['dist_end']:.4f}m | "
                f"|ephi_end|={m['ephi_end_abs']:.4f}rad | path_len={m['path_len']:.3f}m"
            )


def plot_tracking(results_dir, traj_name, title_prefix, fig_xy_name, fig_ctrl_name):
    controllers = ['linear', 'lyapunov', 'fuzzy']
    colors = {'linear': 'blue', 'lyapunov': 'green', 'fuzzy': 'red'}
    labels = {'linear': 'Tuyen tinh (Linear)', 'lyapunov': 'Phi tuyen (Lyapunov)', 'fuzzy': 'Mo (Fuzzy TS)'}

    data_dict = {}
    for ctrl in controllers:
        f = os.path.join(results_dir, f'{traj_name}_{ctrl}.csv')
        if os.path.exists(f):
            loaded = load_csv(f)
            if loaded is not None:
                data_dict[ctrl] = loaded

    if not data_dict:
        print(f"[Bo qua] Chua co du lieu hop le cho quy dao: {traj_name}")
        return

    # 1. DO THI QUY DAO MAT PHANG XY
    plt.figure(figsize=(7.5, 7.0))
    first_data = list(data_dict.values())[0]
    plt.plot(first_data['xr'], first_data['yr'], 'k--', linewidth=2.0, label='Quy dao tham chieu')

    for ctrl, d in data_dict.items():
        plt.plot(d['x'], d['y'], color=colors[ctrl], linewidth=1.8, label=labels[ctrl])

    plt.plot(first_data['x'][0], first_data['y'][0], 'mo', markersize=8, label='Xuat phat q0')
    plt.xlabel('Toa do x (m)')
    plt.ylabel('Toa do y (m)')
    plt.title(f'So sanh bam quy dao {title_prefix} trong Gazebo')
    plt.legend(loc='best')
    plt.grid(True)
    plt.axis('equal')
    plt.tight_layout()
    out_xy = os.path.join(results_dir, fig_xy_name)
    plt.savefig(out_xy, dpi=300)
    plt.close()
    print(f"[OK] Da xuat do thi: {out_xy}")

    # 2. DO THI 4 O: v(t), w(t), ed(t), ephi(t)
    _, axes = plt.subplots(2, 2, figsize=(13, 8))
    subplot_specs = [
        (axes[0, 0], 'v_cmd', 'v (m/s)', 'Van toc dai v(t)', 'vr', 'vr (Dat)'),
        (axes[0, 1], 'w_cmd', 'omega (rad/s)', 'Van toc goc omega(t)', 'wr', 'wr (Dat)'),
        (axes[1, 0], 'ed', 'Sai so ed (m)', 'Sai so khoang cach ed(t)', None, None),
        (axes[1, 1], 'ephi', 'Sai so goc ephi (rad)', 'Sai so goc ephi(t)', None, None),
    ]
    for ax, col, ylabel, title, ref_col, ref_lbl in subplot_specs:
        if ref_col:
            ax.plot(first_data['t'], first_data[ref_col], 'k--', linewidth=1.5, label=ref_lbl)
        for ctrl, d in data_dict.items():
            ax.plot(d['t'], d[col], color=colors[ctrl], linewidth=1.5, label=labels[ctrl])
        ax.set_xlabel('Thoi gian t (s)')
        ax.set_ylabel(ylabel)
        ax.set_title(title)
        ax.legend()
        ax.grid(True)

    plt.tight_layout()
    out_ctrl = os.path.join(results_dir, fig_ctrl_name)
    plt.savefig(out_ctrl, dpi=300)
    plt.close()
    print(f"[OK] Da xuat do thi: {out_ctrl}")

    print(f"  --- Chi so danh gia ({title_prefix}) ---")
    print("  Bo dieu khien | MAE_ss (m) | RMSE_all (m) | Max_ss (m) | IAE (m.s) | v_lag | w_lag")
    for ctrl, d in data_dict.items():
        m = compute_tracking_metrics(d)
        v_lag = f"{m['v_lag_rmse']:.4f}" if np.isfinite(m['v_lag_rmse']) else "  N/A "
        w_lag = f"{m['w_lag_rmse']:.4f}" if np.isfinite(m['w_lag_rmse']) else "  N/A "
        print(
            f"  {ctrl:<13} | {m['mae_ss']:10.5f} | {m['rmse_all']:12.5f} | "
            f"{m['max_ss']:10.5f} | {m['iae']:9.5f} | {v_lag} | {w_lag}"
        )


def main():
    parser = argparse.ArgumentParser(description='Ve do thi ket qua tu thu muc CSV')
    parser.add_argument('--results-dir', default='', help='Duong dan thu muc chua file CSV')
    args = parser.parse_args()

    package_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
    results_dir = discover_results_dir(args.results_dir, package_root=package_root)

    print(f"=== Doc du lieu CSV tu: {results_dir} ===")
    plot_go_to_goal(results_dir)
    plot_tracking(results_dir, 'circle', 'Duong tron', 'Hinh_4_2_QuyDaoTron_Gazebo.png', 'Hinh_4_3_TinHieu_Tron_Gazebo.png')
    plot_tracking(results_dir, 'figure8', 'Hinh so 8', 'Hinh_4_4_QuyDaoSo8_Gazebo.png', 'Hinh_4_5_TinHieu_So8_Gazebo.png')


if __name__ == '__main__':
    main()
