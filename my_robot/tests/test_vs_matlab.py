"""
TEST_VS_MATLAB.PY — Kiem tra tinh toan Python dong bo voi MATLAB va logic an toan ROS 2
Chay test: python3 -m unittest tests/test_vs_matlab.py
"""
import math
import os
import re
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml

# Them thu muc package vao sys.path de chay duoc ca khi chua colcon build
PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, PKG_ROOT)

from my_robot.controllers import ctrl_fuzzy, ctrl_go_to_goal, ctrl_linear, ctrl_lyapunov
from my_robot.kinematics import forward_kinematics, inverse_kinematics, kanayama_err, wrap_to_pi
from my_robot.logging_utils import resolve_results_dir, write_csv_if_nonempty
from my_robot.metrics import (
    compute_gtg_metrics,
    compute_tracking_metrics,
    load_csv_dict,
    simulate_ideal_go_to_goal,
    simulate_ideal_tracking,
)
from my_robot.trajectories import (
    circle_trajectory,
    figure8_trajectory,
    get_initial_pose,
    get_trajectory_duration,
    sample_trajectory_path,
)
from scripts.bag_to_csv import export_go_to_goal_csv, export_tracking_csv


class TestKinematics(unittest.TestCase):
    def test_forward_kinematics(self):
        v, w = forward_kinematics(10.0, 10.0, r=0.10, L=0.50)
        self.assertAlmostEqual(v, 1.0)
        self.assertAlmostEqual(w, 0.0)

        v, w = forward_kinematics(-10.0, 10.0, r=0.10, L=0.50)
        self.assertAlmostEqual(v, 0.0)
        self.assertAlmostEqual(w, 4.0)

    def test_inverse_kinematics_and_saturation(self):
        wR, wL, vsat, wsat = inverse_kinematics(0.5, 1.0, r=0.10, L=0.50, v_max=0.8, w_max=3.0)
        self.assertAlmostEqual(vsat, 0.5)
        self.assertAlmostEqual(wsat, 1.0)
        self.assertAlmostEqual(wR, (0.5 + 1.0 * 0.25) / 0.1)
        self.assertAlmostEqual(wL, (0.5 - 1.0 * 0.25) / 0.1)

        _, _, vsat_max, wsat_max = inverse_kinematics(2.0, 5.0, v_max=0.8, w_max=3.0)
        self.assertAlmostEqual(vsat_max, 0.8)
        self.assertAlmostEqual(wsat_max, 3.0)

    def test_kanayama_err(self):
        ex, ey, ephi, ed = kanayama_err(xr=2.0, yr=1.0, phir=0.2, x=0.0, y=0.0, phi=0.0)
        self.assertAlmostEqual(ex, 2.0)
        self.assertAlmostEqual(ey, 1.0)
        self.assertAlmostEqual(ephi, 0.2)
        self.assertAlmostEqual(ed, math.sqrt(5.0))

        ex2, ey2, ephi2, _ = kanayama_err(xr=1.0, yr=3.0, phir=math.pi / 2, x=0.0, y=0.0, phi=math.pi / 2)
        self.assertAlmostEqual(ex2, 3.0)
        self.assertAlmostEqual(ey2, -1.0)
        self.assertAlmostEqual(ephi2, 0.0)


class TestTrajectories(unittest.TestCase):
    def test_circle(self):
        pt0 = circle_trajectory(0.0)
        self.assertAlmostEqual(pt0['xr'], 1.0)
        self.assertAlmostEqual(pt0['yr'], 0.0)
        self.assertAlmostEqual(pt0['vr'], 0.4)
        self.assertAlmostEqual(pt0['wr'], 0.4)
        self.assertAlmostEqual(pt0['phir'], math.pi / 2.0)
        self.assertEqual(get_trajectory_duration('circle'), 25.0)

    def test_figure8(self):
        pt0 = figure8_trajectory(0.0)
        self.assertAlmostEqual(pt0['xr'], 1.1)
        self.assertAlmostEqual(pt0['yr'], 0.9)
        q0 = get_initial_pose('figure8')
        self.assertAlmostEqual(q0[0], 1.10)
        self.assertAlmostEqual(q0[1], 0.65)
        self.assertAlmostEqual(q0[2], 0.0)
        self.assertEqual(get_trajectory_duration('figure8'), 30.0)

    def test_sample_trajectory_path_and_invalid_name(self):
        pts = sample_trajectory_path('circle', dt=0.5)
        self.assertEqual(len(pts), 51)
        self.assertAlmostEqual(pts[0]['xr'], 1.0)
        with self.assertRaises(ValueError):
            get_trajectory_duration('spiral')
        with self.assertRaises(ValueError):
            get_initial_pose('spiral')


class TestControllers(unittest.TestCase):
    def test_linear_constant_gains(self):
        v, w = ctrl_linear(ex=0.1, ey=0.2, ephi=0.05, vr=0.4, wr=0.4,
                           use_constant_gains=True, Kx_lin=3.0, Kphi_lin=3.0, Ky_lin=15.0)
        expected_v = 0.4 * math.cos(0.05) + 3.0 * 0.1
        expected_w = 0.4 + 15.0 * 0.2 + 3.0 * 0.05
        self.assertAlmostEqual(v, expected_v)
        self.assertAlmostEqual(w, expected_w)

    def test_lyapunov_sinc_zero(self):
        v, w = ctrl_lyapunov(ex=0.1, ey=0.2, ephi=0.0, vr=0.4, wr=0.4, zeta=0.9, g=85.0)
        Kx = 2.0 * 0.9 * math.sqrt(0.4**2 + 85.0 * 0.4**2)
        expected_v = 0.4 + Kx * 0.1
        expected_w = 0.4 + 85.0 * 0.4 * 1.0 * 0.2 + Kx * 0.0
        self.assertAlmostEqual(v, expected_v)
        self.assertAlmostEqual(w, expected_w)

    def test_fuzzy_zero_error_and_rule_validation(self):
        v, w = ctrl_fuzzy(ex=0.0, ey=0.0, ephi=0.0, vr=0.4, wr=0.4)
        self.assertAlmostEqual(v, 0.4)
        self.assertAlmostEqual(w, 0.4)
        with self.assertRaises(ValueError):
            ctrl_fuzzy(0.0, 0.0, 0.0, 0.4, 0.4, dw_rules=[0.0, 1.0])

    def test_go_to_goal_pose_heading_alignment_and_hysteresis(self):
        # Da vao trong goal_tol (0.01 < 0.02) nhung goc con lech 0.4 rad (> phi_tol=0.05) -> chua duoc dung!
        res = ctrl_go_to_goal(
            x=2.995, y=2.0, phi=0.4,
            goal_x=3.0, goal_y=2.0, goal_phi=0.0,
            mode='pose', goal_tol=0.02, phi_tol=0.05, k_phi_align=2.5,
        )
        self.assertFalse(res.reached)
        self.assertTrue(res.aligning_heading)
        self.assertAlmostEqual(res.v_cmd, 0.0)
        self.assertAlmostEqual(res.w_cmd, -1.0)

        # Giu vung tre khi xe rung nhe ra 0.03m trong luc xoay tai cho
        res_hyst = ctrl_go_to_goal(
            x=2.97, y=2.0, phi=0.2,
            goal_x=3.0, goal_y=2.0, goal_phi=0.0,
            mode='pose', goal_tol=0.02, phi_tol=0.05, k_phi_align=2.5,
            aligning_heading=True,
        )
        self.assertFalse(res_hyst.reached)
        self.assertTrue(res_hyst.aligning_heading)
        self.assertAlmostEqual(res_hyst.v_cmd, 0.0)

        # Khi ca vi tri va goc deu dat nguong -> dung han
        res_done = ctrl_go_to_goal(
            x=2.995, y=2.0, phi=0.02,
            goal_x=3.0, goal_y=2.0, goal_phi=0.0,
            mode='pose', goal_tol=0.02, phi_tol=0.05,
        )
        self.assertTrue(res_done.reached)
        self.assertAlmostEqual(res_done.v_cmd, 0.0)
        self.assertAlmostEqual(res_done.w_cmd, 0.0)

    def test_go_to_goal_position_and_invalid_mode(self):
        res_pos = ctrl_go_to_goal(
            x=2.995, y=2.0, phi=1.5,
            goal_x=3.0, goal_y=2.0, goal_phi=0.0,
            mode='position', goal_tol=0.02,
        )
        self.assertTrue(res_pos.reached)
        with self.assertRaises(ValueError):
            ctrl_go_to_goal(0.0, 0.0, 0.0, 1.0, 1.0, 0.0, mode='unknown')


class TestLoggingAndConfigFiles(unittest.TestCase):
    def test_write_csv_never_overwrites_with_empty_rows(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            csv_path = os.path.join(tmpdir, 'goto_pose.csv')
            headers = ['t', 'x', 'y']
            # Lan 1: ghi du lieu hop le
            self.assertTrue(write_csv_if_nonempty(csv_path, headers, [[0.0, 1.0, 2.0]]))
            # Lan 2: rows rong -> khong duoc phep ghi de
            self.assertFalse(write_csv_if_nonempty(csv_path, headers, []))
            with open(csv_path, 'r', encoding='utf-8') as f:
                lines = f.read().strip().splitlines()
            self.assertEqual(len(lines), 2)

    def test_resolve_results_dir(self):
        default_dir = resolve_results_dir('')
        self.assertEqual(default_dir, os.path.abspath(os.path.join(os.getcwd(), 'results')))
        custom_dir = resolve_results_dir('/tmp/my_robot_results')
        self.assertEqual(custom_dir, '/tmp/my_robot_results')

    def test_bag_export_helpers(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            odoms = [(10.0, 1.0, 0.0, math.pi / 2), (10.5, 0.98, 0.2, math.pi / 2 + 0.2)]
            cmds = [(10.0, 0.4, 0.4)]
            out_track = export_tracking_csv(odoms, cmds, 'circle', 'linear', tmpdir, 0.10, 0.50, 0.80, 3.00)
            self.assertIsNotNone(out_track)
            self.assertTrue(os.path.isfile(out_track))

            out_gtg = export_go_to_goal_csv(odoms, cmds, 'pose', 3.0, 2.0, 0.0, tmpdir)
            self.assertIsNotNone(out_gtg)
            self.assertTrue(os.path.isfile(out_gtg))

    def test_yaml_xml_and_rviz_configs_valid(self):
        for rel_yaml in ('config/params.yaml', 'config/gazebo_params.yaml', 'rviz/urdf.rviz', 'rviz/nav.rviz'):
            with open(os.path.join(PKG_ROOT, rel_yaml), 'r', encoding='utf-8') as f:
                parsed = yaml.safe_load(f)
            self.assertIsInstance(parsed, dict, msg=f"Invalid YAML in {rel_yaml}")

        for rel_xml in ('package.xml', 'urdf/robot.urdf.xacro', 'worlds/empty_robot.world'):
            ET.parse(os.path.join(PKG_ROOT, rel_xml))


class TestMetricsAndSync(unittest.TestCase):
    def test_ideal_tracking_and_velocity_lag(self):
        with open(os.path.join(PKG_ROOT, 'config', 'params.yaml'), 'r', encoding='utf-8') as f:
            params = yaml.safe_load(f)['/**']['ros__parameters']

        for ctrl in ('linear', 'lyapunov', 'fuzzy'):
            sim = simulate_ideal_tracking('circle', ctrl, params)
            m = compute_tracking_metrics(sim, v_max=params['v_max'], w_max=params['w_max'])
            self.assertLess(m['mae_ss'], 0.08, msg=f"{ctrl} MAE_ss qua lon: {m['mae_ss']}")
            self.assertGreater(m['iae'], 0.0)
            self.assertTrue(math.isnan(m['v_lag_rmse']))

        sim_lag = dict(simulate_ideal_tracking('circle', 'linear', params))
        sim_lag['v_act'] = sim_lag['v_cmd'] - 0.05
        sim_lag['w_act'] = sim_lag['w_cmd'] - 0.10
        m_lag = compute_tracking_metrics(sim_lag)
        self.assertAlmostEqual(m_lag['v_lag_rmse'], 0.05, places=6)
        self.assertAlmostEqual(m_lag['w_lag_rmse'], 0.10, places=6)

    def test_ideal_go_to_goal_and_csv_loader(self):
        with open(os.path.join(PKG_ROOT, 'config', 'params.yaml'), 'r', encoding='utf-8') as f:
            params = yaml.safe_load(f)['/**']['ros__parameters']

        for mode in ('position', 'pose'):
            sim = simulate_ideal_go_to_goal(mode, params)
            m = compute_gtg_metrics(sim, v_max=params['v_max'], w_max=params['w_max'])
            self.assertLessEqual(m['dist_end'], params['goal_tol'] + 1e-6)
            if mode == 'pose':
                self.assertLessEqual(m['ephi_end_abs'], params['phi_tol'] + 1e-6)

        with tempfile.TemporaryDirectory() as tmpdir:
            csv_path = os.path.join(tmpdir, 'empty.csv')
            with open(csv_path, 'w', encoding='utf-8') as f:
                f.write('t,x,y\n')
            self.assertIsNone(load_csv_dict(csv_path))

            one_row = os.path.join(tmpdir, 'one.csv')
            with open(one_row, 'w', encoding='utf-8') as f:
                f.write('t,x,y\n0.0,1.0,2.0\n')
            loaded = load_csv_dict(one_row)
            self.assertIsNotNone(loaded)
            self.assertEqual(loaded['x'].shape, (1,))
            np.testing.assert_allclose(loaded['y'], [2.0])

    def test_params_yaml_synced_with_matlab_params_m(self):
        params_m = os.path.abspath(os.path.join(PKG_ROOT, '..', 'Matlab', 'parameters', 'params.m'))
        if not os.path.isfile(params_m):
            self.skipTest('Khong tim thay ../Matlab/parameters/params.m')

        with open(os.path.join(PKG_ROOT, 'config', 'params.yaml'), 'r', encoding='utf-8') as f:
            ros_p = yaml.safe_load(f)['/**']['ros__parameters']
        with open(params_m, 'r', encoding='utf-8') as f:
            content = f.read()

        scalar_keys = (
            'r', 'L', 'v_max', 'w_max', 'Ts',
            'Kx_lin', 'Kphi_lin', 'Ky_lin',
            'zeta', 'g',
            'Kx_fuzzy', 'ey_max', 'ep_max',
            'r_shift', 'goal_tol', 'phi_tol',
            'k_v_gtg', 'k_w_pos', 'k_w_pose', 'k_phi_align',
        )
        for key in scalar_keys:
            match = re.search(rf'(?:^|;)\s*{re.escape(key)}\s*=\s*([-+]?\d+(?:\.\d+)?)', content, re.MULTILINE)
            self.assertIsNotNone(match, msg=f'Thieu {key} trong params.m')
            self.assertAlmostEqual(float(match.group(1)), float(ros_p[key]), places=6, msg=f'Lech tham so {key}')

        dw_match = re.search(r'dw_rules\s*=\s*\[(.*?)\];', content, re.DOTALL)
        self.assertIsNotNone(dw_match, msg='Thieu dw_rules trong params.m')
        dw_no_comments = re.sub(r'%[^\n]*', '', dw_match.group(1))
        dw_vals = [float(x) for x in re.findall(r'[-+]?\d+(?:\.\d+)?', dw_no_comments)]
        self.assertEqual(dw_vals, [float(v) for v in ros_p['dw_rules']])


if __name__ == '__main__':
    unittest.main()
