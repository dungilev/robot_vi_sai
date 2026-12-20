# Đồ án 3: Mô hình hóa & Điều khiển Robot Di động Vi sai (Differential Drive Mobile Robot)

Dự án mô hình hóa động học, thiết kế và so sánh các bộ điều khiển cho robot di động hai bánh vi sai trên **MATLAB** và kiểm chứng động lực học 3D trên **ROS 2 Humble & Gazebo Classic**.

Cơ sở lý thuyết tham khảo theo giáo trình *Wheeled Mobile Robotics: From Fundamentals Towards Autonomous Systems* (Klančar et al., Elsevier, 2017 — Chương 2 & 3).

---

## 1. Cấu trúc thư mục

```text
├── LE_TIEN_DUNG_20250814E.docx     # Báo cáo chính (đã bổ sung Mục VI: thông số ROS 2, kết quả 30 Hz & so sánh MATLAB)
├── Matlab/
│   ├── startup.m                   # Khởi tạo đường dẫn thư mục dự án
│   ├── results.m                   # Chạy toàn bộ kịch bản & xuất ảnh báo cáo
│   ├── parameters/params.m         # Thông số robot & bộ điều khiển (đồng bộ 1-1 với my_robot/config/params.yaml)
│   ├── kinematics/                 # Động học thuận, nghịch & phép biến đổi sai số Kanayama
│   ├── trajectories/               # Quỹ đạo chuẩn (Hình tròn 25 s & Hình số 8 30 s)
│   ├── controllers/                # Linear (Pole Placement), Lyapunov, Fuzzy Takagi-Sugeno, PID (tham khảo cũ)
│   ├── scripts/                    # Kiểm chứng động học, Go-to-Goal, so sánh 3 bộ điều khiển (xuất CSV đồng bộ ROS 2)
│   └── results/                    # Đồ thị kết quả mô phỏng MATLAB (600 DPI)
├── my_robot/                       # Package ROS 2 Humble (ament_cmake_python)
│   ├── config/                     # params.yaml, gazebo_params.yaml (/clock 300 Hz)
│   ├── urdf/robot.urdf.xacro       # Mô hình vật lý & plugin diff_drive / joint_state_publisher
│   ├── worlds/empty_robot.world    # Thế giới Gazebo ODE 1000 Hz
│   ├── launch/                     # display, sim, teleop, go_to_goal, tracking launch files
│   ├── rviz/                       # urdf.rviz, nav.rviz
│   ├── my_robot/                   # Thư viện Python (kinematics, trajectories, controllers, metrics, ros_utils, logging_utils)
│   ├── scripts/                    # go_to_goal_node.py, tracking_node.py, plot_results.py, bag_to_csv.py, compare_matlab_ros.py
│   └── tests/test_vs_matlab.py     # Unit test (18/18 passed, gồm kiểm tra đồng bộ params.m <-> params.yaml)
├── ros2_results/                   # Dữ liệu thực nghiệm Gazebo 30 Hz (8 CSV kèm v_act/w_act, Hinh_4_1..4_5 & comparison/)
├── Robotvisai/                     # Ảnh & video demo mô phỏng 3D trên ROS 2 & Gazebo
└── Word/                           # Các báo cáo thành phần (đã thống nhất Bao_Cao_Thiet_Ke_URDF_Robot_Vi_Sai.docx)
```

---

## 2. Thông số đồng bộ giữa MATLAB & ROS 2 / Gazebo

### Thông số động học & điều khiển chung (`params.m` ↔ `params.yaml`)
| Thông số | Ký hiệu | Giá trị |
|---|:---:|:---:|
| Bán kính bánh xe chủ động | `r` | `0.10 m` |
| Khoảng cách giữa hai bánh xe | `L` | `0.50 m` |
| Vận tốc dài / góc tối đa | `v_max` / `w_max` | `0.80 m/s` / `3.00 rad/s` |
| Chu kỳ trích mẫu | `Ts` | `0.033 s (~30 Hz)` |
| Linear (hệ số cố định) | `Kx_lin`, `Kphi_lin`, `Ky_lin` | `3.0`, `3.0`, `15.0` |
| Lyapunov (thích nghi) | `zeta`, `g` | `0.9`, `85` |
| Fuzzy TS 9 luật | `Kx_fuzzy`, `ey_max`, `ep_max` | `1.5`, `0.20 m`, `0.40 rad` |
| Go-to-Goal | `r_shift`, `goal_tol`, `phi_tol` | `0.30 m`, `0.02 m`, `0.05 rad` |

### Thông số vật lý bổ sung riêng trên Gazebo (thống nhất theo `my_robot/urdf/robot.urdf.xacro`)
- Kích thước thân xe: `0.50 × 0.40 × 0.20 m`; độ dày bánh: `0.05 m`; bán kính caster: `0.10 m`.
- Khối lượng (giả định robot AGV ~7 kg): thân `5.0 kg`, mỗi bánh `0.8 kg`, caster `0.5 kg` (tổng `7.1 kg`).
- Vị trí caster: `x = 0.35 m` (từ gốc chassis); trọng tâm thân hạ thấp `z = 0.03 m`.
- Ma sát sàn: bánh chủ động `mu1 = mu2 = 1.0`; caster cố định `mu1 = mu2 = 0.001`.
- Giới hạn chấp hành: `max_wheel_torque = 20 N·m`, `max_wheel_acceleration = 10.0 rad/s²`.
- Định thời: ODE `1000 Hz` (`0.001 s`), `/odom` & `/joint_states` `50 Hz`, `/clock` `300 Hz` (truyền chuẩn qua `params_file`, thực đo `~250 Hz`, chu kỳ điều khiển `dt = 33.0 ± 1.7–2.0 ms`).

---

## 3. Kết quả so sánh MATLAB (`ideal_sim`) vs ROS 2 / Gazebo (30 Hz)

| Kịch bản | `RMSE_all` (m)<br>MATLAB → ROS | `MAE_ss` (m)<br>MATLAB → ROS | `IAE` (m·s)<br>MATLAB → ROS | `v_lag` / `w_lag` | `TV_w` (rad/s)<br>MATLAB → ROS |
|---|:---:|:---:|:---:|:---:|:---:|
| **Circle - Linear** | `0.0627 → 0.0731` (+16.5%) | `0.00005 → 0.00264` | `0.3235 → 0.4473` (+38.3%) | `0.0352 / 0.2014` | `0.15 → 0.45` |
| **Circle - Lyapunov** | `0.0623 → 0.0749` (+20.2%) | `0.00000 → 0.00219` | `0.3028 → 0.4406` (+45.5%) | `0.0503 / 0.2677` | `0.15 → 0.98` |
| **Circle - Fuzzy TS** | `0.0697 → 0.0787` (+12.9%) | `0.00032 → 0.00319` | `0.4328 → 0.5514` (+27.4%) | `0.0284 / 0.1820` | `0.12 → 0.42` |
| **Figure8 - Linear** | `0.0389 → 0.0438` (+12.5%) | `0.00052 → 0.00258` | `0.2351 → 0.3183` (+35.4%) | `0.0220 / 0.1683` | `0.42 → 0.51` |
| **Figure8 - Lyapunov** | `0.0381 → 0.0431` (+13.3%) | `0.00042 → 0.00241` | `0.2252 → 0.3021` (+34.1%) | `0.0246 / 0.1876` | `0.43 → 0.54` |
| **Figure8 - Fuzzy TS** | `0.0510 → 0.0551` (+8.1%) | `0.00207 → 0.00408` | `0.4491 → 0.5249` (+16.9%) | `0.0171 / 0.1463` | `0.40 → 0.48` |

- **Go-to-Position**: `t_end` `8.18 → 8.13 s` (-0.6%), `dist_end = 0.0198 m`, `|ephi_end| = 0.5372 rad`.
- **Go-to-Pose**: `t_end` `8.25 → 8.28 s` (+0.4%), `dist_end = 0.0196 m`, `|ephi_end| = 0.0007 rad`.

![So sánh Circle - Lyapunov](ros2_results/comparison/Compare_circle_lyapunov.png)
![So sánh Figure8 - Fuzzy TS](ros2_results/comparison/Compare_figure8_fuzzy.png)

*(Chi tiết phân tích nguyên nhân sai lệch và đầy đủ 11 đồ thị nằm trong `LE_TIEN_DUNG_20250814E.docx` và `ros2_results/comparison/comparison_report.md`.)*

---

## 4. Hướng dẫn chạy nhanh

### Trên MATLAB
Mở thư mục `Matlab/` và chạy lệnh `results` trong Command Window để xuất ảnh 600 DPI và CSV đồng bộ vào `Matlab/results/`.

### Trên Ubuntu (ROS 2 Humble)
```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/ros2_ws/src
ln -sfn "$(pwd)/my_robot" ~/ros2_ws/src/my_robot
cd ~/ros2_ws
colcon build --symlink-install --packages-select my_robot
source install/setup.bash

# Unit test
colcon test --packages-select my_robot && colcon test-result --verbose

# Mô phỏng Gazebo + RViz2
ros2 launch my_robot go_to_goal.launch.py mode:=pose
ros2 launch my_robot tracking.launch.py trajectory:=circle controller:=linear

# Xuất đồ thị và báo cáo so sánh MATLAB vs ROS 2
python3 src/my_robot/scripts/plot_results.py
python3 src/my_robot/scripts/compare_matlab_ros.py --ros-dir ~/ros2_ws/results
```
