# my_robot — Package Dieu khien va Mo phong Robot Di dong Vi sai (Do an 3)

Package ROS 2 (Humble) tich hop mo hinh URDF/Gazebo, RViz2, rosbag va cac thuat toan dieu khien (`Go-to-Goal`, `Linear`, `Lyapunov`, `Fuzzy TS`) duoc dong bo tu MATLAB sang Python.

---

## 1. Cau truc thu muc

```text
my_robot/
├── CMakeLists.txt              # Build + cai dat nodes, launch, config, worlds, rviz & pytest
├── package.xml                 # Khai bao package va dependencies ROS 2
├── README.md                   # Huong dan su dung
│
├── config/
│   ├── params.yaml             # Thong so robot, Go-to-Goal, bo dieu khien & luu log
│   └── gazebo_params.yaml      # Cau hinh /clock publish_rate = 300 Hz cho Gazebo Classic
│
├── my_robot/                   # Thu vien Python cot loi
│   ├── __init__.py
│   ├── kinematics.py           # Dong hoc thuan, nghich, sai so Kanayama
│   ├── trajectories.py         # Sinh quy dao Duong tron (25s) va Hinh so 8 (30s)
│   ├── controllers.py          # Go-to-Goal, Linear, Lyapunov, Fuzzy TS
│   ├── logging_utils.py        # Tien ich tim thu muc & ghi CSV an toan
│   └── ros_utils.py            # Tien ich chung ROS 2 (Path, QoS, Odometry, spin)
│
├── scripts/                    # ROS 2 Nodes & cong cu phan tich
│   ├── go_to_goal_node.py      # Dieu khien den diem / goc dich (nhan them /goal_pose tu RViz)
│   ├── tracking_node.py        # Dieu khien bam quy dao + xuat /reference_path, /actual_path, /tracking_error
│   ├── plot_results.py         # Ve Hinh 4.1 -> 4.5 tu CSV
│   └── bag_to_csv.py           # Trich xuat ros2 bag (/odom, /cmd_vel) ra CSV
│
├── launch/
│   ├── display.launch.py       # Kiem tra URDF + TF bang RViz2 & joint_state_publisher_gui
│   ├── sim.launch.py           # Mo Gazebo (/clock 300Hz) + mo kem RViz2 (tat bang gui:=false / rviz:=false)
│   ├── teleop.launch.py        # Mo Gazebo + RViz2 san sang lai thu bang ban phim
│   ├── go_to_goal.launch.py    # Chay thi nghiem Go-to-Goal (mo ca Gazebo + RViz2, nhan /goal_pose)
│   └── tracking.launch.py      # Chay thi nghiem bam quy dao (mo ca Gazebo + RViz2)
│
├── urdf/
│   └── robot.urdf.xacro        # URDF + plugin diff_drive + joint_state_publisher (/joint_states)
├── worlds/
│   └── empty_robot.world       # World Gazebo ODE 1000 Hz
├── rviz/
│   ├── urdf.rviz               # Cau hinh RViz kiem tra URDF (Fixed Frame: base_footprint)
│   └── nav.rviz                # Cau hinh RViz mo phong (TF, Path, Odom, 2D Goal Pose -> /goal_pose)
└── tests/
    └── test_vs_matlab.py       # Unit test (chay qua python3 -m unittest hoac colcon test)
```

---

## 2. Bien dich va kiem tra tren Ubuntu (ROS 2 Humble)

```bash
source /opt/ros/humble/setup.bash

# Lien ket vao workspace (neu chua lam)
mkdir -p ~/ros2_ws/src
ln -s "/home/dung/Downloads/Đồ án 3-20261102T061628Z-1-001/Đồ án 3/my_robot" ~/ros2_ws/src/my_robot

cd ~/ros2_ws
colcon build --symlink-install --packages-select my_robot
source install/setup.bash

# Chay unit test
colcon test --packages-select my_robot
colcon test-result --verbose
```

---

## 3. Huong dan su dung theo tung buoc

### 3.1 Kiem tra URDF & TF doc lap (khong can Gazebo)
```bash
ros2 launch my_robot display.launch.py
```

### 3.2 Lai thu ho vong bang ban phim + kiem tra `/clock`, `/odom`, `/joint_states`
Terminal 1:
```bash
ros2 launch my_robot teleop.launch.py
```
Terminal 2:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Kiem tra tan so `/clock` va `/odom` o Terminal 3:
```bash
ros2 topic hz /clock
ros2 topic hz /odom
```

### 3.3 Thi nghiem 1: Go-to-Goal (mo ca Gazebo + RViz2)
* Khi Gazebo + RViz2 mo len, bam nut **Play (▶)** trong Gazebo de xe chay toi dich mac dinh `(3, 2)` (hoac dung **2D Goal Pose** trong RViz2 de chon dich moi):
  ```bash
  ros2 launch my_robot go_to_goal.launch.py mode:=pose
  ros2 launch my_robot go_to_goal.launch.py mode:=position
  ```

### 3.4 Thi nghiem 2 & 3: Bam quy dao (`circle` / `figure8` x `linear` / `lyapunov` / `fuzzy`)
* Khi Gazebo + RViz2 mo len, bam nut **Play (▶)** trong Gazebo de robot bat dau bam quy dao (them `pause:=false` neu muon tu chay ngay):
```bash
ros2 launch my_robot tracking.launch.py trajectory:=circle controller:=linear
ros2 launch my_robot tracking.launch.py trajectory:=circle controller:=lyapunov
ros2 launch my_robot tracking.launch.py trajectory:=circle controller:=fuzzy

ros2 launch my_robot tracking.launch.py trajectory:=figure8 controller:=linear
ros2 launch my_robot tracking.launch.py trajectory:=figure8 controller:=lyapunov
ros2 launch my_robot tracking.launch.py trajectory:=figure8 controller:=fuzzy
```

Theo doi sai so truc tiep trong luc xe chay bang `rqt_plot`:
```bash
ros2 run rqt_plot rqt_plot /tracking_error/x /tracking_error/y /tracking_error/z
```

---

## 4. Ghi du lieu bang `ros2 bag` va ve do thi

Mac dinh khi chay tu `~/ros2_ws`, CSV ket qua duoc luu an toan vao `~/ros2_ws/results/` (ngoai `src/`).

Ban cung co the ghi bag trong luc chay thi nghiem roi chuyen sang CSV:
```bash
ros2 bag record /odom /cmd_vel /tracking_error /tf /clock -o bags/circle_linear
python3 src/my_robot/scripts/bag_to_csv.py bags/circle_linear --mode tracking --trajectory circle --controller linear
```

Ve tat ca do thi (`Hinh_4_1` den `Hinh_4_5`) va in bang chi so (`MAE_ss`, `RMSE_all`, `Max_ss`, `IAE`):
```bash
cd ~/ros2_ws
python3 src/my_robot/scripts/plot_results.py
```

So sanh truc tiep MATLAB (ly tuong) vs ROS 2 / Gazebo (xuat `comparison_summary.csv`, `comparison_report.md` va anh chong do thi):
```bash
cd ~/ros2_ws
python3 src/my_robot/scripts/compare_matlab_ros.py --ros-dir ~/ros2_ws/results
```
