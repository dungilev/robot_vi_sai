# Bao cao so sanh MATLAB (dong hoc ly tuong) vs ROS 2 / Gazebo

- Nguon ROS 2: `/home/dung/ros2_ws/results`
- Nguon MATLAB: `/home/dung/Downloads/Đồ án 3-20261102T061628Z-1-001/Đồ án 3/Matlab/results`

## 1. Bam quy dao (Trajectory Tracking)

| Kich ban | Nguon chuan | Metric | MATLAB | ROS 2 | Delta (ROS-MATLAB) | Thay doi (%) |
|---|---|---|---:|---:|---:|---:|
| Circle - Linear | ideal_sim | MAE xac lap (m) | 0.00005 | 0.00264 | 0.00259 | 5225.5 |
| Circle - Linear | ideal_sim | RMSE toan cuc (m) | 0.06274 | 0.07310 | 0.01035 | 16.5 |
| Circle - Linear | ideal_sim | Max Err xac lap (m) | 0.00115 | 0.00542 | 0.00427 | 372.2 |
| Circle - Linear | ideal_sim | IAE (m.s) | 0.32349 | 0.44731 | 0.12382 | 38.3 |
| Circle - Lyapunov | ideal_sim | MAE xac lap (m) | 0.00000 | 0.00219 | 0.00219 | 275983.4 |
| Circle - Lyapunov | ideal_sim | RMSE toan cuc (m) | 0.06233 | 0.07493 | 0.01260 | 20.2 |
| Circle - Lyapunov | ideal_sim | Max Err xac lap (m) | 0.00003 | 0.00486 | 0.00483 | 19085.0 |
| Circle - Lyapunov | ideal_sim | IAE (m.s) | 0.30277 | 0.44059 | 0.13782 | 45.5 |
| Circle - Fuzzy TS | ideal_sim | MAE xac lap (m) | 0.00032 | 0.00319 | 0.00288 | 912.1 |
| Circle - Fuzzy TS | ideal_sim | RMSE toan cuc (m) | 0.06967 | 0.07866 | 0.00898 | 12.9 |
| Circle - Fuzzy TS | ideal_sim | Max Err xac lap (m) | 0.00890 | 0.01066 | 0.00176 | 19.8 |
| Circle - Fuzzy TS | ideal_sim | IAE (m.s) | 0.43275 | 0.55137 | 0.11862 | 27.4 |
| Figure8 - Linear | ideal_sim | MAE xac lap (m) | 0.00052 | 0.00258 | 0.00206 | 398.0 |
| Figure8 - Linear | ideal_sim | RMSE toan cuc (m) | 0.03890 | 0.04377 | 0.00487 | 12.5 |
| Figure8 - Linear | ideal_sim | Max Err xac lap (m) | 0.00275 | 0.00566 | 0.00291 | 105.6 |
| Figure8 - Linear | ideal_sim | IAE (m.s) | 0.23513 | 0.31829 | 0.08316 | 35.4 |
| Figure8 - Lyapunov | ideal_sim | MAE xac lap (m) | 0.00042 | 0.00241 | 0.00198 | 469.2 |
| Figure8 - Lyapunov | ideal_sim | RMSE toan cuc (m) | 0.03808 | 0.04313 | 0.00505 | 13.3 |
| Figure8 - Lyapunov | ideal_sim | Max Err xac lap (m) | 0.00093 | 0.00611 | 0.00518 | 558.4 |
| Figure8 - Lyapunov | ideal_sim | IAE (m.s) | 0.22523 | 0.30214 | 0.07691 | 34.1 |
| Figure8 - Fuzzy TS | ideal_sim | MAE xac lap (m) | 0.00207 | 0.00408 | 0.00201 | 97.0 |
| Figure8 - Fuzzy TS | ideal_sim | RMSE toan cuc (m) | 0.05101 | 0.05512 | 0.00411 | 8.1 |
| Figure8 - Fuzzy TS | ideal_sim | Max Err xac lap (m) | 0.03374 | 0.03176 | -0.00198 | -5.9 |
| Figure8 - Fuzzy TS | ideal_sim | IAE (m.s) | 0.44910 | 0.52488 | 0.07578 | 16.9 |

### Chan doan nguyen nhan thay doi (Tracking)

- **Circle - Linear**: RMSE toan cuc tang 0.0104 m (16.5%); tre van toc goc (w_lag=0.201 rad/s) do quan tinh/gioi han gia toc banh; tre van toc dai (v_lag=0.035 m/s); lenh w dao dong hon MATLAB do tre vong kin | `dt=33.0+/-2.03 ms`, `TV_w`: 0.15 -> 0.45 rad/s, `t_settle`: 1.19 -> 1.36 s.
- **Circle - Lyapunov**: RMSE toan cuc tang 0.0126 m (20.2%); tre van toc goc (w_lag=0.268 rad/s) do quan tinh/gioi han gia toc banh; tre van toc dai (v_lag=0.050 m/s); lenh w dao dong hon MATLAB do tre vong kin | `dt=33.0+/-1.95 ms`, `TV_w`: 0.15 -> 0.98 rad/s, `t_settle`: 1.09 -> 1.33 s.
- **Circle - Fuzzy TS**: RMSE toan cuc tang 0.0090 m (12.9%); tre van toc goc (w_lag=0.182 rad/s) do quan tinh/gioi han gia toc banh; lenh w dao dong hon MATLAB do tre vong kin | `dt=33.0+/-1.96 ms`, `TV_w`: 0.12 -> 0.42 rad/s, `t_settle`: 1.82 -> 1.92 s.
- **Figure8 - Linear**: RMSE toan cuc tang 0.0049 m (12.5%); tre van toc goc (w_lag=0.168 rad/s) do quan tinh/gioi han gia toc banh | `dt=33.0+/-1.73 ms`, `TV_w`: 0.42 -> 0.51 rad/s, `t_settle`: 1.16 -> 1.16 s.
- **Figure8 - Lyapunov**: RMSE toan cuc tang 0.0050 m (13.3%); tre van toc goc (w_lag=0.188 rad/s) do quan tinh/gioi han gia toc banh; lenh w dao dong hon MATLAB do tre vong kin | `dt=33.0+/-1.92 ms`, `TV_w`: 0.43 -> 0.54 rad/s, `t_settle`: 1.12 -> 1.06 s.
- **Figure8 - Fuzzy TS**: RMSE toan cuc tang 0.0041 m (8.1%); tre van toc goc (w_lag=0.146 rad/s) do quan tinh/gioi han gia toc banh | `dt=33.0+/-1.87 ms`, `TV_w`: 0.40 -> 0.48 rad/s, `t_settle`: 2.31 -> 2.22 s.

## 2. Dieu khien toi diem / tu the dich (Go-to-Goal)

| Che do | Nguon chuan | Metric | MATLAB | ROS 2 | Delta (ROS-MATLAB) | Thay doi (%) |
|---|---|---|---:|---:|---:|---:|
| Go-to-Position | ideal_sim | Thoi gian toi dich (s) | 8.18400 | 8.13200 | -0.05200 | -0.6 |
| Go-to-Position | ideal_sim | Sai so vi tri cuoi (m) | 0.01947 | 0.01976 | 0.00029 | 1.5 |
| Go-to-Position | ideal_sim | Sai so goc cuoi (rad) | 0.52349 | 0.53717 | 0.01367 | 2.6 |
| Go-to-Position | ideal_sim | Chieu dai duong di (m) | 3.64113 | 3.64108 | -0.00005 | -0.0 |
| Go-to-Pose | ideal_sim | Thoi gian toi dich (s) | 8.25000 | 8.28000 | 0.03000 | 0.4 |
| Go-to-Pose | ideal_sim | Sai so vi tri cuoi (m) | 0.01984 | 0.01958 | -0.00026 | -1.3 |
| Go-to-Pose | ideal_sim | Sai so goc cuoi (rad) | 0.00041 | 0.00070 | 0.00029 | 70.1 |
| Go-to-Pose | ideal_sim | Chieu dai duong di (m) | 3.70021 | 3.70175 | 0.00154 | 0.0 |
