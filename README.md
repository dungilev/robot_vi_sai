# Đồ án 3: Mô hình hóa & Điều khiển Robot Di động Vi sai (Differential Drive Mobile Robot)

Dự án mô hình hóa động học, thiết kế và so sánh các bộ điều khiển bám quỹ đạo cho robot di động hai bánh vi sai trên **MATLAB** và kiểm chứng 3D trên **ROS 2 & Gazebo**.

Cơ sở lý thuyết tham khảo theo giáo trình *Wheeled Mobile Robotics: From Fundamentals Towards Autonomous Systems* (Klančar et al., Elsevier, 2017 — Chương 2 & 3).

---

## 1. Cấu trúc thư mục

```text
├── Matlab/
│   ├── startup.m                   # Khởi tạo đường dẫn thư mục dự án
│   ├── results.m                   # Chạy toàn bộ kịch bản & xuất ảnh báo cáo
│   ├── parameters/params.m         # Thông số vật lý (r, L, v_max, w_max, Ts) & tham số điều khiển
│   ├── kinematics/                 # Động học thuận, nghịch & phép biến đổi sai số Kanayama
│   ├── trajectories/               # Quỹ đạo chuẩn (Hình tròn & Hình số 8)
│   ├── controllers/                # Linear (Pole Placement), Lyapunov, Fuzzy Takagi-Sugeno, PID
│   ├── scripts/                    # Kiểm chứng động học, Go-to-Goal, so sánh 3 bộ điều khiển
│   └── results/                    # Đồ thị kết quả mô phỏng MATLAB (600 DPI)
├── Robotvisai/                     # Ảnh & video demo mô phỏng 3D trên ROS 2 & Gazebo
├── Word/                           # Các tài liệu phân tích lý thuyết & báo cáo thành phần
└── LE_TIEN_DUNG_20250814E.docx     # Báo cáo tổng hợp đồ án
```

---

## 2. Thông số vật lý robot vi sai

| Thông số | Ký hiệu | Giá trị |
|---|:---:|:---:|
| Bán kính bánh xe chủ động | `r` | `0.10 m` |
| Khoảng cách giữa hai bánh xe | `L` | `0.50 m` |
| Vận tốc dài tối đa | `v_max` | `0.80 m/s` |
| Vận tốc góc tối đa | `w_max` | `3.00 rad/s` |
| Chu kỳ trích mẫu | `Ts` | `0.033 s (~30 Hz)` |

---

## 3. Các bài toán & Thuật toán đã triển khai

1. **Kiểm chứng Động học Thuận & Nghịch (FK/IK):** 4 kịch bản chuyển động cơ bản (chạy thẳng, rẽ phải, rẽ trái, xoay tại chỗ) và kiểm chứng nghịch đảo vận tốc 2 bánh xe.
2. **Điều khiển tới tư thế tham chiếu (Go-to-Goal):**
   - *Go-to-Position* (đến đúng tọa độ đích, có khâu đảo dấu chống vượt lố).
   - *Go-to-Pose* (sử dụng hướng trung gian để đỗ đúng cả vị trí lẫn góc hướng đích).
3. **Điều khiển bám quỹ đạo (Trajectory Tracking)** dựa trên **Mô hình sai số Kanayama** trong hệ tọa độ thân xe $(e_x, e_y, e_\varphi)$:
   - **Bộ điều khiển Tuyến tính (Linear State Feedback – Gán điểm cực)**
   - **Bộ điều khiển Phi tuyến Lyapunov** *(đảm bảo ổn định tiệm cận toàn cục, hệ số thích nghi theo vận tốc quỹ đạo)*
   - **Bộ điều khiển Mờ Takagi–Sugeno (9 luật)** *(không cần Fuzzy Logic Toolbox)*

---

## 4. Kết quả mô phỏng nổi bật (MATLAB)

### Quỹ đạo hình tròn vs. Quỹ đạo hình số 8
| Quỹ đạo | Bộ điều khiển | MAE xác lập (m) | RMSE toàn cục (m) | Max Error xác lập (m) | IAE (m·s) |
|---|---|:---:|:---:|:---:|:---:|
| **Hình tròn** | Linear | `0.00012` | `0.08757` | `0.00440` | `0.55770` |
| **Hình tròn** | **Lyapunov** | **`0.00000`** | `0.08853` | **`0.00019`** | **`0.55703`** |
| **Hình tròn** | Fuzzy TS | `0.00124` | `0.11361` | `0.04377` | `0.88466` |
| **Hình số 8** | **Linear** | **`0.00061`** | **`0.16562`** | **`0.01083`** | **`1.13788`** |
| **Hình số 8** | Lyapunov | `0.00064` | `0.16583` | `0.01394` | `1.14450` |
| **Hình số 8** | Fuzzy TS | `0.00291` | `0.18378` | `0.06807` | `1.50434` |

![So sánh bám quỹ đạo hình tròn](Matlab/results/Hinh_3_3_QuyDaoTron_BamQuyDao.png)
![So sánh bám quỹ đạo hình số 8](Matlab/results/Hinh_3_5_QuyDaoSo8_BamQuyDao.png)

---

## 5. Hướng dẫn chạy nhanh trên MATLAB

1. Mở MATLAB và trỏ Current Folder về thư mục `Matlab/`.
2. Chạy lệnh `results` trong Command Window để chạy tự động toàn bộ bài kiểm chứng động học, Go-to-Goal và so sánh 3 bộ điều khiển (ảnh xuất vào `Matlab/results/`).
