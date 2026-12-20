%% ========================================================================
%% PARAMS.M — Thong so vat ly Robot vi sai va He so cac bo dieu khien
%% (Dong bo 100% voi my_robot/config/params.yaml trong ROS 2)
%% ========================================================================
r     = 0.10;     % Ban kinh banh xe chu dong (m)
L     = 0.50;     % Khoang cach 2 banh xe (m)
v_max = 0.80;     % Van toc dai toi da (m/s)
w_max = 3.00;     % Van toc goc toi da (rad/s)
Ts    = 0.033;    % Chu ky trich mau (s) ~ 30 Hz

% 1. Tham so Bo dieu khien Tuyen tinh (Muc 3.3.5 - Listing 3.8 trang 105)
use_constant_linear_gains = true;
Kx_lin   = 3.0;     % He so trang thai doc truc ex (Dong 32 Listing 3.8)
Kphi_lin = 3.0;     % He so trang thai goc huong e_phi (Dong 32 Listing 3.8)
Ky_lin   = 15.0;    % He so trang thai lech ngang ey (Eq. 3.41)

% 2. Tham so chung cho Gan diem cuc thich nghi & Lyapunov (Listing 3.8 & 3.9)
zeta = 0.9;   g = 85;

% 3. He so Bo dieu khien Mo Takagi-Sugeno (9 luat)
Kx_fuzzy = 1.5;
ey_max   = 0.20;  % Mien chuan hoa sai so ngang ey (m)
ep_max   = 0.40;  % Mien chuan hoa sai so goc e_phi (rad)
% Bang 9 luat DUNG DAU theo he toa do Kanayama:
% Hang 1 (ey = N < 0: lech trai -> can re phai: am)
% Hang 3 (ey = P > 0: lech phai -> can re trai: duong)
dw_rules = [-2.5, -1.5, -0.2; ...   % ey la N (Am)
            -1.2,  0.0,  1.2; ...   % ey la Z (Khong)
             0.2,  1.5,  2.5];      % ey la P (Duong)

% 4. Tham so Go-to-Goal (Dong bo 100% voi params.yaml trong ROS 2)
q0_gtg      = [0.0; 0.0; pi/2]; % Vi tri xuat phat (0, 0, 90 do)
goal_x      = 3.0;              % Toa do x dich (m)
goal_y      = 2.0;              % Toa do y dich (m)
goal_phi    = 0.0;              % Goc huong dich (rad)
r_shift     = 0.30;             % Khoang cach mo vong cua (m)
goal_tol    = 0.02;             % Nguong sai so vi tri dung xe (m)
phi_tol     = 0.05;             % Nguong sai so goc cuoi mode 'pose' (rad)
k_v_gtg     = 0.8;              % He so van toc dai Go-to-Goal
k_w_pos     = 3.5;              % He so van toc goc mode 'position'
k_w_pose    = 4.0;              % He so van toc goc mode 'pose'
k_phi_align = 2.5;              % He so xoay can chinh goc cuoi mode 'pose'
