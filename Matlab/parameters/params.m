%% ========================================================================
%% PARAMS.M — Thong so vat ly Robot vi sai va He so cac bo dieu khien
%% ========================================================================
r     = 0.10;     % Ban kinh banh xe chu dong (m)
L     = 0.50;     % Khoang cach 2 banh xe (m)
v_max = 0.80;     % Van toc dai toi da (m/s)
w_max = 3.00;     % Van toc goc toi da (rad/s)
Ts    = 0.033;    % Chu ky trích mau (s) ~ 30 Hz

% 1. Tham so Bo dieu khien Tuyen tinh (Muc 3.3.5 - Listing 3.8 trang 105)
use_constant_linear_gains = true; 
Kx_lin   = 3.0;     % He so trang thai doc truc ex (Dong 32 Listing 3.8)
Kphi_lin = 3.0;     % He so trang thai goc huong e_phi (Dong 32 Listing 3.8)
Ky_lin   = 15.0;    % He so trang thai lech ngang ey (Eq. 3.41)

% 2. Tham so chung cho Gán điểm cực thích nghi & Lyapunov (Listing 3.8 & 3.9)
zeta = 0.9;   g = 85;

% 3. He so Bo dieu khien Mo Takagi-Sugeno (9 luat)
Kx_fuzzy = 1.5;
ey_max   = 0.20;  % Mien chuan hoa sai so ngang ey (m)
ep_max   = 0.40;  % Mien chuan hoa sai so goc e_phi (rad)
% Bảng 9 luật ĐÚNG DẤU theo hệ tọa độ Kanayama:
% Hàng 1 (ey = N < 0: lệch trái -> cần rẽ phải: âm)
% Hàng 3 (ey = P > 0: lệch phải -> cần rẽ trái: dương)
dw_rules = [-2.5, -1.5, -0.2; ...   % ey là N (Âm)
            -1.2,  0.0,  1.2; ...   % ey là Z (Không)
             0.2,  1.5,  2.5];      % ey là P (Dương)