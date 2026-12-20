%% ========================================================================
%% VE_HAM_THUOC_FUZZY.M — Ve va xuat anh 600 DPI cho Ham thuoc Mo (Hinh 3.1)
%% ========================================================================
run('params.m');

fig_fz = figure('Units', 'centimeters', 'Position', [2, 2, 16, 6.5]);

% Đồ thị 1: Hàm thuộc của sai số lệch ngang ey
ey_vec = linspace(-0.3, 0.3, 300);
mu_N_ey = max(0, min(1, -ey_vec/ey_max));
mu_Z_ey = max(0, 1 - abs(ey_vec)/ey_max);
mu_P_ey = max(0, min(1, ey_vec/ey_max));

subplot(1,2,1);
plot(ey_vec, mu_N_ey, 'b--', 'LineWidth', 1.8, 'DisplayName', 'N (Âm)'); hold on;
plot(ey_vec, mu_Z_ey, 'k-',  'LineWidth', 1.8, 'DisplayName', 'Z (Không)');
plot(ey_vec, mu_P_ey, 'r-.', 'LineWidth', 1.8, 'DisplayName', 'P (Dương)');
xlabel('Sai số lệch ngang e_y (m)'); ylabel('Độ thuộc \mu(e_y)');
ylim([0 1.1]); legend('Location', 'best'); grid on; box on;
title('Hàm thuộc biến e_y');

% Đồ thị 2: Hàm thuộc của sai số góc hướng e_phi
ep_vec = linspace(-0.6, 0.6, 300);
mu_N_ep = max(0, min(1, -ep_vec/ep_max));
mu_Z_ep = max(0, 1 - abs(ep_vec)/ep_max);
mu_P_ep = max(0, min(1, ep_vec/ep_max));

subplot(1,2,2);
plot(ep_vec, mu_N_ep, 'b--', 'LineWidth', 1.8, 'DisplayName', 'N (Quay trái)'); hold on;
plot(ep_vec, mu_Z_ep, 'k-',  'LineWidth', 1.8, 'DisplayName', 'Z (Thẳng)');
plot(ep_vec, mu_P_ep, 'r-.', 'LineWidth', 1.8, 'DisplayName', 'P (Quay phải)');
xlabel('Sai số góc hướng e_\phi (rad)'); ylabel('Độ thuộc \mu(e_\phi)');
ylim([0 1.1]); legend('Location', 'best'); grid on; box on;
title('Hàm thuộc biến e_\phi');

save_report_fig(fig_fz, 'Hinh_3_1_HamThuoc_Fuzzy');
fprintf('Đã xuất xong Hình 3.1 (Hàm thuộc Mờ)!\n');