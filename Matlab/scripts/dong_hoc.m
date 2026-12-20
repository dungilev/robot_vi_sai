%% ========================================================================
%% BAI1_DONG_HOC.M — Kiem chung Dong hoc Thuan & Nghich (Xuat Hinh 2.1, 2.2)
%% ========================================================================
run('params.m');

% --- HINH 2.1: 4 TRUONG HOP DONG HOC THUAN ---
cases = {
    [4.0;  4.0], 'TH1: Chuyển động thẳng (\omega_L = \omega_R = 4 rad/s)';
    [5.0;  2.5], 'TH2: Rẽ phải (\omega_L = 5, \omega_R = 2.5 rad/s)';
    [2.5;  5.0], 'TH3: Rẽ trái (\omega_L = 2.5, \omega_R = 5 rad/s)';
    [3.0; -3.0], 'TH4: Quay tại chỗ (\omega_L = 3, \omega_R = -3 rad/s)'
};
fig1 = figure('Units', 'centimeters', 'Position', [2, 2, 18, 13]);

for i = 1:4
    wL = cases{i,1}(1); wR = cases{i,1}(2);
    [v, w] = forward_kinematics(wL, wR, r, L);
    
    % BƯỚC 1: Tính toán thời gian T tự động để đi hết đúng 1 vòng tròn
    if abs(w) > 1e-5
        T_case = 2 * pi / abs(w); 
    else
        T_case = 3; % Đối với TH1 (đi thẳng, w = 0), đặt cố định T = 3s để đồ thị vừa vặn
    end
    
    t_case = 0:Ts:T_case; 
    N = length(t_case);
    q = zeros(3, N);
    
    for k = 1:N-1
        phi_mid  = q(3,k) + w * Ts / 2;
        q(1,k+1) = q(1,k) + v * Ts * cos(phi_mid);
        q(2,k+1) = q(2,k) + v * Ts * sin(phi_mid);
        q(3,k+1) = wrapToPi(q(3,k) + w * Ts);
    end
    
    subplot(2,2,i);
    plot(q(1,:), q(2,:), 'b-', 'LineWidth', 1.8); hold on;
    plot(q(1,1), q(2,1), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 6);
    plot(q(1,end), q(2,end), 'rs', 'MarkerFaceColor', 'r', 'MarkerSize', 6);
    xlabel('x (m)'); ylabel('y (m)'); title(cases{i,2}, 'FontSize', 10);
    
    % BƯỚC 2: Loại bỏ xlim, ylim cứng, tính toán giới hạn mềm để vừa khít lưới hiển thị
   % BƯỚC 2: Tính toán giới hạn mềm tạo khung lưới hình vuông
    grid on; box on; 
    axis equal; 
    axis square; % Ép khung đồ thị thành hình vuông
    
    margin = 0.5; % Tăng nhẹ biên để đồ thị thoáng hơn
    
    % Tìm tọa độ tâm và độ bành trướng lớn nhất của quỹ đạo
    x_min = min(q(1,:)); x_max = max(q(1,:));
    y_min = min(q(2,:)); y_max = max(q(2,:));
    
    x_mid = (x_max + x_min) / 2;
    y_mid = (y_max + y_min) / 2;
    max_span = max((x_max - x_min), (y_max - y_min));
    
    % Mở rộng xlim và ylim đều nhau dựa trên max_span
    xlim([x_mid - max_span/2 - margin, x_mid + max_span/2 + margin]);
    ylim([y_mid - max_span/2 - margin, y_mid + max_span/2 + margin]);;
    
    legend('Quỹ đạo', 'Bắt đầu', 'Kết thúc', 'Location', 'best');
end
save_report_fig(fig1, 'Hinh_2_1_DongHocThuan_4TH');

% --- HINH 2.2: KIEM CHUNG DONG HOC NGHICH ---
T_ik = 10; t_ik = 0:Ts:T_ik; N_ik = length(t_ik);
vd = 0.35 + 0.15 * sin(0.6 * t_ik);
wd = 0.80 * cos(0.4 * t_ik);
wR_ik = zeros(1, N_ik); wL_ik = zeros(1, N_ik);
v_rec = zeros(1, N_ik); w_rec = zeros(1, N_ik);
for k = 1:N_ik
    [wR_ik(k), wL_ik(k)] = inverse_kinematics(vd(k), wd(k), r, L, v_max, w_max);
    [v_rec(k), w_rec(k)] = forward_kinematics(wL_ik(k), wR_ik(k), r, L);
end
fig2 = figure('Units', 'centimeters', 'Position', [3, 3, 17, 7.5]);
subplot(1,2,1);
plot(t_ik, vd, 'b-', 'LineWidth', 2.0, 'DisplayName', 'v đặt (m/s)'); hold on;
plot(t_ik, v_rec, 'r--', 'LineWidth', 1.5, 'DisplayName', 'v khôi phục');
plot(t_ik, wd, 'g-', 'LineWidth', 2.0, 'DisplayName', '\omega đặt (rad/s)');
plot(t_ik, w_rec, 'k:', 'LineWidth', 1.5, 'DisplayName', '\omega khôi phục');
xlabel('Thời gian t (s)'); ylabel('Vận tốc thân xe');
legend('Location', 'best'); grid on; box on;
subplot(1,2,2);
plot(t_ik, wR_ik, 'r-', 'LineWidth', 1.6, 'DisplayName', '\omega_R (Bánh phải)'); hold on;
plot(t_ik, wL_ik, 'b-.', 'LineWidth', 1.6, 'DisplayName', '\omega_L (Bánh trái)');
xlabel('Thời gian t (s)'); ylabel('Tốc độ góc bánh xe (rad/s)');
legend('Location', 'best'); grid on; box on;
save_report_fig(fig2, 'Hinh_2_2_KiemChung_DongHocNghich');