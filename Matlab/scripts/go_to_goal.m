% --- HINH 3.2: SO SANH GO-TO-POSITION (KHONG HUONG) VA GO-TO-POSE (CO HUONG DICH) ---
q_goal = [3.0; 2.0; 0.0];         % Đích tại (3, 2) và yêu cầu đỗ nằm ngang (phi_ref = 0 rad)
q0     = [0.0; 0.0; pi/2];        % Xuất phát tại (0, 0), mũi xe đang dựng đứng 90 độ (pi/2)
r_shift = 0.30;                   % Khoảng cách mở vòng cua (0.3 m)
T = 15; t = 0:Ts:T; N = length(t);

q_pos  = zeros(3, N); q_pos(:,1)  = q0; % Quỹ đạo Cách 1 (Chỉ tới vị trí)
q_pose = zeros(3, N); q_pose(:,1) = q0; % Quỹ đạo Cách 2 (Tới cả vị trí và hướng 0 độ)
u_pose = zeros(2, N);

for k = 1:N-1
    % --- CACH 1: GO-TO-POSITION (Eq. 3.13 - Khong quan tam huong do) ---
    dx1 = q_goal(1) - q_pos(1,k); dy1 = q_goal(2) - q_pos(2,k);
    d1  = hypot(dx1, dy1);
    if d1 > 0.01
        ephi1 = wrapToPi(atan2(dy1, dx1) - q_pos(3,k));
        v1 = min(v_max, max(-v_max, 0.8 * d1 * sign(cos(ephi1))));
        w1 = min(w_max, max(-w_max, 3.5 * atan(tan(ephi1))));
        q_pos(:,k+1) = [q_pos(1,k) + v1*Ts*cos(q_pos(3,k)+w1*Ts/2);
                        q_pos(2,k) + v1*Ts*sin(q_pos(3,k)+w1*Ts/2);
                        wrapToPi(q_pos(3,k) + w1*Ts)];
    else
        q_pos(:,k+1) = q_pos(:,k);
    end

    % --- CACH 2: GO-TO-POSE DUNG HUONG TRUNG GIAN (Eq. 3.15 - Đỗ đúng góc 0 độ) ---
    dx2 = q_goal(1) - q_pose(1,k); dy2 = q_goal(2) - q_pose(2,k);
    D   = hypot(dx2, dy2);
    if D > 0.01
        phiR  = atan2(dy2, dx2);
        alpha = wrapToPi(phiR - q_goal(3));
        beta  = atan(r_shift / D);
        if alpha < 0, beta = -beta; end
        
        if abs(alpha) < abs(beta)
            ephi2 = wrapToPi(phiR - q_pose(3,k) + alpha);
        else
            ephi2 = wrapToPi(phiR - q_pose(3,k) + beta);
        end
        v2 = min(v_max, max(-v_max, 0.8 * D));
        w2 = min(w_max, max(-w_max, 4.0 * ephi2));
        u_pose(:,k) = [v2; w2];
        q_pose(:,k+1) = [q_pose(1,k) + v2*Ts*cos(q_pose(3,k)+w2*Ts/2);
                         q_pose(2,k) + v2*Ts*sin(q_pose(3,k)+w2*Ts/2);
                         wrapToPi(q_pose(3,k) + w2*Ts)];
    else
        q_pose(:,k+1) = q_pose(:,k);
    end
end

fig_gtg = figure('Units', 'centimeters', 'Position', [2, 2, 18, 7.8]);
subplot(1,2,1);
plot(q_pos(1,:), q_pos(2,:), 'b--', 'LineWidth', 1.6, 'DisplayName', 'Go-to-Position (Không hướng)'); hold on;
plot(q_pose(1,:), q_pose(2,:), 'r-', 'LineWidth', 2.0, 'DisplayName', 'Go-to-Pose (Đỗ đúng góc 0^\circ)');
quiver(q0(1), q0(2), 0.4*cos(q0(3)), 0.4*sin(q0(3)), 'g', 'LineWidth', 2, 'MaxHeadSize', 0.8, 'DisplayName', 'Hướng xuất phát (90^\circ)');
quiver(q_goal(1), q_goal(2), 0.5*cos(q_goal(3)), 0.5*sin(q_goal(3)), 'k', 'LineWidth', 2, 'MaxHeadSize', 0.8, 'DisplayName', 'Hướng đích yêu cầu (0^\circ)');
xlabel('x (m)'); ylabel('y (m)'); legend('Location', 'northwest'); axis equal; grid on; box on;

subplot(1,2,2);
plot(t, u_pose(1,:), 'b-', 'LineWidth', 1.6, 'DisplayName', 'v(t) (m/s)'); hold on;
plot(t, u_pose(2,:), 'r-.', 'LineWidth', 1.6, 'DisplayName', '\omega(t) (rad/s)');
xlabel('Thời gian t (s)'); ylabel('Tín hiệu điều khiển (Go-to-Pose)');
legend('Location', 'northeast'); grid on; box on;
save_report_fig(fig_gtg, 'Hinh_3_2_DieuKhienDiem_GoToGoal');