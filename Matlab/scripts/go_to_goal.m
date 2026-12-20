% --- HINH 3.2: SO SANH GO-TO-POSITION (KHONG HUONG) VA GO-TO-POSE (CO HUONG DICH) ---
run('params.m');
q_goal = [goal_x; goal_y; goal_phi];
q0     = q0_gtg;
T = 15; t = 0:Ts:T; N = length(t);
align_exit_tol = max(goal_tol * 2.5, goal_tol + 0.03);

q_pos  = zeros(3, N); q_pos(:,1)  = q0;
q_pose = zeros(3, N); q_pose(:,1) = q0;
u_pos  = zeros(2, N);
u_pose = zeros(2, N);
d_pos  = zeros(1, N);
d_pose = zeros(1, N);

pos_done = false; pos_end_idx = N;
pose_done = false; pose_end_idx = N;
aligning_heading = false;

for k = 1:N
    % --- CACH 1: GO-TO-POSITION (Eq. 3.13 - Khong quan tam huong do) ---
    dx1 = q_goal(1) - q_pos(1,k); dy1 = q_goal(2) - q_pos(2,k);
    d1  = hypot(dx1, dy1);
    d_pos(k) = d1;
    if ~pos_done
        if d1 <= goal_tol
            v1 = 0.0; w1 = 0.0;
            pos_done = true; pos_end_idx = k;
        else
            ephi1 = wrapToPi(atan2(dy1, dx1) - q_pos(3,k));
            if cos(ephi1) >= 0.0
                v1_raw = k_v_gtg * d1;
                ang1   = ephi1;
            else
                v1_raw = -k_v_gtg * d1;
                ang1   = wrapToPi(ephi1 + pi);
            end
            w1_raw = k_w_pos * ang1;
            [~, ~, v1, w1] = inverse_kinematics(v1_raw, w1_raw, r, L, v_max, w_max);
        end
    else
        v1 = 0.0; w1 = 0.0;
    end
    u_pos(:,k) = [v1; w1];
    if k < N
        phi_mid1 = q_pos(3,k) + w1 * Ts / 2;
        q_pos(:,k+1) = [q_pos(1,k) + v1*Ts*cos(phi_mid1);
                        q_pos(2,k) + v1*Ts*sin(phi_mid1);
                        wrapToPi(q_pos(3,k) + w1*Ts)];
    end

    % --- CACH 2: GO-TO-POSE (Eq. 3.15 + can chinh goc cuoi co tre hysteresis) ---
    dx2 = q_goal(1) - q_pose(1,k); dy2 = q_goal(2) - q_pose(2,k);
    D   = hypot(dx2, dy2);
    d_pose(k) = D;
    heading_err = wrapToPi(q_goal(3) - q_pose(3,k));
    if ~pose_done
        if D <= goal_tol || (aligning_heading && D <= align_exit_tol)
            if abs(heading_err) <= phi_tol
                v2 = 0.0; w2 = 0.0;
                aligning_heading = false;
                pose_done = true; pose_end_idx = k;
            else
                aligning_heading = true;
                [~, ~, v2, w2] = inverse_kinematics(0.0, k_phi_align * heading_err, r, L, v_max, w_max);
            end
        else
            aligning_heading = false;
            phiR  = atan2(dy2, dx2);
            alpha = wrapToPi(phiR - q_goal(3));
            beta  = atan(r_shift / max(D, 1e-6));
            if alpha < 0, beta = -beta; end
            if abs(alpha) < abs(beta)
                ephi2 = wrapToPi(phiR - q_pose(3,k) + alpha);
            else
                ephi2 = wrapToPi(phiR - q_pose(3,k) + beta);
            end
            [~, ~, v2, w2] = inverse_kinematics(k_v_gtg * D, k_w_pose * ephi2, r, L, v_max, w_max);
        end
    else
        v2 = 0.0; w2 = 0.0;
    end
    u_pose(:,k) = [v2; w2];
    if k < N
        phi_mid2 = q_pose(3,k) + w2 * Ts / 2;
        q_pose(:,k+1) = [q_pose(1,k) + v2*Ts*cos(phi_mid2);
                         q_pose(2,k) + v2*Ts*sin(phi_mid2);
                         wrapToPi(q_pose(3,k) + w2*Ts)];
    end
end

% --- XUAT CSV DONG BO VOI ROS 2 (de compare_matlab_ros.py doc truc tiep) ---
matlab_root = fileparts(fileparts(mfilename('fullpath')));
res_dir = fullfile(matlab_root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

fid = fopen(fullfile(res_dir, 'goto_position.csv'), 'w');
fprintf(fid, 't,x,y,phi,goal_x,goal_y,goal_phi,dist,v_cmd,w_cmd\n');
for k = 1:pos_end_idx
    fprintf(fid, '%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n', ...
        t(k), q_pos(1,k), q_pos(2,k), q_pos(3,k), goal_x, goal_y, goal_phi, d_pos(k), u_pos(1,k), u_pos(2,k));
end
fclose(fid);

fid = fopen(fullfile(res_dir, 'goto_pose.csv'), 'w');
fprintf(fid, 't,x,y,phi,goal_x,goal_y,goal_phi,dist,v_cmd,w_cmd\n');
for k = 1:pose_end_idx
    fprintf(fid, '%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n', ...
        t(k), q_pose(1,k), q_pose(2,k), q_pose(3,k), goal_x, goal_y, goal_phi, d_pose(k), u_pose(1,k), u_pose(2,k));
end
fclose(fid);
fprintf('  -> Da xuat CSV: results/goto_position.csv (t_end=%.2fs) & results/goto_pose.csv (t_end=%.2fs)\n', ...
    t(pos_end_idx), t(pose_end_idx));

fig_gtg = figure('Units', 'centimeters', 'Position', [2, 2, 18, 7.8]);
subplot(1,2,1);
plot(q_pos(1,1:pos_end_idx), q_pos(2,1:pos_end_idx), 'b--', 'LineWidth', 1.6, 'DisplayName', 'Go-to-Position (Khong huong)'); hold on;
plot(q_pose(1,1:pose_end_idx), q_pose(2,1:pose_end_idx), 'r-', 'LineWidth', 2.0, 'DisplayName', 'Go-to-Pose (Do dung goc 0^\circ)');
quiver(q0(1), q0(2), 0.4*cos(q0(3)), 0.4*sin(q0(3)), 'g', 'LineWidth', 2, 'MaxHeadSize', 0.8, 'DisplayName', 'Huong xuat phat (90^\circ)');
quiver(q_goal(1), q_goal(2), 0.5*cos(q_goal(3)), 0.5*sin(q_goal(3)), 'k', 'LineWidth', 2, 'MaxHeadSize', 0.8, 'DisplayName', 'Huong dich yeu cau (0^\circ)');
xlabel('x (m)'); ylabel('y (m)'); legend('Location', 'northwest'); axis equal; grid on; box on;

subplot(1,2,2);
plot(t(1:pose_end_idx), u_pose(1,1:pose_end_idx), 'b-', 'LineWidth', 1.6, 'DisplayName', 'v(t) (m/s)'); hold on;
plot(t(1:pose_end_idx), u_pose(2,1:pose_end_idx), 'r-.', 'LineWidth', 1.6, 'DisplayName', '\omega(t) (rad/s)');
xlabel('Thoi gian t (s)'); ylabel('Tin hieu dieu khien (Go-to-Pose)');
legend('Location', 'northeast'); grid on; box on;
save_report_fig(fig_gtg, 'Hinh_3_2_DieuKhienDiem_GoToGoal');
