%% ========================================================================
%% SO_SANH_QUY_DAO.M — So sanh Linear, Lyapunov, Fuzzy tren 2 Quy dao
%% (Sua nhan cot 1: Linear thay vi PID, xuat CSV dong bo voi ROS 2)
%% ========================================================================
run('params.m');
names       = {'Linear', 'Lyapunov', 'Fuzzy TS'};
ctrl_keys   = {'linear', 'lyapunov', 'fuzzy'};
styles      = {'--', '-', '-.'};
clrs        = {[0 0.4470 0.7410], [0.8500 0.3250 0.0980], [0.4940 0.1840 0.5560]};
traj_labels = {'QuyDaoTron', 'QuyDaoSo8'};
traj_keys   = {'circle', 'figure8'};

matlab_root = fileparts(fileparts(mfilename('fullpath')));
res_dir = fullfile(matlab_root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

for traj_type = 1:2
    [xr, yr, phir, vr, wr, t, N, q0] = get_trajectory(traj_type, Ts);
    Q = cell(1,3); E = cell(1,3); U = cell(1,3);

    for alg = 1:3
        q = zeros(3, N); q(:,1) = q0;
        err = zeros(4, N);   % [ex; ey; ephi; ed]
        u_log = zeros(4, N); % [v; w; wR; wL]

        for k = 1:N
            [ex, ey, ephi, ed] = kanayama_err(xr(k), yr(k), phir(k), q(:,k));
            err(:,k) = [ex; ey; ephi; ed];

            if alg == 1
                [v_cmd, w_cmd] = ctrl_linear(ex, ey, ephi, vr(k), wr(k));
            elseif alg == 2
                [v_cmd, w_cmd] = ctrl_lyapunov(ex, ey, ephi, vr(k), wr(k));
            else
                [v_cmd, w_cmd] = ctrl_fuzzy(ex, ey, ephi, vr(k), wr(k));
            end

            % Qua Dong hoc nghich (IK) -> Toc do 2 banh xe -> Dong hoc thuan (FK)
            [wR, wL] = inverse_kinematics(v_cmd, w_cmd, r, L, v_max, w_max);
            [v, w]   = forward_kinematics(wL, wR, r, L);
            u_log(:,k) = [v; w; wR; wL];

            if k < N
                phi_mid  = q(3,k) + w * Ts / 2;
                q(1,k+1) = q(1,k) + v * Ts * cos(phi_mid);
                q(2,k+1) = q(2,k) + v * Ts * sin(phi_mid);
                q(3,k+1) = wrapToPi(q(3,k) + w * Ts);
            end
        end
        Q{alg} = q; E{alg} = err; U{alg} = u_log;

        % Xuat CSV theo dung cot cua ROS 2 tracking_node.py
        csv_name = sprintf('%s_%s.csv', traj_keys{traj_type}, ctrl_keys{alg});
        fid = fopen(fullfile(res_dir, csv_name), 'w');
        fprintf(fid, 't,x,y,phi,xr,yr,phir,vr,wr,ex,ey,ephi,ed,v_cmd,w_cmd,wL,wR\n');
        for k = 1:N
            fprintf(fid, '%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n', ...
                t(k), q(1,k), q(2,k), q(3,k), ...
                xr(k), yr(k), phir(k), vr(k), wr(k), ...
                err(1,k), err(2,k), err(3,k), err(4,k), ...
                u_log(1,k), u_log(2,k), u_log(4,k), u_log(3,k));
        end
        fclose(fid);
        fprintf('  -> Da xuat CSV: results/%s\n', csv_name);
    end

    % --- HINH QUY DAO (X-Y) VA SAI SO KHOANG CACH E_D(t) ---
    fig_a = figure('Units', 'centimeters', 'Position', [2, 2, 18, 7.8]);
    subplot(1,2,1);
    plot(xr, yr, 'k:', 'LineWidth', 2.0, 'DisplayName', 'Quỹ đạo chuẩn'); hold on;
    for alg = 1:3
        plot(Q{alg}(1,:), Q{alg}(2,:), styles{alg}, 'Color', clrs{alg}, 'LineWidth', 1.7, 'DisplayName', names{alg});
    end
    plot(q0(1), q0(2), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 6, 'DisplayName', 'Xuất phát');
    xlabel('x (m)'); ylabel('y (m)'); legend('Location', 'best'); axis equal; grid on; box on;

    subplot(1,2,2);
    for alg = 1:3
        plot(t, E{alg}(4,:), styles{alg}, 'Color', clrs{alg}, 'LineWidth', 1.6, 'DisplayName', names{alg}); hold on;
    end
    xlabel('Thời gian t (s)'); ylabel('Sai số khoảng cách e_d (m)');
    legend('Location', 'northeast'); grid on; box on; xlim([0 t(end)]);

    fig_num_a = 2 * traj_type + 1; % 3 hoac 5
    save_report_fig(fig_a, sprintf('Hinh_3_%d_%s_BamQuyDao', fig_num_a, traj_labels{traj_type}));

    % --- HINH TIN HIEU DIEU KHIEN (v, w) VA TOC DO 2 BANH XE (wR, wL) ---
    fig_b = figure('Units', 'centimeters', 'Position', [3, 3, 18, 11]);
    subplot(2,2,1);
    for alg = 1:3
        plot(t, U{alg}(1,:), styles{alg}, 'Color', clrs{alg}, 'LineWidth', 1.4, 'DisplayName', names{alg}); hold on;
    end
    ylabel('v (m/s)'); title('Vận tốc dài thân xe v(t)'); legend('Location', 'best'); grid on; box on; xlim([0 t(end)]);

    subplot(2,2,2);
    for alg = 1:3
        plot(t, U{alg}(2,:), styles{alg}, 'Color', clrs{alg}, 'LineWidth', 1.4, 'DisplayName', names{alg}); hold on;
    end
    ylabel('\omega (rad/s)'); title('Vận tốc góc thân xe \omega(t)'); grid on; box on; xlim([0 t(end)]);

    subplot(2,2,3);
    for alg = 1:3
        plot(t, U{alg}(3,:), styles{alg}, 'Color', clrs{alg}, 'LineWidth', 1.4, 'DisplayName', names{alg}); hold on;
    end
    xlabel('Thời gian t (s)'); ylabel('\omega_R (rad/s)'); title('Tốc độ góc bánh phải \omega_R(t)'); grid on; box on; xlim([0 t(end)]);

    subplot(2,2,4);
    for alg = 1:3
        plot(t, U{alg}(4,:), styles{alg}, 'Color', clrs{alg}, 'LineWidth', 1.4, 'DisplayName', names{alg}); hold on;
    end
    xlabel('Thời gian t (s)'); ylabel('\omega_L (rad/s)'); title('Tốc độ góc bánh trái \omega_L(t)'); grid on; box on; xlim([0 t(end)]);

    fig_num_b = 2 * traj_type + 2; % 4 hoac 6
    save_report_fig(fig_b, sprintf('Hinh_3_%d_%s_TinHieuDieuKhien', fig_num_b, traj_labels{traj_type}));

    % --- IN BANG CHI SO DANH GIA RA COMMAND WINDOW (DONG BO VOI ROS 2) ---
    ss_mask = t >= 3.0;
    fprintf('\n╔════════════════════════════╦══════════════╦══════════════╦══════════════╗\n');
    fprintf('║ KẾT QUẢ: %-17s ║    Linear    ║   Lyapunov   ║   Fuzzy TS   ║\n', traj_labels{traj_type});
    fprintf('╠════════════════════════════╬══════════════╬══════════════╬══════════════╣\n');
    mae = zeros(1,3); rmse = zeros(1,3); max_e = zeros(1,3); iae = zeros(1,3);
    for alg = 1:3
        ed_all = E{alg}(4,:); ed_ss = ed_all(ss_mask);
        mae(alg)   = mean(ed_ss);
        rmse(alg)  = sqrt(mean(ed_all.^2));
        max_e(alg) = max(ed_ss);
        iae(alg)   = trapz(t, ed_all);
    end
    fprintf('║ MAE xác lập (m)            ║  %10.5f  ║  %10.5f  ║  %10.5f  ║\n', mae);
    fprintf('║ RMSE toàn cục (m)          ║  %10.5f  ║  %10.5f  ║  %10.5f  ║\n', rmse);
    fprintf('║ Max Error xác lập (m)      ║  %10.5f  ║  %10.5f  ║  %10.5f  ║\n', max_e);
    fprintf('║ Tích phân sai số IAE (m.s) ║  %10.5f  ║  %10.5f  ║  %10.5f  ║\n', iae);
    fprintf('╚════════════════════════════╩══════════════╩══════════════╩══════════════╝\n');
end
