function [v_cmd, w_cmd] = ctrl_fuzzy(ex, ey, ephi, vr, wr)
    run('params.m');
    % Mo hoa 3 tap N, Z, P
    mu_ey = [max(0, min(1, -ey/ey_max)), max(0, 1 - abs(ey)/ey_max), max(0, min(1, ey/ey_max))];
    mu_ep = [max(0, min(1, -ephi/ep_max)), max(0, 1 - abs(ephi)/ep_max), max(0, min(1, ephi/ep_max))];
    
    % Giai mo trung binh trong so
    W = mu_ey' * mu_ep;
    delta_w = sum(sum(W .* dw_rules)) / (sum(W(:)) + 1e-6);
    
    v_cmd = vr * cos(ephi) + Kx_fuzzy * ex;
    w_cmd = wr + delta_w;
end