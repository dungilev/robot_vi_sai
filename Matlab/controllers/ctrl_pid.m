function [v_cmd, w_cmd, int_ex, int_ey] = ctrl_pid(ex, ey, ephi, vr, wr, int_ex, int_ey, Ts)
%% ========================================================================
%% CTRL_PID.M — Bo dieu khien PID bam quy dao 2 bac tu do (2-DOF PID)
%% Ket hop Bu truoc (Feedforward) + Hoi tiep vi tich phan ty le (Feedback PID)
%% co tich hop co che chong bao hoa tich phan (Anti-windup Clamping)
%% ========================================================================
    run('params.m');
    
    % 1. Khau tich phan co gioi han kep chong bao hoa (Anti-windup clamping)
    int_ex = max(min(int_ex + ex * Ts, I_max), -I_max);
    int_ey = max(min(int_ey + ey * Ts, I_max), -I_max);
    
    % 2. Kenh van toc dai v_cmd: Bu truoc theo goc huong + Hoi tiep PI sai so doc truc e_x
    v_cmd = vr * cos(ephi) + Kp_v * ex + Ki_v * int_ex;
    
    % 3. Kenh van toc goc w_cmd: Bu truoc w_r + Hoi tiep PI sai so ngang e_y + P sai so goc e_phi
    w_cmd = wr + Kp_w * ey + Ki_w * int_ey + Kp_phi * ephi;
end
