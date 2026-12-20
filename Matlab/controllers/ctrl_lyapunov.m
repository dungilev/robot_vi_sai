function [v_cmd, w_cmd] = ctrl_lyapunov(ex, ey, ephi, vr, wr)
    run('params.m');
    % He so thich nghi theo van toc quy dao (Eq. 3.42)
    Kx   = 2 * zeta * sqrt(wr^2 + g * vr^2);
    Kphi = Kx;
    Ky   = g;
    
    % Luat dieu khien phi tuyen Lyapunov (Eq. 3.47)
    v_cmd = vr * cos(ephi) + Kx * ex;
    w_cmd = wr + Ky * vr * sinc(ephi / pi) * ey + Kphi * ephi;
end