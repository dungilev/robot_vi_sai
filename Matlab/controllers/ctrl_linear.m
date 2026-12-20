function [v_cmd, w_cmd] = ctrl_linear(ex, ey, ephi, vr, wr)
%% ========================================================================
%% CTRL_LINEAR.M — Bo dieu khien Tuyen tinh (Sach Elsevier, Muc 3.3.5)
%% Tham chieu: Eq. (3.40), Eq. (3.41), Eq. (3.42) & Listing 3.8 (trang 105)
%% ========================================================================
    run('params.m');
    
    % Tinh he so phan hoi trang thai (Chon 1 trong 2 cach cua Listing 3.8):
    if use_constant_linear_gains
        % Cach 1: He so hang so co dinh (Eq. 3.41 & Dong 32 Listing 3.8)
        Kx   = Kx_lin;      % Mac dinh trong sach: 3.0
        Kphi = Kphi_lin;    % Mac dinh trong sach: 3.0
        Ky   = Ky_lin;      % Mac dinh trong sach: 30.0 (hoac 30 * vr)
    else
        % Cach 2: He so bien thien theo van toc dat (Eq. 3.42 & Dong 29-31 Listing 3.8)
        Kx   = 2 * zeta * sqrt(wr^2 + g * vr^2);
        Kphi = Kx;
        Ky   = g * vr;
    end
    
    % Luat dieu khien Tuyen tinh: Feedforward + State Feedback (Dong 35-36 Listing 3.8)
    v_cmd = vr * cos(ephi) + Kx * ex;
    w_cmd = wr + Ky * ey + Kphi * ephi;
end