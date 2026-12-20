function [xr, yr, phir, vr, wr, t, N, q0] = get_trajectory(traj_type, Ts)
%% GET_TRAJECTORY — Tao quy dao chuan (1: Duong tron, 2: Hinh so 8 trong sach)
    if traj_type == 1
        % Quy dao 1: Duong tron ban kinh R = 1.0m, wc = 0.4 rad/s
        T = 25; t = 0:Ts:T; N = length(t);
        R = 1.0; wc = 0.4;
        xr   =  R * cos(wc * t);
        yr   =  R * sin(wc * t);
        dxr  = -R * wc * sin(wc * t);
        dyr  =  R * wc * cos(wc * t);
        phir = atan2(dyr, dxr);
        vr   = R * wc * ones(1, N);
        wr   = wc * ones(1, N);
        %q0   = [xr(1) + 0.25; yr(1) - 0.30; pi/4];
        q0 = [xr(1)+0.25; yr(1)-0.30; -pi/2]; 
    else
        % Quy dao 2: Hinh so 8 chuan theo Sach (Example 3.9 & 3.10, trang 105)
        T = 30; t = 0:Ts:T; N = length(t);
        freq = 2 * pi / 30;
        xr   =  1.1 + 0.7 * sin(freq * t);
        yr   =  0.9 + 0.7 * sin(2 * freq * t);
        dxr  =  freq * 0.7 * cos(freq * t);
        dyr  =  2 * freq * 0.7 * cos(2 * freq * t);
        ddxr = -freq^2 * 0.7 * sin(freq * t);
        ddyr = -4 * freq^2 * 0.7 * sin(2 * freq * t);
        phir = atan2(dyr, dxr);
        vr   = hypot(dxr, dyr);
        wr   = (dxr .* ddyr - dyr .* ddxr) ./ (dxr.^2 + dyr.^2);
        %q0   = [1.1; 0.65; 0];
        q0 = [1.80; 0.0; pi/2]; 
    end
end