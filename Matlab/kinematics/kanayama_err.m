function [ex, ey, ephi, ed] = kanayama_err(xr, yr, phir, q)
%% Phep bien doi sai so Kanayama sang he toa do than xe (Eq. 3.35)
    dx  = xr - q(1);
    dy  = yr - q(2);
    phi = q(3);
    
    ex   =  cos(phi) * dx + sin(phi) * dy;
    ey   = -sin(phi) * dx + cos(phi) * dy;
    ephi = wrapToPi(phir - phi);
    ed   = hypot(dx, dy); % Sai so khoang cach Euclid
end