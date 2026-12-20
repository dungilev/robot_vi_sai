function [wR, wL, v_sat, w_sat] = inverse_kinematics(v_cmd, w_cmd, r, L, v_max, w_max)
%% Dong hoc nghich: Gioi han bao hoa va tinh toc do goc can cap cho 2 banh xe
    v_sat = max(min(v_cmd, v_max), -v_max);
    w_sat = max(min(w_cmd, w_max), -w_max);
    
    wR = (v_sat + w_sat * L / 2) / r;
    wL = (v_sat - w_sat * L / 2) / r;
end