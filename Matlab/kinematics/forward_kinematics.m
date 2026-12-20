function [v, w] = forward_kinematics(wL, wR, r, L)
%% Dong hoc thuan (Eq. 2.1): Tu toc do goc 2 banh xe -> Van toc than xe
    v = r * (wR + wL) / 2;
    w = r * (wR - wL) / L;
end