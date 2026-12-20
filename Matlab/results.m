%% ========================================================================
%% XUAT_TAT_CA_ANH_BAO_CAO.M — Chay 1 lan xuat du 8 anh 600 DPI + Bang so lieu
%% ========================================================================
clear; clc; close all;
run('startup.m');

fprintf('\n[1/3] Dang chay Bai 1: Kiem chung Dong hoc Thuan & Nghich...\n');
run('dong_hoc.m');

fprintf('\n[2/3] Dang chay Bai 2: Ham thuoc Mo & Dieu khien diem Go-to-Goal...\n');
run('go_to_goal.m');

fprintf('\n[3/3] Dang chay Bai 3: So sanh 3 Bo dieu khien (Quy dao Tron & So 8)...\n');
run('so_sanh_quy_dao.m');

fprintf('\n====================================================================\n');
fprintf(' HOAN TAT! Toan bo 8 anh 600 DPI da duoc luu tai thu muc: /results\n');
fprintf('====================================================================\n');