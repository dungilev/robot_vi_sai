%% ========================================================================
%% STARTUP.M — Khoi tao duong dan va dinh dang do thi chuan Bao cao
%% ========================================================================
clc; close all;
root_dir = fileparts(mfilename('fullpath'));

folders = {'parameters', 'kinematics', 'trajectories', 'controllers', 'scripts', 'simulink_models'};
for i = 1:length(folders)
    p = fullfile(root_dir, folders{i});
    if ~exist(p, 'dir'), mkdir(p); end
    addpath(p);
end

cache_dir   = fullfile(root_dir, 'cache');
results_dir = fullfile(root_dir, 'results');
if ~exist(cache_dir, 'dir'), mkdir(cache_dir); end
if ~exist(results_dir, 'dir'), mkdir(results_dir); end

Simulink.fileGenControl('set', 'CacheFolder', cache_dir, 'CodeGenFolder', cache_dir);

set(groot, 'defaultFigureColor', 'w');
set(groot, 'defaultFigureWindowStyle', 'normal');
set(groot, 'defaultAxesFontName', 'Times New Roman');
set(groot, 'defaultAxesFontSize', 11);
set(groot, 'defaultTextFontName', 'Times New Roman');

fprintf('>>> Da nap xong moi truong Do an 2! San sang chay mo phong.\n');