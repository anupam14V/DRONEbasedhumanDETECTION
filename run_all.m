%% =========================================================
%  run_all.m  — v2 Master Script
%  Runs all 5 modules in order — one F5 press does everything
%  =========================================================

clc; clear; close all;
fprintf('==============================================\n');
fprintf('  DRONE BORDER PATROL — v2 FULL SIMULATION\n');
fprintf('  Improvements: Multi-Drone + Wind + Thermal\n');
fprintf('                + Kalman Filter Tracking\n');
fprintf('==============================================\n\n');

base = 'C:\Users\ASUS\OneDrive\Documents\MATLAB\DroneDetection';

%% Create folders if needed
folders = {base, fullfile(base,'models'), fullfile(base,'scripts'), ...
    fullfile(base,'data'), fullfile(base,'data','test_images'), ...
    fullfile(base,'results'), fullfile(base,'results','detections'), ...
    fullfile(base,'utils')};
for i=1:numel(folders)
    if ~exist(folders{i},'dir'); mkdir(folders{i}); end
end
addpath(genpath(base)); savepath;
fprintf('[Setup] Folders verified.\n\n');

%% Step 2 — Multi-drone flight + wind
fprintf('[2/5] Multi-drone flight simulation + wind...\n');
run('run_drone_flight.m');
pause(1);

%% Step 3 — Dual camera + thermal IR
fprintf('\n[3/5] Dual camera feed + thermal IR generation...\n');
run('camera_feed_sim.m');
pause(1);

%% Step 4 — Detection + Kalman tracking
fprintf('\n[4/5] Human detection + Kalman filter tracking...\n');
run('human_detection.m');
pause(1);

%% Step 5 — Enhanced dashboard
fprintf('\n[5/5] Building enhanced alert dashboard...\n');
run('alert_dashboard.m');

fprintf('\n==============================================\n');
fprintf('  v2 SIMULATION COMPLETE!\n');
fprintf('  Key output files:\n');
fprintf('    results/multi_drone_flight.png\n');
fprintf('    results/rgb_vs_thermal_preview.png\n');
fprintf('    results/detection_tracking_results.png\n');
fprintf('    results/kalman_tracking_detail.png\n');
fprintf('    results/alert_dashboard.png\n');
fprintf('    results/thermal_ir_feed.avi\n');
fprintf('    results/detection_log.csv\n');
fprintf('    results/mission_report.txt\n');
fprintf('==============================================\n');
