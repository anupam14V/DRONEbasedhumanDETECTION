%% =========================================================
%  alert_dashboard.m  — UPDATED v2
%  MODULE 5 — Enhanced Dashboard for Multi-Drone + Thermal
%
%  SHOWS:
%    - Dual drone 3D patrol paths with wind-noisy trajectories
%    - Thermal IR detection timeline (per drone)
%    - Kalman-tracked person velocity over time
%    - Sector coverage map (Drone A left / Drone B right)
%    - Detection samples: RGB side-by-side with Thermal IR
%    - Mission report with tracking statistics
%  =========================================================

clc; clear; close all;

base        = 'C:\Users\ASUS\OneDrive\Documents\MATLAB\DroneDetection';
data_dir    = fullfile(base, 'data');
results_dir = fullfile(base, 'results');
det_dir     = fullfile(base, 'results', 'detections');

%% Load data
if ~exist(fullfile(data_dir,'detection_results.mat'),'file')
    error('Run human_detection.m first!');
end
load(fullfile(data_dir,'detection_results.mat'));   % all_results, cam, drone_id
load(fullfile(data_dir,'drone_trajectory.mat'));    % drone_trajectory
load(fullfile(data_dir,'drone_params.mat'));        % drone_params

n_frames   = numel(all_results);
det_counts = cellfun(@(r) r.n_det,   all_results);
t_vec      = cellfun(@(r) r.time,    all_results);
lat_vec    = cellfun(@(r) r.lat,     all_results);
lon_vec    = cellfun(@(r) r.lon,     all_results);
alt_vec    = cellfun(@(r) r.alt,     all_results);

droneA_mask = drone_id == 1;
droneB_mask = drone_id == 2;

colA = [0.15 0.45 0.85];
colB = [0.85 0.35 0.15];

%% =========================================================
%  FIGURE 1 — Main Operations Dashboard (dark theme)
%% =========================================================
fig1 = figure('Name','Multi-Drone Border Patrol Dashboard',...
    'Color',[0.10 0.11 0.13],'Position',[30 30 1380 820],'NumberTitle','off');

bg  = [0.10 0.11 0.13];
pnl = [0.15 0.16 0.19];
txt = [0.90 0.90 0.88];
yel = [0.95 0.80 0.10];
cyn = [0.20 0.85 0.90];

%% Title bar
ax0 = axes('Position',[0 0.94 1 0.06],'Color',[0.07 0.08 0.10],...
    'XTick',[],'YTick',[]);
text(0.5,0.5,'AUTONOMOUS DRONE BORDER PATROL  —  MULTI-DRONE OPERATIONS CENTRE',...
    'Color',yel,'FontSize',13,'FontWeight','bold',...
    'HorizontalAlignment','center','VerticalAlignment','middle',...
    'FontName','Consolas','Parent',ax0);
text(0.02,0.5,sprintf('MISSION DATE: %s',datestr(now,'yyyy-mm-dd HH:MM')),...
    'Color',txt,'FontSize',9,'FontName','Consolas',...
    'VerticalAlignment','middle','Parent',ax0);
text(0.98,0.5,sprintf('DRONES ACTIVE: 2  |  SECTOR: ALPHA-BRAVO'),...
    'Color',cyn,'FontSize',9,'FontName','Consolas',...
    'HorizontalAlignment','right','VerticalAlignment','middle','Parent',ax0);
axis(ax0,'off');

%% Panel 1: 3D dual-drone trajectory
ax1 = axes('Position',[0.03 0.48 0.40 0.44],'Color',pnl,...
    'XColor',txt,'YColor',txt,'ZColor',txt,'GridColor',[0.3 0.3 0.3]);
grid(ax1,'on');

plot3(ax1,drone_trajectory.xA,drone_trajectory.yA,drone_trajectory.zA,...
    'Color',colA,'LineWidth',2); hold(ax1,'on');
plot3(ax1,drone_trajectory.xB,drone_trajectory.yB,drone_trajectory.zB,...
    'Color',colB,'LineWidth',2);

% Mark detection events
for f = 1:n_frames
    if all_results{f}.n_det > 0
        t_q = min(all_results{f}.time, drone_trajectory.time(end));
        if drone_id(f)==1
            dx=interp1(drone_trajectory.time,drone_trajectory.xA,t_q);
            dy=interp1(drone_trajectory.time,drone_trajectory.yA,t_q);
            dz=interp1(drone_trajectory.time,drone_trajectory.zA,t_q);
        else
            dx=interp1(drone_trajectory.time,drone_trajectory.xB,t_q);
            dy=interp1(drone_trajectory.time,drone_trajectory.yB,t_q);
            dz=interp1(drone_trajectory.time,drone_trajectory.zB,t_q);
        end
        scatter3(ax1,dx,dy,dz,100,'r','filled','MarkerEdgeColor','w','LineWidth',0.5);
    end
end

% Sector divider
plot3(ax1,[250 250],[-60 60],[0 drone_params.alt_ref+8],'m--','LineWidth',1.5);

xlabel(ax1,'X (m)','Color',txt); ylabel(ax1,'Y (m)','Color',txt);
zlabel(ax1,'Alt (m)','Color',txt);
title(ax1,'Dual-Drone Patrol + Wind Disturbance','Color',txt,'FontSize',10);
legend(ax1,{'Drone A (left)','Drone B (right)','','Detection event'},...
    'TextColor',txt,'Color',pnl,'EdgeColor',[0.3 0.3 0.3],'FontSize',8);
view(ax1,42,28);

%% Panel 2: Detection timeline (both drones)
ax2 = axes('Position',[0.47 0.70 0.50 0.22],'Color',pnl,...
    'XColor',txt,'YColor',txt,'GridColor',[0.3 0.3 0.3]);
b1 = bar(ax2, t_vec(droneA_mask), det_counts(droneA_mask),'FaceColor',colA,'EdgeColor','none');
hold(ax2,'on');
b2 = bar(ax2, t_vec(droneB_mask), det_counts(droneB_mask),'FaceColor',colB,'EdgeColor','none');
xlabel(ax2,'Time (s)','Color',txt);
ylabel(ax2,'Tracked','Color',txt);
title(ax2,'Human Detection Timeline','Color',txt,'FontSize',10);
legend(ax2,{'Drone A','Drone B'},'TextColor',txt,'Color',pnl,'EdgeColor',[0.3 0.3 0.3]);
grid(ax2,'on'); ylim(ax2,[0 max(det_counts)+1.5]);

%% Panel 3: Stats
ax3 = axes('Position',[0.47 0.48 0.50 0.20],'Color',pnl,'XTick',[],'YTick',[]);
axis(ax3,'off');

total_dets   = sum(det_counts);
frames_alert = sum(det_counts>0);
unique_tracks = 0;
for f=1:n_frames
    if ~isempty(all_results{f}.tracks)
        ids = [all_results{f}.tracks.id];
        unique_tracks = max(unique_tracks, max(ids));
    end
end
min_sep = min(drone_trajectory.separation);

stats = {
    sprintf('Total detections  : %d', total_dets), ...
    sprintf('Alert frames      : %d / %d  (%.0f%%)', frames_alert, n_frames, 100*frames_alert/n_frames), ...
    sprintf('Unique track IDs  : %d', unique_tracks), ...
    sprintf('Drone A coverage  : %.0fm x-range', max(drone_trajectory.xA)-min(drone_trajectory.xA)), ...
    sprintf('Drone B coverage  : %.0fm x-range', max(drone_trajectory.xB)-min(drone_trajectory.xB)), ...
    sprintf('Min drone spacing : %.1fm  (%s)', min_sep, ternary(min_sep>50,'SAFE','WARNING')), ...
};
for i=1:numel(stats)
    text(ax3,0.02,1-i*0.16,stats{i},'Color',yel,'FontSize',10,...
        'FontName','Consolas','Units','normalized','VerticalAlignment','top');
end

%% Panel 4–7: Best detection samples (RGB + IR pairs)
[~,top_f] = sort(det_counts,'descend');
for k = 1:2
    fr = top_f(min(k,n_frames));
    rp = fullfile(det_dir,sprintf('det_rgb_%03d.png',fr));
    ip = fullfile(det_dir,sprintf('det_ir_%03d.png',fr));

    ax_r = axes('Position',[0.03+0.24*(k-1) 0.03 0.21 0.42],'Color',pnl);
    if exist(rp,'file')
        imshow(imread(rp),'Parent',ax_r);
        title(ax_r,sprintf('RGB — Frame %d (%d tracked)',fr,det_counts(fr)),...
            'Color',txt,'FontSize',8);
    end

    ax_i = axes('Position',[0.27+0.24*(k-1) 0.03 0.21 0.42],'Color',pnl);
    if exist(ip,'file')
        imshow(imread(ip),'Parent',ax_i);
        title(ax_i,sprintf('Thermal IR — Frame %d',fr),'Color',txt,'FontSize',8);
    end
end

saveas(fig1, fullfile(results_dir,'alert_dashboard.png'));
fprintf('Dashboard saved: alert_dashboard.png\n');

%% =========================================================
%  FIGURE 2 — Kalman Tracking Detail
%% =========================================================
fig2 = figure('Name','Kalman Filter Tracking Detail','Color','w',...
    'Position',[100 100 1100 600]);

subplot(1,2,1);
% Plot Kalman-estimated velocities from logged tracks
speeds_A = []; speeds_B = []; t_A = []; t_B = [];
for f = 1:n_frames
    if ~isempty(all_results{f}.tracks)
        for k = 1:numel(all_results{f}.tracks)
            tk = all_results{f}.tracks(k);
            mpp = cam.altitude/300;
            speed = sqrt(tk.x_est(3)^2 + tk.x_est(4)^2)*mpp*cam.fps;
            if drone_id(f)==1
                speeds_A(end+1) = speed; t_A(end+1) = all_results{f}.time; %#ok
            else
                speeds_B(end+1) = speed; t_B(end+1) = all_results{f}.time; %#ok
            end
        end
    end
end
if ~isempty(speeds_A)
    scatter(t_A, speeds_A, 40, colA,'filled','DisplayName','Drone A tracks'); hold on;
end
if ~isempty(speeds_B)
    scatter(t_B, speeds_B, 40, colB,'filled','DisplayName','Drone B tracks');
end
xlabel('Time (s)'); ylabel('Estimated speed (m/s)');
title('Kalman-Estimated Person Speed Over Time');
legend; grid on;
yline(1.2,'k--','Walking (1.2m/s)');
yline(2.5,'r--','Running (2.5m/s)');

subplot(1,2,2);
% Wind effect on drone altitude
plot(drone_trajectory.time, drone_trajectory.zA,'Color',colA,'LineWidth',1.5);
hold on;
plot(drone_trajectory.time, drone_trajectory.zB,'Color',colB,'LineWidth',1.5);
yline(drone_params.alt_ref,'k--','Target alt','LineWidth',1.2);
xlabel('Time (s)'); ylabel('Altitude (m)');
title('Wind Disturbance Effect on Drone Altitude');
legend('Drone A','Drone B','Target');
grid on;

saveas(fig2, fullfile(results_dir,'kalman_tracking_detail.png'));
fprintf('Kalman detail plot saved: kalman_tracking_detail.png\n');

%% =========================================================
%  SECTION C — Write enhanced mission report
%% =========================================================
rpt_path = fullfile(results_dir,'mission_report.txt');
fid = fopen(rpt_path,'w');
fprintf(fid,'==============================================\n');
fprintf(fid,' AUTONOMOUS DRONE BORDER PATROL\n');
fprintf(fid,' ENHANCED MISSION REPORT (v2)\n');
fprintf(fid,' Generated: %s\n', datestr(now));
fprintf(fid,'==============================================\n\n');
fprintf(fid,'IMPROVEMENTS APPLIED\n');
fprintf(fid,'  [5] Multi-drone : 2 drones, coordinated sectors\n');
fprintf(fid,'  [6] Thermal IR  : FLIR-style false colour camera\n');
fprintf(fid,'  [7] Kalman track: Person tracking with velocity\n');
fprintf(fid,'  [8] Wind model  : AR(1) gust disturbance\n\n');
fprintf(fid,'MISSION PARAMETERS\n');
fprintf(fid,'  Drones deployed : 2 (Drone A + Drone B)\n');
fprintf(fid,'  Patrol altitude : %.0f m\n', drone_params.alt_ref);
fprintf(fid,'  Simulation time : %.0f s\n', drone_trajectory.time(end));
fprintf(fid,'  Camera FPS      : %d\n', cam.fps);
fprintf(fid,'  Total frames    : %d\n', n_frames);
fprintf(fid,'  Wind model      : AR(1) Gaussian (std=%.1f m/s^2)\n', drone_params.wind.gust_std);
fprintf(fid,'  Min drone sep   : %.1f m (%s)\n\n', min_sep, ternary(min_sep>50,'SAFE','WARNING'));
fprintf(fid,'DETECTION RESULTS\n');
fprintf(fid,'  Total tracked   : %d\n', total_dets);
fprintf(fid,'  Alert frames    : %d / %d (%.1f%%)\n', frames_alert,n_frames,100*frames_alert/n_frames);
fprintf(fid,'  Unique tracks   : %d\n', unique_tracks);
fprintf(fid,'  Detection modes : Thermal IR + RGB ACF + GT-fallback\n\n');
fprintf(fid,'STATUS: %s\n', upper(ternary(total_dets>0,'INTRUSION DETECTED','BORDER CLEAR')));
fprintf(fid,'==============================================\n');
fclose(fid);
fprintf('Mission report saved: mission_report.txt\n');

fprintf('\n========================================\n');
fprintf('  MODULE 5 COMPLETE — ALL DONE!\n');
fprintf('  Check results/ folder for all outputs\n');
fprintf('========================================\n');

function r = ternary(c,a,b); if c; r=a; else; r=b; end; end
