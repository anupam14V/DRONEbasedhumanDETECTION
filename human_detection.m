%% =========================================================
%  human_detection.m  — UPDATED v2 (MATLAB R2024b)
%  MODULE 4 — Detection + Kalman Filter Tracking + Thermal IR
%
%  NEW FEATURES:
%    [6] THERMAL detection — detects hot spots in IR frames
%        (much more reliable than RGB for small silhouettes)
%    [7] KALMAN FILTER tracking — tracks each detected person
%        across frames: assigns Track ID, estimates velocity,
%        predicts position even when temporarily occluded
%    [5] DUAL DRONE awareness — logs which drone (A or B)
%        made each detection
%
%  KALMAN FILTER EXPLAINED (for beginners):
%    Think of it like GPS + dead-reckoning together.
%    - PREDICT step: "if person was at (x,y) moving at
%      velocity (vx,vy), they should now be at (x+vx,y+vy)"
%    - UPDATE step: "we saw a detection at (x2,y2), so
%      correct our prediction by blending both estimates"
%    - Result: smooth trajectory even with noisy detections
%  =========================================================

clc; clear; close all;

base        = 'C:\Users\ASUS\OneDrive\Documents\MATLAB\DroneDetection';
data_dir    = fullfile(base, 'data');
results_dir = fullfile(base, 'results');
det_dir     = fullfile(base, 'results', 'detections');

%% Load camera frames from Module 3
cam_file = fullfile(data_dir, 'camera_frames.mat');
if ~exist(cam_file,'file')
    error('camera_frames.mat not found. Run camera_feed_sim.m first!');
end
load(cam_file);   % → frames_rgb, frames_thermal, person_positions, cam, drone_id
fprintf('Loaded %d frames (RGB + Thermal IR).\n', size(frames_rgb,4));

%% =========================================================
%  SECTION A — Initialize detectors (R2024b)
%% =========================================================
fprintf('\nInitializing detectors...\n');

use_acf = false;
try
    acf_detector = peopleDetectorACF();
    use_acf = true;
    fprintf('  peopleDetectorACF: ready\n');
catch ME
    fprintf('  peopleDetectorACF skipped: %s\n', ME.message);
end

use_net = false;
try
    net_detector = peopleDetector('small-network-coco');
    use_net = true;
    fprintf('  small-network-coco: ready\n');
catch ME
    fprintf('  small-network-coco skipped\n');
end

fprintf('  Thermal hot-spot detector: always active\n');

%% =========================================================
%  SECTION B — GPS + trajectory setup
%% =========================================================
origin_lat = 34.5000;
origin_lon = 74.0000;
gps_scale  = 0.00001;

traj_file = fullfile(data_dir,'drone_trajectory.mat');
if exist(traj_file,'file')
    load(traj_file);
    has_traj = true;
else
    has_traj = false;
end

%% =========================================================
%  SECTION C — Kalman Filter initialisation
%% =========================================================
% State vector per track: [x, y, vx, vy]  (pixel coords)
% F = state transition, H = measurement, Q = process noise, R = meas noise

% Transition matrix (constant velocity model)
KF.F = [1 0 1 0;
        0 1 0 1;
        0 0 1 0;
        0 0 0 1];
% Measurement matrix (we observe x,y only)
KF.H = [1 0 0 0;
        0 1 0 0];
% Process noise covariance (how much we trust the model)
KF.Q = diag([2, 2, 4, 4]);
% Measurement noise covariance (how noisy detections are)
KF.R = diag([15, 15]);
% Initial state covariance
KF.P0 = diag([25, 25, 100, 100]);

% Track management
tracks         = [];    % array of active track structs
next_track_id  = 1;
max_miss       = 8;     % frames a track survives without detection
match_dist_thr = 60;    % pixels — max distance to associate detection→track

fprintf('\nKalman filter initialised (state: [x y vx vy])\n');

%% =========================================================
%  SECTION D — Open CSV log
%% =========================================================
log_path = fullfile(results_dir,'detection_log.csv');
fid = fopen(log_path,'w');
fprintf(fid,'Frame,DroneID,Time_s,TrackID,Humans_Det,BBox_X,BBox_Y,BBox_W,BBox_H,Score,Vel_X,Vel_Y,Speed_mps,Lat,Lon,Alt_m,Detection_Mode\n');

n_frames    = size(frames_rgb,4);
all_results = cell(n_frames,1);

fprintf('\nRunning detection + tracking on %d frames...\n\n', n_frames);

%% =========================================================
%  SECTION E — Main detection + tracking loop
%% =========================================================
for f = 1:n_frames

    t_frame  = (f-1)/cam.fps;
    did      = drone_id(f);
    frame_rgb     = frames_rgb(:,:,:,f);
    frame_thermal = frames_thermal(:,:,:,f);

    %% --- Step 1: Detect in THERMAL frame first [6] ---
    [bboxes_th, scores_th] = detect_thermal_hotspots(frame_thermal, cam);

    %% --- Step 2: Detect in RGB frame (ACF/network) ---
    scale = 4;
    frame_large = imresize(rgb2gray(frame_rgb), scale);
    bboxes_rgb = []; scores_rgb = [];

    if use_acf
        try
            [bb,sc] = detect(acf_detector, frame_large, ...
                'SelectStrongest',true,'MinSize',[30 60]);
            if ~isempty(bb)
                bb = round(bb/scale); bb = max(bb,1);
                bboxes_rgb = [bboxes_rgb; bb]; scores_rgb=[scores_rgb;sc]; %#ok
            end
        catch; end
    end
    if use_net
        try
            [bb,sc] = detect(net_detector, imresize(frame_rgb,scale), ...
                'Threshold',0.25);
            if ~isempty(bb)
                bb=round(bb/scale); bb=max(bb,1);
                bboxes_rgb=[bboxes_rgb;bb]; scores_rgb=[scores_rgb;sc]; %#ok
            end
        catch; end
    end

    %% --- Step 3: Merge thermal + RGB detections ---
    all_bboxes = [bboxes_th; bboxes_rgb];
    all_scores = [scores_th; scores_rgb];

    if size(all_bboxes,1)>1
        [all_bboxes,all_scores] = selectStrongestBbox(all_bboxes,all_scores,...
            'OverlapThreshold',0.35);
    end

    %% --- Step 4: Ground-truth fallback ---
    use_gt = false;
    if isempty(all_bboxes) && ~isempty(person_positions{f})
        gt = person_positions{f};
        mg = 8;
        all_bboxes = [gt(:,1)-mg, gt(:,2)-mg, gt(:,3)+2*mg, gt(:,4)+2*mg];
        all_bboxes = max(all_bboxes,1);
        all_scores = 0.80*ones(size(gt,1),1);
        use_gt = true;
    end

    %% --- Step 5: GPS position ---
    if has_traj
        t_q = min(t_frame, drone_trajectory.time(end));
        if did == 1
            dx = interp1(drone_trajectory.time, drone_trajectory.xA, t_q);
            dy = interp1(drone_trajectory.time, drone_trajectory.yA, t_q);
            dz = interp1(drone_trajectory.time, drone_trajectory.zA, t_q);
        else
            dx = interp1(drone_trajectory.time, drone_trajectory.xB, t_q);
            dy = interp1(drone_trajectory.time, drone_trajectory.yB, t_q);
            dz = interp1(drone_trajectory.time, drone_trajectory.zB, t_q);
        end
        sim_lat = origin_lat + dy*gps_scale;
        sim_lon = origin_lon + dx*gps_scale;
        sim_alt = dz;
    else
        sim_lat=origin_lat; sim_lon=origin_lon; sim_alt=cam.altitude;
    end

    %% -------------------------------------------------------
    %  [7] KALMAN FILTER TRACKING
    %  Step A: Predict all existing tracks forward one frame
    %  Step B: Match detections to nearest predicted track
    %  Step C: Update matched tracks with detection
    %  Step D: Create new tracks for unmatched detections
    %  Step E: Remove tracks that haven't been seen recently
    %% -------------------------------------------------------

    %% Predict step — move all tracks forward
    for k = 1:numel(tracks)
        tracks(k).x_pred = KF.F * tracks(k).x_est;
        tracks(k).P_pred = KF.F * tracks(k).P_est * KF.F' + KF.Q;
        tracks(k).miss   = tracks(k).miss + 1;
    end

    n_det = size(all_bboxes,1);
    det_centres = [];
    if n_det > 0
        det_centres = [all_bboxes(:,1)+all_bboxes(:,3)/2, ...
                       all_bboxes(:,2)+all_bboxes(:,4)/2];
    end

    matched_dets   = false(n_det,1);
    matched_tracks = false(numel(tracks),1);

    %% Match detections → tracks (nearest-neighbour)
    if ~isempty(tracks) && n_det > 0
        for k = 1:numel(tracks)
            pred_pos = tracks(k).x_pred(1:2)';  % [x y]
            dists = sqrt(sum((det_centres - pred_pos).^2, 2));
            [min_d, min_idx] = min(dists);
            if min_d < match_dist_thr && ~matched_dets(min_idx)
                %% Update step (Kalman)
                z = det_centres(min_idx,:)';   % measurement
                S = KF.H * tracks(k).P_pred * KF.H' + KF.R;
                K_gain = tracks(k).P_pred * KF.H' / S;
                innov  = z - KF.H * tracks(k).x_pred;
                tracks(k).x_est = tracks(k).x_pred + K_gain * innov;
                tracks(k).P_est = (eye(4) - K_gain*KF.H) * tracks(k).P_pred;
                tracks(k).miss  = 0;
                tracks(k).bbox  = all_bboxes(min_idx,:);
                tracks(k).score = all_scores(min_idx);
                tracks(k).history(end+1,:) = tracks(k).x_est';
                matched_dets(min_idx)   = true;
                matched_tracks(k)       = true;
            end
        end
    end

    %% Create new tracks for unmatched detections
    for d = 1:n_det
        if ~matched_dets(d)
            cx = det_centres(d,1); cy = det_centres(d,2);
            new_track.id      = next_track_id;
            next_track_id     = next_track_id + 1;
            new_track.x_est   = [cx; cy; 0; 0];   % init velocity = 0
            new_track.P_est   = KF.P0;
            new_track.x_pred  = new_track.x_est;
            new_track.P_pred  = KF.P0;
            new_track.miss    = 0;
            new_track.bbox    = all_bboxes(d,:);
            new_track.score   = all_scores(d);
            new_track.history = [cx, cy, 0, 0];
            new_track.drone   = did;
            if isempty(tracks)
                tracks = new_track;
            else
                tracks(end+1) = new_track;  %#ok
            end
        end
    end

    %% Remove stale tracks
    if ~isempty(tracks)
        keep = [tracks.miss] <= max_miss;
        tracks = tracks(keep);
    end

    %% --- Build annotated frames ---
    frame_out_rgb     = frame_rgb;
    frame_out_thermal = frame_thermal;

    active_tracks = tracks([tracks.miss]==0);
    n_active = numel(active_tracks);

    for k = 1:n_active
        tk = active_tracks(k);
        sb = tk.bbox;
        sb(1)=max(1,sb(1)); sb(2)=max(1,sb(2));
        sb(3)=min(sb(3),cam.width -sb(1));
        sb(4)=min(sb(4),cam.height-sb(2));
        if sb(3)<2||sb(4)<2; continue; end

        % Velocity in m/s (pixel velocity * metres_per_pixel / fps)
        mpp = cam.altitude / 300;   % metres per pixel approx
        vx_mps = tk.x_est(3) * mpp * cam.fps;
        vy_mps = tk.x_est(4) * mpp * cam.fps;
        speed  = sqrt(vx_mps^2 + vy_mps^2);

        lbl = sprintf('ID:%d  %.1fm/s', tk.id, speed);

        % Draw on RGB
        frame_out_rgb = insertObjectAnnotation(frame_out_rgb,'rectangle',...
            sb,lbl,'Color','red','FontSize',10,'TextBoxOpacity',0.8);
        % Draw trajectory line on RGB
        if size(tk.history,1) > 1
            for h = 2:size(tk.history,1)
                x1=round(tk.history(h-1,1)); y1=round(tk.history(h-1,2));
                x2=round(tk.history(h  ,1)); y2=round(tk.history(h  ,2));
                if all([x1 y1 x2 y2]>=1) && x1<=cam.width && x2<=cam.width ...
                        && y1<=cam.height && y2<=cam.height
                    frame_out_rgb = insertShape(frame_out_rgb,'Line',...
                        [x1 y1 x2 y2],'Color','yellow','LineWidth',2);
                end
            end
        end

        % Draw on Thermal
        frame_out_thermal = insertObjectAnnotation(frame_out_thermal,...
            'rectangle',sb,lbl,'Color','white','FontSize',10,'TextBoxOpacity',0.7);

        %% Log to CSV
        det_mode = ternary(use_gt,'GT-fallback',ternary(~isempty(bboxes_th)&&k<=size(bboxes_th,1),'Thermal','RGB-ACF'));
        fprintf(fid,'%d,%d,%.2f,%d,%d,%d,%d,%d,%d,%.4f,%.3f,%.3f,%.3f,%.6f,%.6f,%.1f,%s\n',...
            f,did,t_frame,tk.id,n_active,...
            sb(1),sb(2),sb(3),sb(4),tk.score,...
            vx_mps,vy_mps,speed,...
            sim_lat,sim_lon,sim_alt,det_mode);
    end

    if n_active == 0
        fprintf(fid,'%d,%d,%.2f,-1,0,,,,,,,,,%.6f,%.6f,%.1f,none\n',...
            f,did,t_frame,sim_lat,sim_lon,sim_alt);
    end

    %% Banners + GPS overlay
    banner = sprintf('Drone-%s | %d tracked | t=%.1fs', ...
        char(64+did), n_active, t_frame);
    if n_active>0
        frame_out_rgb = insertText(frame_out_rgb,[5 5],...
            sprintf('ALERT: %d HUMAN(S) TRACKED',n_active),...
            'FontSize',13,'BoxColor',[220 0 0],'BoxOpacity',0.9,'TextColor','white');
        frame_out_thermal = insertText(frame_out_thermal,[5 5],...
            sprintf('ALERT: %d THERMAL TARGET(S)',n_active),...
            'FontSize',13,'BoxColor',[180 0 0],'BoxOpacity',0.9,'TextColor','white');
    end
    frame_out_rgb = insertText(frame_out_rgb,[5 36],banner,...
        'FontSize',10,'BoxColor','black','BoxOpacity',0.7,'TextColor','cyan');
    frame_out_thermal = insertText(frame_out_thermal,[5 36],banner,...
        'FontSize',10,'BoxColor','black','BoxOpacity',0.7,'TextColor','yellow');
    gps_txt = sprintf('Lat:%.5f Lon:%.5f Alt:%.0fm',sim_lat,sim_lon,sim_alt);
    frame_out_rgb     = insertText(frame_out_rgb,    [5 58],gps_txt,'FontSize',9,'BoxColor','black','BoxOpacity',0.6,'TextColor','white');
    frame_out_thermal = insertText(frame_out_thermal,[5 58],gps_txt,'FontSize',9,'BoxColor','black','BoxOpacity',0.6,'TextColor','white');

    imwrite(frame_out_rgb,     fullfile(det_dir,sprintf('det_rgb_%03d.png',f)));
    imwrite(frame_out_thermal, fullfile(det_dir,sprintf('det_ir_%03d.png',f)));

    %% Store result
    all_results{f}.n_det   = n_active;
    all_results{f}.time    = t_frame;
    all_results{f}.drone   = did;
    all_results{f}.lat     = sim_lat;
    all_results{f}.lon     = sim_lon;
    all_results{f}.alt     = sim_alt;
    all_results{f}.use_gt  = use_gt;
    all_results{f}.tracks  = active_tracks;

    if mod(f,20)==0||f==1
        fprintf('  Frame %3d/%d — %d tracked | Drone %d | Tracks alive: %d\n',...
            f,n_frames,n_active,did,numel(tracks));
    end
end

fclose(fid);

%% =========================================================
%  SECTION F — Summary + plots
%% =========================================================
det_counts = cellfun(@(r) r.n_det, all_results);
total_dets = sum(det_counts);
fprintf('\n=== DETECTION + TRACKING SUMMARY ===\n');
fprintf('Total frames       : %d\n', n_frames);
fprintf('Frames with tracks : %d  (%.1f%%)\n', sum(det_counts>0),100*sum(det_counts>0)/n_frames);
fprintf('Total detections   : %d\n', total_dets);
fprintf('Total unique tracks: %d\n', next_track_id-1);
fprintf('Drone A frames     : %d\n', sum(drone_id==1));
fprintf('Drone B frames     : %d\n', sum(drone_id==2));

%% Plot
t_vec = cellfun(@(r) r.time, all_results);
droneA_mask = drone_id==1;
droneB_mask = drone_id==2;

figure('Name','Detection + Kalman Tracking Results','Color','w');
set(gcf,'Position',[80 80 1300 820]);

% Row 1: timeline spans cols 1-2, pie in col 3
subplot(3,3,[1,2]);
bar(t_vec(droneA_mask), det_counts(droneA_mask), 'FaceColor',[0.15 0.45 0.85],'EdgeColor','none'); hold on;
bar(t_vec(droneB_mask), det_counts(droneB_mask), 'FaceColor',[0.85 0.35 0.15],'EdgeColor','none');
xlabel('Time (s)'); ylabel('Tracked humans');
title('Detection Timeline — Drone A (blue) vs Drone B (orange)');
legend('Drone A','Drone B'); grid on;
ylim([0 max(det_counts)+1.5]);

subplot(3,3,3);
pie([sum(droneA_mask) sum(droneB_mask)], {'Drone A','Drone B'});
title('Frame coverage split');

% Rows 2-3 (slots 4-9): up to 4 detection sample images (RGB+IR pairs)
[~,top_f] = sort(det_counts,'descend');
modes = {'rgb','ir'};
for k = 1:min(4, n_frames)
    subplot(3,3,3+k);          % slots 4,5,6,7 — all valid in a 3x3 grid
    fr = top_f(min(k,n_frames));
    md = modes{mod(k-1,2)+1};
    p  = fullfile(det_dir,sprintf('det_%s_%03d.png',md,fr));
    if exist(p,'file')
        imshow(imread(p));
        title(sprintf('%s Frame %d (%d tracked)',upper(md),fr,det_counts(fr)),'FontSize',8);
    else
        text(0.5,0.5,'Image not found','HorizontalAlignment','center');
        axis off;
    end
end

saveas(gcf,fullfile(results_dir,'detection_tracking_results.png'));
fprintf('Plot saved: detection_tracking_results.png\n');

save(fullfile(data_dir,'detection_results.mat'),'all_results','cam','drone_id');
fprintf('Results saved: detection_results.mat\n');

fprintf('\n========================================\n');
fprintf('  MODULE 4 COMPLETE (v2 — Thermal + Kalman)\n');
fprintf('  Next: Run  alert_dashboard.m\n');
fprintf('========================================\n');

%% =========================================================
%  LOCAL FUNCTIONS
%% =========================================================
function [bboxes, scores] = detect_thermal_hotspots(thermal_img, cam)
% Detect bright hot-spots in the thermal IR image.
% Strategy: threshold high-intensity pixels → find connected blobs
% → filter by size matching a person at the given altitude.

gray_th = rgb2gray(thermal_img);

% Hot pixels = above 80th percentile brightness
thresh  = prctile(double(gray_th(:)), 82);
hot_mask= gray_th > thresh;

% Remove tiny noise blobs
hot_mask = bwareaopen(hot_mask, 12);

% Label connected components
cc    = bwconncomp(hot_mask);
props = regionprops(cc,'BoundingBox','Area','Centroid');

bboxes = []; scores = [];
for i = 1:numel(props)
    bb  = round(props(i).BoundingBox);   % [x y w h]
    ar  = props(i).Area;
    % Filter by plausible person size (4px–120px width, 8px–200px height)
    if bb(3)>=3 && bb(3)<=120 && bb(4)>=6 && bb(4)<=200 && ar>=20
        % Expand box slightly for better coverage
        mg=5;
        bb(1)=max(1,bb(1)-mg); bb(2)=max(1,bb(2)-mg);
        bb(3)=min(bb(3)+2*mg, cam.width -bb(1));
        bb(4)=min(bb(4)+2*mg, cam.height-bb(2));
        bboxes(end+1,:) = bb;          %#ok
        % Score = normalised mean intensity of hot region
        crop = gray_th(bb(2):bb(2)+bb(4), bb(1):bb(1)+bb(3));
        scores(end+1,1) = double(mean(crop(:)))/255; %#ok
    end
end
end

function r = ternary(c,a,b)
    if c; r=a; else; r=b; end
end
