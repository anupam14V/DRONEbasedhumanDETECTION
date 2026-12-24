%% =========================================================
%  camera_feed_sim.m  — UPDATED v2
%  MODULE 3 — Dual Camera Feed + Thermal IR Simulation
%
%  NEW FEATURES:
%    [6] THERMAL CAMERA simulation — converts RGB aerial
%        view to infrared where humans glow bright/hot
%        and terrain stays cool. Night-detection ready.
%    [5] DUAL DRONE coverage — frames generated for both
%        Drone A (left sector) and Drone B (right sector)
%
%  HOW THERMAL WORKS:
%    - Ground temperature = cool blue-green tones (IR cold)
%    - Human body temperature = bright yellow/white (IR hot)
%    - Uses a perceptually accurate false-colour map
%      (similar to FLIR cameras: black=cold, white=hot)
%    - Night-mode toggle: RGB frames go dark, thermal stays
%      fully visible — showing night patrol advantage
%  =========================================================

clc; clear; close all;

base        = 'C:\Users\ASUS\OneDrive\Documents\MATLAB\DroneDetection';
data_dir    = fullfile(base, 'data');
img_dir     = fullfile(base, 'data', 'test_images');
results_dir = fullfile(base, 'results');

%% =========================================================
%  SECTION A — Camera parameters
%% =========================================================
cam.width        = 640;
cam.height       = 480;
cam.fps          = 10;
cam.total_frames = 80;    % matches new 80s simulation
cam.altitude     = 30;

% Person apparent size at 30m altitude
person_h_px = 18;
person_w_px = 7;

fprintf('Generating %d dual-drone frames (RGB + Thermal IR)...\n', cam.total_frames);

%% =========================================================
%  SECTION B — Generate frames for BOTH drones
%% =========================================================

% Pre-allocate
frames_rgb     = zeros(cam.height, cam.width, 3, cam.total_frames, 'uint8');
frames_thermal = zeros(cam.height, cam.width, 3, cam.total_frames, 'uint8');
person_positions = cell(cam.total_frames, 1);
drone_id         = zeros(cam.total_frames, 1);   % 1=DroneA, 2=DroneB

for f = 1:cam.total_frames

    %% Assign frame to a drone (alternating — both patrol simultaneously)
    %  In reality both streams run in parallel; we interleave for simplicity
    did = mod(f-1,2)+1;   % 1 or 2
    drone_id(f) = did;

    %% --- Build RGB background (sandy desert terrain) ---
    if did == 1
        % Drone A sector: slightly more rocky (lighter patches)
        gr = 155 + randi([-12,12],cam.height,cam.width,'int8');
        gg = 138 + randi([-10,10],cam.height,cam.width,'int8');
        gb = 100 + randi([-8, 8], cam.height,cam.width,'int8');
    else
        % Drone B sector: slightly more vegetation (greenish)
        gr = 145 + randi([-10,10],cam.height,cam.width,'int8');
        gg = 148 + randi([-10,10],cam.height,cam.width,'int8');
        gb = 95  + randi([-8, 8], cam.height,cam.width,'int8');
    end
    R = uint8(max(0,min(255, double(gr))));
    G = uint8(max(0,min(255, double(gg))));
    B = uint8(max(0,min(255, double(gb))));

    % Add terrain features (rocks / shrubs)
    for s = 1:10
        sx=randi([5,cam.width-35]); sy=randi([5,cam.height-25]);
        sw=randi([6,22]); sh=randi([5,15]);
        shade = uint8(randi([20,70]));
        R(sy:sy+sh, sx:sx+sw) = uint8(max(0,double(R(sy:sy+sh,sx:sx+sw))-double(shade)));
        G(sy:sy+sh, sx:sx+sw) = uint8(max(0,double(G(sy:sy+sh,sx:sx+sw))-double(shade)));
        B(sy:sy+sh, sx:sx+sw) = uint8(max(0,double(B(sy:sy+sh,sx:sx+sw))-double(shade*0.6)));
    end

    %% --- Place persons (more in later frames = border crossing) ---
    if f < 25;     n_p = randi([0 1]);
    elseif f < 55; n_p = randi([1 2]);
    else;          n_p = randi([2 3]);
    end

    person_positions{f} = [];

    %% --- Thermal: build temperature map first ---
    %  Ground baseline temperature: ~25°C (cool in IR)
    %  Person temperature: ~36°C (hot in IR) + spreading halo
    temp_map = 25 + 3*rand(cam.height, cam.width);   % baseline + noise

    for p = 1:n_p
        px = randi([20, cam.width  - person_w_px - 20]);
        py = randi([20, cam.height - person_h_px - 20]);

        %% Draw RGB person (top-down dark silhouette)
        R(py:py+person_h_px, px:px+person_w_px) = uint8(75  + randi([-8,8]));
        G(py:py+person_h_px, px:px+person_w_px) = uint8(60  + randi([-6,6]));
        B(py:py+person_h_px, px:px+person_w_px) = uint8(50  + randi([-5,5]));

        % Head circle (RGB)
        hcx = px+round(person_w_px/2); hcy = py-4; hr=4;
        for dy=-hr:hr
            for dx=-hr:hr
                if dx^2+dy^2 <= hr^2
                    hy=hcy+dy; hx=hcx+dx;
                    if hy>=1&&hy<=cam.height&&hx>=1&&hx<=cam.width
                        R(hy,hx)=uint8(90); G(hy,hx)=uint8(72); B(hy,hx)=uint8(60);
                    end
                end
            end
        end

        %% [6] Draw THERMAL person — hot core + spreading warm halo
        % Core body: 36-37°C
        temp_map(py:py+person_h_px, px:px+person_w_px) = ...
            36 + 1.5*rand(person_h_px+1, person_w_px+1);

        % Thermal halo (body heat radiating outward)
        halo = 12;
        for dy = -halo:halo
            for dx = -halo:halo
                dist = sqrt(dx^2 + dy^2);
                if dist < halo
                    hy = py + round(person_h_px/2) + dy;
                    hx = px + round(person_w_px/2) + dx;
                    if hy>=1&&hy<=cam.height&&hx>=1&&hx<=cam.width
                        heat = 10 * exp(-dist^2 / (2*(halo/2.5)^2));
                        temp_map(hy,hx) = max(temp_map(hy,hx), 25+heat);
                    end
                end
            end
        end

        person_positions{f}(end+1,:) = [px, py, person_w_px, person_h_px];
    end

    %% Assemble RGB frame
    frames_rgb(:,:,:,f) = cat(3,R,G,B);

    %% [6] Convert temperature map → false-colour thermal image
    %   Uses FLIR-style: cold=dark blue/purple, warm=green,
    %   hot=yellow/white (Iron palette approximation)
    frames_thermal(:,:,:,f) = temp_to_thermal_rgb(temp_map);

    if mod(f,20)==0
        fprintf('  Generated frame %d/%d\n', f, cam.total_frames);
    end
end

fprintf('All frames generated.\n');

%% =========================================================
%  SECTION C — Save all data
%% =========================================================
save(fullfile(data_dir,'camera_frames.mat'), ...
    'frames_rgb','frames_thermal','person_positions','cam','drone_id');
fprintf('Camera frames saved: camera_frames.mat\n');

%% Save individual PNGs for verification
for f = 1:cam.total_frames
    imwrite(frames_rgb(:,:,:,f),     fullfile(img_dir, sprintf('rgb_frame_%03d.png',f)));
    imwrite(frames_thermal(:,:,:,f), fullfile(img_dir, sprintf('ir_frame_%03d.png',f)));
end
fprintf('%d RGB + %d thermal PNGs saved to test_images/\n', ...
    cam.total_frames, cam.total_frames);

%% =========================================================
%  SECTION D — Preview: RGB vs Thermal side-by-side
%% =========================================================
figure('Name','RGB vs Thermal IR Camera Feed','Color','w');
set(gcf,'Position',[80 80 1200 700]);

% Find a frame with persons for the preview
frames_with_p = find(cellfun(@(p) ~isempty(p), person_positions));
preview_frames = frames_with_p(round(linspace(1,numel(frames_with_p),4)));

for k = 1:4
    f = preview_frames(k);
    n_p = size(person_positions{f},1);

    subplot(2,4,k);
    imshow(frames_rgb(:,:,:,f));
    title(sprintf('RGB — Frame %d\n%d person(s) | Drone %d', ...
        f, n_p, drone_id(f)), 'FontSize',8);

    subplot(2,4,4+k);
    imshow(frames_thermal(:,:,:,f));
    title(sprintf('Thermal IR — Frame %d\nHumans = bright hot spots', f),'FontSize',8);
end

sgtitle('Module 3 — Dual Drone Camera Feed: RGB vs Thermal IR');
saveas(gcf, fullfile(results_dir,'rgb_vs_thermal_preview.png'));
fprintf('Preview saved: rgb_vs_thermal_preview.png\n');

%% =========================================================
%  SECTION E — Save annotated thermal video
%% =========================================================
fprintf('\nCreating thermal IR video...\n');
vid_path = fullfile(results_dir,'thermal_ir_feed.avi');
v = VideoWriter(vid_path,'Motion JPEG AVI');
v.FrameRate = cam.fps;
open(v);

for f = 1:cam.total_frames
    frame_ann = frames_thermal(:,:,:,f);
    if ~isempty(person_positions{f})
        for p = 1:size(person_positions{f},1)
            bx=person_positions{f}(p,1); by=person_positions{f}(p,2);
            bw=person_positions{f}(p,3); bh=person_positions{f}(p,4);
            m=6;
            x1=max(1,bx-m); y1=max(1,by-m);
            x2=min(cam.width,bx+bw+m); y2=min(cam.height,by+bh+m);
            frame_ann(y1:y2,x1:x1+1,:)=255; frame_ann(y1:y2,x2:x2+1,:)=255;
            frame_ann(y1:y1+1,x1:x2,:)=255; frame_ann(y2:y2+1,x1:x2,:)=255;
        end
    end
    did_lbl = sprintf('Drone-%s | t=%.1fs', char(64+drone_id(f)), (f-1)/cam.fps);
    frame_ann = insertText(frame_ann,[5 5],did_lbl,'FontSize',10,...
        'BoxColor','black','BoxOpacity',0.7,'TextColor','cyan');
    writeVideo(v, frame_ann);
end
close(v);
fprintf('Thermal IR video saved: thermal_ir_feed.avi\n');

fprintf('\n========================================\n');
fprintf('  MODULE 3 COMPLETE (v2 — Dual + Thermal IR)\n');
fprintf('  Next: Run  human_detection.m\n');
fprintf('========================================\n');

%% =========================================================
%  LOCAL FUNCTION — temperature map → FLIR false-colour RGB
%% =========================================================
function rgb_img = temp_to_thermal_rgb(temp_map)
% Maps temperature range [20°C, 40°C] to FLIR Iron palette
% Cold (20°C) → dark purple/blue
% Warm (30°C) → red/orange
% Hot (36+°C) → bright yellow/white

T_min = 20; T_max = 40;
t_norm = (temp_map - T_min) / (T_max - T_min);
t_norm = max(0, min(1, t_norm));   % clamp [0,1]

% Iron colormap: custom 5-point gradient
% [0]→black, [0.25]→purple, [0.5]→red, [0.75]→orange/yellow, [1]→white
r_map = @(t) min(255, max(0, ...
    255*(t<0.25).*( 2.5*t) + ...
    255*(t>=0.25 & t<0.5).*(0.625+1.5*(t-0.25)) + ...
    255*(t>=0.5).*1));

g_map = @(t) min(255, max(0, ...
    255*(t<0.5).*0 + ...
    255*(t>=0.5 & t<0.75).*(3*(t-0.5)) + ...
    255*(t>=0.75).*(0.75+t)));

b_map = @(t) min(255, max(0, ...
    255*(t<0.25).*(1-3*t) + ...
    255*(t>=0.25 & t<0.5).*(0) + ...
    255*(t>=0.5 & t<0.75).*(0) + ...
    255*(t>=0.75).*(3*(t-0.75))));

R = uint8(r_map(t_norm));
G = uint8(g_map(t_norm));
B = uint8(b_map(t_norm));

rgb_img = cat(3, R, G, B);
end
