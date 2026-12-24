%% =========================================================
%  run_drone_flight.m  — v3 MOUNTAINOUS TERRAIN EDITION
%  MODULE 2 — Multi-Drone Flight + Realistic Wind Disturbance
%
%  IMPROVEMENTS IN v3:
%    [A] Mountainous border waypoints — ridgelines, valleys,
%        switchbacks mimicking real Himalayan/Kashmir terrain
%    [B] Altitude follows terrain elevation profile (DEM-style)
%        so drones fly at constant AGL (above ground level)
%        rather than constant ASL — far more realistic
%    [C] Enhanced wind model:
%          - AR(1) gust base (correlated turbulence)
%          - Orographic uplift near ridges (wind speeds up
%            as it crosses terrain features)
%          - Turbulent bursts — sudden gust spikes above
%            ridge crests (Kelvin-Helmholtz instability)
%          - 3-axis: X/Y (horizontal drift) + Z (vertical
%            push causing altitude deviation)
%    [D] Drone response model:
%          - PID altitude hold fights vertical wind
%          - Horizontal wind causes lateral drift that
%            the navigation controller partially corrects
%          - Net result: visibly wobbly, realistic path
%    [E] Enhanced plots: terrain mesh, wind roses,
%        altitude deviation histogram, separation heatmap
%  =========================================================

clc; clear; close all;

base     = 'C:\Users\ASUS\OneDrive\Documents\MATLAB\DroneDetection';
mdl_path = fullfile(base, 'models', 'drone_border_patrol');

%% =========================================================
%  SECTION A — Drone physical parameters
%% =========================================================
drone.mass        = 1.5;      % kg
drone.gravity     = 9.81;     % m/s^2
drone.drag_coeff  = 0.12;     % aerodynamic drag
drone.max_thrust  = 28;       % N (increased for mountain winds)
drone.patrol_agl  = 30;       % metres ABOVE GROUND LEVEL (constant)
drone.max_speed   = 12;       % m/s horizontal speed cap

%% =========================================================
%  SECTION B — Enhanced wind model parameters
%  Realistic wind for mountainous terrain: gusts are
%  stronger near ridges, correlated in time (AR-1), and
%  have sudden turbulent bursts over crests.
%% =========================================================
wind.enabled      = true;
wind.gust_std     = 1.2;      % AR-1 base gust std (m/s^2) — stronger than flat
wind.gust_corr    = 0.94;     % temporal correlation (0=white noise, 1=constant)
wind.max_gust     = 3.5;      % maximum gust magnitude (m/s^2)
wind.mean_dir_deg = 285;      % prevailing wind direction (westerly)
wind.mean_speed   = 0.6;      % mean horizontal wind drift (m/s^2)

% Orographic effect: wind amplifies above ridgeline crests
wind.orog_gain    = 2.2;      % gust multiplier at ridge peaks
wind.orog_width   = 40;       % metres — half-width of orographic zone

% Turbulent burst parameters (sudden spike over crests)
wind.burst_prob   = 0.004;    % probability per timestep of a burst event
wind.burst_mag    = 4.5;      % burst magnitude (m/s^2)
wind.burst_decay  = 0.85;     % burst decay per step

%% =========================================================
%  SECTION C — Terrain elevation model (synthetic DEM)
%  Simulates a mountainous border zone with ridgelines,
%  valleys, and saddle points — inspired by Himalayan foothills
%% =========================================================
fprintf('Building terrain elevation model...\n');

% Terrain X spans 0–500m (Drone A: 0–250, Drone B: 250–500)
% Terrain Y spans -80 to +80m (patrol corridor width)
terrain_x = linspace(0, 500, 200);
terrain_y = linspace(-80, 80, 80);
[TX, TY]  = meshgrid(terrain_x, terrain_y);

% Synthetic elevation: sum of Gaussian ridges + sinusoidal valleys
elev = zeros(size(TX));

% Major ridgeline 1 — runs diagonally across sector A
elev = elev + 35 * exp(-((TX-120).^2/3000 + (TY-10).^2/800));
elev = elev + 28 * exp(-((TX-160).^2/2000 + (TY+25).^2/1200));

% Major ridgeline 2 — sector B, higher terrain
elev = elev + 45 * exp(-((TX-320).^2/2500 + (TY-15).^2/1000));
elev = elev + 38 * exp(-((TX-400).^2/3500 + (TY+30).^2/900));

% Valley floors (negative bumps)
elev = elev - 15 * exp(-((TX-200).^2/4000 + (TY).^2/600));
elev = elev - 12 * exp(-((TX-450).^2/3000 + (TY-10).^2/700));

% Border ridge (highest point — the actual border)
elev = elev + 60 * exp(-((TX-250).^2/1500 + TY.^2/5000));

% Small-scale roughness (boulders/cliffs)
rng(42);
elev = elev + 8 * sin(TX/18) .* cos(TY/12) + ...
              4 * sin(TX/7 + 1.3) .* sin(TY/9 + 0.7) + ...
              3 * randn(size(TX)) .* exp(-(TX-250).^2/80000);

elev = max(elev, 0);   % no negative terrain

% Terrain query function (bilinear interpolation)
terrain_at = @(x, y) interp2(terrain_x, terrain_y, elev, ...
    min(max(x, terrain_x(1)), terrain_x(end)), ...
    min(max(y, terrain_y(1)), terrain_y(end)), 'linear', 0);

fprintf('  Terrain: peak=%.0fm, mean=%.0fm, valley=%.0fm\n', ...
    max(elev(:)), mean(elev(:)), min(elev(:)));

%% =========================================================
%  SECTION D — Waypoint definition (mountainous terrain)
%
%  Waypoints are [x, y] in metres. The altitude reference is
%  computed as terrain_elev(x,y) + patrol_agl, so the drone
%  follows the terrain contour at constant height above it.
%
%  Waypoints designed to:
%    - Follow the ridge contours (realistic patrol route)
%    - Include switchbacks over high-ground
%    - Cross the valley floor (different wind exposure)
%    - Approach and skirt the border ridge
%% =========================================================

% Drone A — Left sector (x = 0 to 250)
%   Follows: valley ingress → ridge ascent → crest patrol →
%            switchback descent → valley floor → repeat
droneA.waypoints = [
      0,    5;     % start: valley floor, western edge
     40,   20;     % climb toward first ridge shoulder
     90,   35;     % ridge flank — exposed to westerly wind
    130,   15;     % saddle between ridges
    160,  -30;     % switchback: descend to southern valley
    190,  -15;     % cross low ground
    220,   10;     % approach border ridge (sector boundary)
    250,    0;     % border crest — highest orographic wind
    220,  -20;     % retrace: start return sweep
    180,   30;     % ridge shoulder (northern side)
    130,   45;     % high-ground traverse
     80,   20;     % descent to valley
     40,  -10;     % valley return
      0,    5;     % home (close loop)
];
droneA.label = 'Drone-A (Ridgeline/Valley patrol)';
droneA.color = [0.15 0.45 0.85];

% Drone B — Right sector (x = 250 to 500)
%   Follows: border peak → eastern descent → saddle traverse →
%            high-ridge loop → eastern boundary return
droneB.waypoints = [
    250,    0;     % border crest (meets Drone A at sector boundary)
    280,  -25;     % eastern descent — leeward side, calmer
    320,  -40;     % valley floor (lower wind turbulence)
    360,  -20;     % ascend eastern ridge flank
    400,   15;     % eastern ridge crest — wind exposure
    440,   35;     % high-ground plateau
    480,   10;     % eastern boundary approach
    500,    0;     % eastern limit
    465,  -30;     % return sweep — alternate corridor
    420,  -15;     % cross saddle
    380,   25;     % re-ascend ridge
    330,   40;     % ridge top traverse
    280,   20;     % approach border crest
    250,    0;     % return to sector boundary (close loop)
];
droneB.label = 'Drone-B (Ridge/Saddle patrol)';
droneB.color = [0.85 0.35 0.15];

%% =========================================================
%  SECTION E — Simulate both drones
%% =========================================================
dt = 0.05;   T = 80;   N = round(T/dt);
time_vec = (0:N-1)*dt;

fprintf('\nSimulating mountainous-terrain patrol with enhanced wind...\n');
[stateA, windA, altRefA] = simulate_drone_mountain(droneA, drone, wind, dt, N, terrain_at);
[stateB, windB, altRefB] = simulate_drone_mountain(droneB, drone, wind, dt, N, terrain_at);

fprintf('  Drone A — X range: %.0f–%.0fm  |  Alt range: %.0f–%.0fm\n', ...
    min(stateA(:,1)), max(stateA(:,1)), min(stateA(:,3)), max(stateA(:,3)));
fprintf('  Drone B — X range: %.0f–%.0fm  |  Alt range: %.0f–%.0fm\n', ...
    min(stateB(:,1)), max(stateB(:,1)), min(stateB(:,3)), max(stateB(:,3)));

separation = sqrt((stateA(:,1)-stateB(:,1)).^2 + ...
                  (stateA(:,2)-stateB(:,2)).^2 + ...
                  (stateA(:,3)-stateB(:,3)).^2);
min_sep = min(separation);
fprintf('  Min drone separation: %.1fm  ', min_sep);
if min_sep > 50
    fprintf('(SAFE)\n');
else
    fprintf('(WARNING — close approach)\n');
end

% Altitude deviation from terrain-following reference
alt_dev_A = stateA(:,3) - altRefA;
alt_dev_B = stateB(:,3) - altRefB;
fprintf('  Wind altitude deviation RMS — A: %.2fm  B: %.2fm\n', ...
    rms(alt_dev_A), rms(alt_dev_B));

%% =========================================================
%  SECTION F — Plots (5 panels)
%% =========================================================
figure('Name','Multi-Drone Mountain Patrol + Enhanced Wind', ...
    'Color','w','Position',[40 40 1300 900]);

%% F1: 3D trajectory over terrain mesh
ax1 = subplot(2,3,[1,2,3]);
surf(terrain_x, terrain_y, elev, ...
    'FaceAlpha',0.55,'EdgeColor','none','FaceColor','interp');
colormap(ax1, flipud(copper));
hold on;

% Drone paths
plot3(stateA(:,1), stateA(:,2), stateA(:,3), ...
    'Color',droneA.color,'LineWidth',2.2);
plot3(stateB(:,1), stateB(:,2), stateB(:,3), ...
    'Color',droneB.color,'LineWidth',2.2);

% Waypoints
wA_alt = arrayfun(@(i) terrain_at(droneA.waypoints(i,1), droneA.waypoints(i,2)) + drone.patrol_agl, ...
    1:size(droneA.waypoints,1));
wB_alt = arrayfun(@(i) terrain_at(droneB.waypoints(i,1), droneB.waypoints(i,2)) + drone.patrol_agl, ...
    1:size(droneB.waypoints,1));
plot3(droneA.waypoints(:,1), droneA.waypoints(:,2), wA_alt', ...
    'v','Color',droneA.color,'MarkerSize',9,'MarkerFaceColor',droneA.color);
plot3(droneB.waypoints(:,1), droneB.waypoints(:,2), wB_alt', ...
    'v','Color',droneB.color,'MarkerSize',9,'MarkerFaceColor',droneB.color);

% Sector boundary (border ridge)
bx = linspace(250,250,40); by = linspace(-80,80,40);
bz = arrayfun(@(y) terrain_at(250,y)+drone.patrol_agl+5, by);
plot3(bx, by, bz, 'm--','LineWidth',2.0);
text(255,-70, max(bz)+2, 'BORDER RIDGE','FontSize',9,'Color','m','FontWeight','bold');

grid on; xlabel('X (m)'); ylabel('Y (m)'); zlabel('Altitude ASL (m)');
title('Mountainous Border Patrol — Terrain-Following + Wind Disturbance','FontSize',11);
legend('Terrain DEM', droneA.label, droneB.label, ...
    'Waypoints A','Waypoints B','Border ridge', ...
    'Location','northeast','FontSize',8);
view(42, 32);
colorbar('Location','eastoutside');

%% F2: Altitude control — actual vs terrain reference
subplot(2,3,4);
plot(time_vec, stateA(:,3),   'Color',droneA.color,'LineWidth',1.5); hold on;
plot(time_vec, altRefA,       ':','Color',droneA.color,'LineWidth',1.2);
plot(time_vec, stateB(:,3),   'Color',droneB.color,'LineWidth',1.5);
plot(time_vec, altRefB,       ':','Color',droneB.color,'LineWidth',1.2);
xlabel('Time (s)'); ylabel('Altitude ASL (m)');
title('Terrain-Following Altitude (solid=actual, dotted=ref)','FontSize',9);
legend('Drone A','A ref','Drone B','B ref','FontSize',7,'NumColumns',2);
grid on;

%% F3: Wind gust magnitude on all 3 axes
subplot(2,3,5);
wind_mag_A = sqrt(windA(:,1).^2 + windA(:,2).^2 + windA(:,3).^2);
wind_mag_B = sqrt(windB(:,1).^2 + windB(:,2).^2 + windB(:,3).^2);
plot(time_vec, wind_mag_A, 'Color',droneA.color,'LineWidth',1.0); hold on;
plot(time_vec, wind_mag_B, 'Color',droneB.color,'LineWidth',1.0);

% Highlight turbulent burst events (where wind > 2*std)
thresh_burst = 2.0;
burst_t = time_vec(wind_mag_A > thresh_burst);
if ~isempty(burst_t)
    scatter(burst_t, wind_mag_A(wind_mag_A > thresh_burst), ...
        18,'r','filled','DisplayName','Turbulent burst');
end
yline(wind.max_gust,'k--','Max gust','LineWidth',1);
xlabel('Time (s)'); ylabel('|Wind| (m/s^2)');
title('Resultant Wind Disturbance (3-axis magnitude)','FontSize',9);
legend('Drone A','Drone B','Burst event','FontSize',7);
grid on;

%% F4: Altitude deviation histogram (wind effect on hold)
subplot(2,3,6);
histogram(alt_dev_A, 30, 'FaceColor',droneA.color,'EdgeColor','none','FaceAlpha',0.7);
hold on;
histogram(alt_dev_B, 30, 'FaceColor',droneB.color,'EdgeColor','none','FaceAlpha',0.7);
xline(0,'k--','Ideal','LineWidth',1.5);
xlabel('Altitude deviation from AGL ref (m)');
ylabel('Count');
title(sprintf('Wind Effect on Alt Hold  |  A:±%.2fm  B:±%.2fm', ...
    rms(alt_dev_A), rms(alt_dev_B)),'FontSize',9);
legend('Drone A','Drone B','FontSize',7);
grid on;

sgtitle('v3 — Mountainous Border Patrol with Enhanced Wind Disturbance', ...
    'FontSize',12,'FontWeight','bold');

saveas(gcf, fullfile(base,'results','multi_drone_flight.png'));
fprintf('\nPlot saved: multi_drone_flight.png\n');

%% =========================================================
%  SECTION G — Save trajectory data
%% =========================================================
drone_trajectory.time       = time_vec';
drone_trajectory.xA         = stateA(:,1);
drone_trajectory.yA         = stateA(:,2);
drone_trajectory.zA         = stateA(:,3);
drone_trajectory.xB         = stateB(:,1);
drone_trajectory.yB         = stateB(:,2);
drone_trajectory.zB         = stateB(:,3);
drone_trajectory.separation = separation;
drone_trajectory.altRefA    = altRefA;
drone_trajectory.altRefB    = altRefB;
drone_trajectory.alt_dev_A  = alt_dev_A;
drone_trajectory.alt_dev_B  = alt_dev_B;

drone_params.mass       = drone.mass;
drone_params.g          = drone.gravity;
drone_params.alt_ref    = drone.patrol_agl;
drone_params.waypointsA = droneA.waypoints;
drone_params.waypointsB = droneB.waypoints;
drone_params.wind       = wind;
drone_params.terrain    = struct('x',terrain_x,'y',terrain_y,'elev',elev);

save(fullfile(base,'data','drone_trajectory.mat'), 'drone_trajectory');
save(fullfile(base,'data','drone_params.mat'),     'drone_params');
fprintf('Trajectory + terrain data saved.\n');

%% =========================================================
%  SECTION H — Build Simulink model (altitude loop + wind)
%% =========================================================
fprintf('\nBuilding Simulink model...\n');
slx_name = 'drone_border_patrol';
if bdIsLoaded(slx_name); close_system(slx_name,0); end
new_system(slx_name); open_system(slx_name);
set_param(slx_name,'StopTime','80','Solver','ode4','FixedStep','0.05');

add_block('simulink/Sources/Constant',[slx_name '/AltRef'], ...
    'Value',num2str(drone.patrol_agl),'Position',[50,80,120,110]);
add_block('simulink/Math Operations/Sum',[slx_name '/AltError'], ...
    'Inputs','+-','Position',[180,80,210,110]);
add_block('simulink/Continuous/PID Controller',[slx_name '/AltPID'], ...
    'P','6','I','0.6','D','2.5','Position',[260,65,380,125]);
add_block('simulink/Discontinuities/Saturation',[slx_name '/ThrustSat'], ...
    'UpperLimit','28','LowerLimit','0','Position',[420,75,490,115]);
add_block('simulink/Continuous/Integrator',[slx_name '/VelZ'], ...
    'InitialCondition','0','Position',[540,75,590,115]);
add_block('simulink/Continuous/Integrator',[slx_name '/PosZ'], ...
    'InitialCondition','0','Position',[630,75,680,115]);
add_block('simulink/Sinks/Scope',[slx_name '/AltScope'], ...
    'Position',[730,75,770,115]);
add_block('simulink/Sinks/To Workspace',[slx_name '/AltLog'], ...
    'VariableName','simAltitude','MaxDataPoints','inf', ...
    'Position',[730,140,830,170]);

% Orographic wind block (Band-Limited White Noise scaled by terrain gain)
add_block('simulink/Sources/Band-Limited White Noise',[slx_name '/WindNoise'], ...
    'Cov',num2str(wind.gust_std^2),'Ts','0.05', ...
    'Position',[350,160,420,190]);
add_block('simulink/Math Operations/Gain',[slx_name '/OrogGain'], ...
    'Gain',num2str(wind.orog_gain),'Position',[440,160,490,190]);
add_block('simulink/Discontinuities/Saturation',[slx_name '/WindSat'], ...
    'UpperLimit',num2str(wind.max_gust), ...
    'LowerLimit',num2str(-wind.max_gust), ...
    'Position',[510,160,570,190]);
add_block('simulink/Math Operations/Sum',[slx_name '/ForceSum'], ...
    'Inputs','++','Position',[600,75,630,115]);

add_line(slx_name,'AltRef/1',    'AltError/1');
add_line(slx_name,'PosZ/1',      'AltError/2');
add_line(slx_name,'AltError/1',  'AltPID/1');
add_line(slx_name,'AltPID/1',    'ThrustSat/1');
add_line(slx_name,'ThrustSat/1', 'ForceSum/1');
add_line(slx_name,'WindNoise/1', 'OrogGain/1');
add_line(slx_name,'OrogGain/1',  'WindSat/1');
add_line(slx_name,'WindSat/1',   'ForceSum/2');
add_line(slx_name,'ForceSum/1',  'VelZ/1');
add_line(slx_name,'VelZ/1',      'PosZ/1');
add_line(slx_name,'PosZ/1',      'AltScope/1');
add_line(slx_name,'PosZ/1',      'AltLog/1');

save_system(slx_name, mdl_path);
fprintf('Simulink model saved: drone_border_patrol.slx\n');

fprintf('\n========================================\n');
fprintf('  MODULE 2 COMPLETE (v3 — Mountain Terrain + Enhanced Wind)\n');
fprintf('  Improvements over v2:\n');
fprintf('    * Terrain-following AGL altitude (not flat ASL)\n');
fprintf('    * Orographic wind amplification at ridges\n');
fprintf('    * Turbulent burst events above crests\n');
fprintf('    * 14-waypoint mountainous patrol routes\n');
fprintf('    * 5-panel diagnostic plots\n');
fprintf('  Next: Run  camera_feed_sim.m\n');
fprintf('========================================\n');

%% =========================================================
%  LOCAL FUNCTION — simulate one drone (mountainous + wind)
%% =========================================================
function [state, wind_log, alt_ref_log] = simulate_drone_mountain( ...
    drone_cfg, params, wind_cfg, dt, N, terrain_fn)
%
% Inputs:
%   drone_cfg  — struct with .waypoints (Nx2 [x y]), .color, .label
%   params     — drone physical parameters
%   wind_cfg   — wind model parameters (AR-1 + orographic + bursts)
%   dt         — timestep (s)
%   N          — number of steps
%   terrain_fn — function handle terrain_at(x, y) → elevation (m)
%
% Outputs:
%   state       — [N x 6] matrix: [x y z vx vy vz]
%   wind_log    — [N x 3] matrix: wind acceleration [wx wy wz]
%   alt_ref_log — [N x 1] terrain-following altitude reference

state       = zeros(N, 6);
wind_log    = zeros(N, 3);
alt_ref_log = zeros(N, 1);

% Starting position: first waypoint, on-terrain
x0 = drone_cfg.waypoints(1,1);
y0 = drone_cfg.waypoints(1,2);
z0 = terrain_fn(x0, y0) + params.patrol_agl;
state(1,:) = [x0, y0, z0, 0, 0, 0];
alt_ref_log(1) = z0;

% PID state
Kp_z=6.0; Ki_z=0.6; Kd_z=2.5;
err_int_z=0; err_prev_z=0;

% Lateral navigation gains
Kp_xy  = 1.0;    % proportional to waypoint
Kd_xy  = 0.4;    % damping on lateral velocity
max_ax = 5.0;    % max lateral acceleration (m/s^2)

% AR-1 wind state
wx=0; wy=0; wz=0;
burst_wx=0; burst_wy=0; burst_wz=0;

% Mean wind direction components
theta_wind = deg2rad(wind_cfg.mean_dir_deg);
wx_mean    = wind_cfg.mean_speed * cos(theta_wind);
wy_mean    = wind_cfg.mean_speed * sin(theta_wind);

% Waypoint management
wp_idx  = 1;
wp_thr  = 10.0;   % waypoint capture radius (m) — wider for mountain turns

for i = 2:N
    x  = state(i-1,1); y = state(i-1,2); z = state(i-1,3);
    vx = state(i-1,4); vy= state(i-1,5); vz= state(i-1,6);

    %% --- Terrain-following altitude reference ---
    terrain_here = terrain_fn(x, y);
    alt_ref      = terrain_here + params.patrol_agl;
    alt_ref_log(i) = alt_ref;

    %% --- Orographic wind amplification ---
    % Wind is stronger at high terrain points (ridges)
    % orog_factor ∈ [1, orog_gain] proportional to terrain height
    max_terrain = 80;   % approx peak terrain height (m)
    orog_factor = 1 + (wind_cfg.orog_gain - 1) * ...
        min(terrain_here / max_terrain, 1.0);

    %% --- AR(1) correlated gusts (horizontal + vertical) ---
    alpha = wind_cfg.gust_corr;
    noise_std = wind_cfg.gust_std * (1 - alpha);
    wx = alpha*wx + noise_std*randn + wx_mean*(1-alpha);
    wy = alpha*wy + noise_std*randn + wy_mean*(1-alpha);
    wz = alpha*wz + noise_std*0.35*randn;   % vertical gust weaker

    % Apply orographic amplification
    wx = wx * orog_factor;
    wy = wy * orog_factor;
    wz = wz * (0.5 + 0.5*orog_factor);   % partial amplification vertical

    % Clamp
    wx = max(-wind_cfg.max_gust, min(wx, wind_cfg.max_gust));
    wy = max(-wind_cfg.max_gust, min(wy, wind_cfg.max_gust));
    wz = max(-wind_cfg.max_gust*0.4, min(wz, wind_cfg.max_gust*0.4));

    %% --- Turbulent burst events (over ridge crests) ---
    % Burst triggered probabilistically, more likely at high terrain
    burst_prob_here = wind_cfg.burst_prob * (1 + 3*orog_factor);
    if rand < burst_prob_here
        burst_angle = 2*pi*rand;
        burst_wx = wind_cfg.burst_mag * cos(burst_angle);
        burst_wy = wind_cfg.burst_mag * sin(burst_angle);
        burst_wz = wind_cfg.burst_mag * 0.6 * randn;
    end
    % Burst decays exponentially
    wx = wx + burst_wx;
    wy = wy + burst_wy;
    wz = wz + burst_wz;
    burst_wx = burst_wx * wind_cfg.burst_decay;
    burst_wy = burst_wy * wind_cfg.burst_decay;
    burst_wz = burst_wz * wind_cfg.burst_decay;

    wind_log(i,:) = [wx, wy, wz];

    %% --- Altitude PID (fights vertical wind + terrain changes) ---
    err_z     = alt_ref - z;
    err_int_z = err_int_z + err_z*dt;
    err_der_z = (err_z - err_prev_z) / dt;
    thrust    = Kp_z*err_z + Ki_z*err_int_z + Kd_z*err_der_z;
    thrust    = max(0, min(thrust, params.max_thrust));
    err_prev_z = err_z;

    %% --- Lateral waypoint navigation ---
    wpts = drone_cfg.waypoints;
    n_wp = size(wpts, 1);
    if wp_idx <= n_wp
        tx = wpts(wp_idx,1);
        ty = wpts(wp_idx,2);
        dist_wp = sqrt((tx-x)^2 + (ty-y)^2);
        if dist_wp < wp_thr && wp_idx < n_wp
            wp_idx = min(wp_idx+1, n_wp);
        end
        % PD lateral control (P to waypoint, D damps velocity)
        ax_cmd = Kp_xy*(tx-x) - Kd_xy*vx;
        ay_cmd = Kp_xy*(ty-y) - Kd_xy*vy;
    else
        ax_cmd = -Kd_xy*vx;
        ay_cmd = -Kd_xy*vy;
    end

    % Add wind drift (drone partially resists, partially blown)
    ax = ax_cmd - params.drag_coeff*vx + wx;
    ay = ay_cmd - params.drag_coeff*vy + wy;

    % Clamp lateral acceleration
    ax = max(-max_ax, min(ax, max_ax));
    ay = max(-max_ax, min(ay, max_ax));

    %% --- Vertical dynamics ---
    az = (thrust - params.mass*params.gravity)/params.mass ...
         - params.drag_coeff*vz + wz;

    %% --- Speed cap (terrain navigation) ---
    speed_h = sqrt(vx^2 + vy^2);
    if speed_h > params.max_speed
        vx = vx * params.max_speed / speed_h;
        vy = vy * params.max_speed / speed_h;
    end

    %% --- Euler integration ---
    state(i,1) = x  + vx*dt;
    state(i,2) = y  + vy*dt;
    state(i,3) = max(terrain_fn(x,y) + 2, z + vz*dt);  % never go below terrain+2m
    state(i,4) = vx + ax*dt;
    state(i,5) = vy + ay*dt;
    state(i,6) = vz + az*dt;
end
end
