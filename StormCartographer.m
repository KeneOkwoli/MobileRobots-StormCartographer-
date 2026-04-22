%% STORM CARTOGRAPHER — 3D Navigation Simulation

% Clearing all windows at the start
clear; clc; close all;

%% PARAMETERS


% Simulation
dt    = 0.05;       % time step (s)
T     = 150;        % max simulation time (s)
t     = 0:dt:T;

% Environment — open Jovian atmosphere, no hard boundaries
START = [-5, -5,  0.5];   % [x, y, z] start position
GOAL  = [  8,  8,  6];   % [x, y, z] goal position
GOAL_TOL = 0.4;           % goal tolerance radius (m)

% Obstacles — spheres: [cx, cy, cz, radius]
OBSTACLES = [
     3,   3,  4,  0.9;
    -3,  -2,  3,  0.9;
     5,  -3,  5,  0.9;
    -1,   4,  4,  0.9;
     2,   0,  6,  0.8;   % extra obstacle at higher altitude
    -4,   5,  2,  0.8;   % extra obstacle at lower altitude
];

% Sensor noise
IMU_NOISE = 0.2;
OF_NOISE  = 0.01;

% Buoyancy parameters (vertical axis only)
% The drone modulates envelope density to ascend/descend passively
BUOY_GAIN      = 0.6;    % how aggressively to correct altitude
BUOY_MAX_VEL   = 0.4;    % max vertical velocity from buoyancy (m/s)
BUOY_DAMPING   = 0.85;   % damping on vertical velocity (energy dissipation)

% Raycast sensor
RAY_COUNT  = 12;
RAY_RANGE  = 3.5;
RAY_STEPS  = 50;
RAY_K_REP  = 4.0;

% Potential field (horizontal)
K_ATT = 2.5;
K_REP = 2.0;
D_INF = 1.8;

% PID gains (horizontal only — vertical handled by buoyancy)
Kp = 3.0;
Ki = 0.08;
Kd = 0.6;

% Visual offsets for sensor estimate separation on plots
IMU_DISP   = [0.15,  0.45,  0.15];
FUSED_DISP = [-0.15, -0.45, -0.15];

%% INITIALISE STATE


position     = START;
velocity     = [0, 0, 0];
imu_position = START;
fused_pos    = START;
z_vel        = 0; % buoyancy-controlled vertical velocity

prev_error   = [0, 0];
integral_err = [0, 0];

N = length(t);
pos_history      = zeros(N, 3);
imu_history      = zeros(N, 3);
fused_history    = zeros(N, 3);
vel_history      = zeros(N, 3);
error_history    = zeros(N, 1);
of_history       = zeros(N, 2);
z_history        = zeros(N, 1);


%% SET UP FIGURE — side by side 2D + 3D


fig = figure('Name', 'Storm Cartographer 3D', ...
             'Position', [30 30 1400 700]);
fig.Color = [0.02 0.04 0.08];

theta = linspace(0, 2*pi, 50);

% ── Left panel: top-down 2D view ───
ax2d = subplot(1, 2, 1);
set(ax2d, 'Color', [0.05 0.08 0.15], ...
          'XColor', 'w', 'YColor', 'w', ...
          'GridColor', [0.3 0.3 0.4]);
axis(ax2d, [-12 12 -12 12]);
hold(ax2d, 'on');
grid(ax2d, 'on');
title(ax2d, 'Top-Down View (X-Y Plane)', 'Color', 'w');
xlabel(ax2d, 'X (m)', 'Color', 'w');
ylabel(ax2d, 'Y (m)', 'Color', 'w');

% Draw obstacle footprints (projected onto XY plane)
for i = 1:size(OBSTACLES, 1)
    ox = OBSTACLES(i,1) + OBSTACLES(i,4) * cos(theta);
    oy = OBSTACLES(i,2) + OBSTACLES(i,4) * sin(theta);
    fill(ax2d, ox, oy, [0.6 0.3 0.1], 'EdgeColor', [0.8 0.5 0.2], ...
         'FaceAlpha', 0.7);
    ix = OBSTACLES(i,1) + D_INF * cos(theta);
    iy = OBSTACLES(i,2) + D_INF * sin(theta);
    plot(ax2d, ix, iy, '--', 'Color', [0.6 0.3 0.1 0.3]);
end

% Start and goal (projected)
h_leg_start = plot(ax2d, START(1), START(2), 'go', ...
    'MarkerSize', 12, 'MarkerFaceColor', 'g');
h_leg_goal  = plot(ax2d, GOAL(1), GOAL(2), 'r*', 'MarkerSize', 14, 'LineWidth', 2);

% Live 2D trajectory lines
h2_true  = plot(ax2d, NaN, NaN, '-',  'Color', [0 0.7 1], 'LineWidth', 2);
h2_imu   = plot(ax2d, NaN, NaN, 'y--','LineWidth', 1.2);
h2_fused = plot(ax2d, NaN, NaN, 'w:', 'LineWidth', 1.5);
h2_drone = plot(ax2d, START(1), START(2), 'o', ...
    'MarkerSize', 14, 'MarkerFaceColor', [0 0.6 1], ...
    'MarkerEdgeColor', 'w', 'LineWidth', 2);

% Sensor rays (2D)
h2_rays = gobjects(RAY_COUNT, 1);
for r = 1:RAY_COUNT
    h2_rays(r) = plot(ax2d, NaN, NaN, ':', ...
        'Color', [1 0.4 0.7], 'LineWidth', 0.8);
end

legend(ax2d, ...
    [h2_true, h2_imu, h2_fused, h2_drone, h2_rays(1), h_leg_start, h_leg_goal], ...
    'True Path', 'IMU Estimate', 'Fused Estimate', ...
    'Drone (current)', 'Sensor Rays', 'Start', 'Goal', ...
    'TextColor', 'w', 'Color', [0.08 0.08 0.15], ...
    'Location', 'northwest', 'AutoUpdate', 'off');

% ── Right panel: 3D perspective view ───
ax3d = subplot(1, 2, 2);
set(ax3d, 'Color', [0.03 0.05 0.12], ...
          'XColor', 'w', 'YColor', 'w', 'ZColor', 'w', ...
          'GridColor', [0.3 0.3 0.4]);
axis(ax3d, [-12 12 -12 12 0 10]);
hold(ax3d, 'on');
grid(ax3d, 'on');
view(ax3d, -35, 25);    % initial camera angle
title(ax3d, '3D Perspective View', 'Color', 'w');
xlabel(ax3d, 'X (m)', 'Color', 'w');
ylabel(ax3d, 'Y (m)', 'Color', 'w');
zlabel(ax3d, 'Z — Altitude (m)', 'Color', 'w');

% Draw 3D obstacle spheres (wireframe approximation)
[sx, sy, sz] = sphere(16);
for i = 1:size(OBSTACLES, 1)
    cx = OBSTACLES(i,1); cy = OBSTACLES(i,2);
    cz = OBSTACLES(i,3); cr = OBSTACLES(i,4);
    surf(ax3d, cx + cr*sx, cy + cr*sy, cz + cr*sz, ...
        'FaceColor', [0.6 0.3 0.1], ...
        'EdgeColor', [0.8 0.5 0.2], ...
        'FaceAlpha', 0.5, ...
        'EdgeAlpha', 0.3);
end

% Goal sphere
[gx, gy, gz] = sphere(10);
surf(ax3d, GOAL(1) + GOAL_TOL*gx, GOAL(2) + GOAL_TOL*gy, ...
     GOAL(3) + GOAL_TOL*gz, ...
    'FaceColor', 'r', 'EdgeColor', 'none', 'FaceAlpha', 0.3);

% Start and goal markers
plot3(ax3d, START(1), START(2), START(3), 'go', ...
    'MarkerSize', 12, 'MarkerFaceColor', 'g');
plot3(ax3d, GOAL(1), GOAL(2), GOAL(3), 'r*', ...
    'MarkerSize', 14, 'LineWidth', 2);

% Altitude goal line (dashed vertical to show target Z)
plot3(ax3d, [GOAL(1) GOAL(1)], [GOAL(2) GOAL(2)], [0 GOAL(3)], ...
    'r:', 'LineWidth', 1);

% Live 3D trajectory lines
h3_true  = plot3(ax3d, NaN, NaN, NaN, '-',  'Color', [0 0.7 1], 'LineWidth', 2);
h3_imu   = plot3(ax3d, NaN, NaN, NaN, 'y--','LineWidth', 1.0);
h3_fused = plot3(ax3d, NaN, NaN, NaN, 'w:', 'LineWidth', 1.2);
h3_drone = plot3(ax3d, START(1), START(2), START(3), 'o', ...
    'MarkerSize', 14, 'MarkerFaceColor', [0 0.6 1], ...
    'MarkerEdgeColor', 'w', 'LineWidth', 2);

% Vertical projection line (shadow on XY plane)
h3_shadow = plot3(ax3d, NaN, NaN, NaN, '--', ...
    'Color', [0 0.4 0.6], 'LineWidth', 0.8);

% Altitude indicator (vertical bar from shadow to drone)
h3_alt = plot3(ax3d, [NaN NaN], [NaN NaN], [NaN NaN], '-', ...
    'Color', [0.5 0.8 1], 'LineWidth', 1.5);

% Capture start and goal as named handles for the 3D legend
h3_start = plot3(ax3d, START(1), START(2), START(3), 'o', ...
    'MarkerSize', 10, 'MarkerFaceColor', 'g', 'MarkerEdgeColor', 'g');
h3_goal  = plot3(ax3d, GOAL(1), GOAL(2), GOAL(3), 'r*', ...
    'MarkerSize', 12, 'LineWidth', 2);

legend(ax3d, ...
    [h3_true, h3_imu, h3_fused, h3_drone, h3_start, h3_goal], ...
    'True Path', 'IMU Estimate', 'Fused Estimate', 'Drone', 'Start', 'Goal', ...
    'TextColor', 'w', 'Color', [0.08 0.08 0.12], ...
    'Location', 'northwest', 'AutoUpdate', 'off');

% Altitude display text
alt_text = text(ax3d, -11, -11, 9.5, 'ALT: 0.0 m', ...
    'Color', [0.5 0.8 1], 'FontName', 'Courier New', ...
    'FontSize', 9, 'FontWeight', 'bold');

%% MAIN SIMULATION LOOP


fprintf('Storm Cartographer 3D simulation running...\n');
reached_goal = false;

for i = 1:N

    %% ── 1. BUOYANCY ALTITUDE CONTROL (vertical axis) ───
    % The envelope modulates density to reach target altitude.

    z_error   = GOAL(3) - position(3);
    z_target  = BUOY_GAIN * z_error;                    % target z velocity
    z_target  = max(min(z_target, BUOY_MAX_VEL), -BUOY_MAX_VEL); % clamp
    z_vel     = BUOY_DAMPING * z_vel + (1 - BUOY_DAMPING) * z_target; % smooth


    %% ── 2. RAYCAST SENSOR (3D) ───
    [ray_force_h, ray_endpoints] = raycast_sensor_3d( ...
        position, velocity, OBSTACLES, ...
        RAY_COUNT, RAY_RANGE, RAY_STEPS, RAY_K_REP);

    %% ── 3. POTENTIAL FIELD (horizontal: X-Y only) ────
    to_goal_h = GOAL(1:2) - position(1:2);
    dist_goal = norm(GOAL - position);  % 3D distance to goal
    dist_h    = norm(to_goal_h);
    f_att     = K_ATT * to_goal_h / (dist_h + 1e-6);

    force_h   = f_att + ray_force_h;

    % Local minimum escape (horizontal)
    if norm(force_h) < 0.3
        force_h = force_h + 0.8 * (rand(1,2) - 0.5);
    end

    desired_v_h = force_h / (norm(force_h) + 1e-6) * 1.5;

    %% ── 4. PID CONTROLLER (horizontal) ──
    pos_err_h    = desired_v_h - velocity(1:2);
    integral_err = integral_err + pos_err_h * dt;
    derivative   = (pos_err_h - prev_error) / dt;

    accel_h = Kp * pos_err_h + Ki * integral_err + Kd * derivative;
    accel_h = max(min(accel_h, 3), -3);
    prev_error = pos_err_h;

    %% ── 5. UPDATE TRUE POSITION ───
    % Horizontal: PID-driven
    velocity(1:2) = velocity(1:2) + accel_h * dt;
    velocity(1:2) = max(min(velocity(1:2), 2), -2);
    position(1:2) = position(1:2) + velocity(1:2) * dt;

    % Vertical: buoyancy-driven (separate from horizontal PID)
    position(3) = position(3) + z_vel * dt;
    velocity(3) = z_vel;

    % Keep altitude non-negative (can't go below atmosphere entry point)
    position(3) = max(position(3), 0.1);

    %% ── 6. IMU DEAD RECKONING (3D) ────
    noisy_accel_h = accel_h + IMU_NOISE * randn(1,2);
    noisy_accel_z = z_vel   + IMU_NOISE * 0.5 * randn(); % less z noise
    imu_velocity  = velocity + [noisy_accel_h, noisy_accel_z] * dt;
    imu_position  = imu_position + imu_velocity * dt;

    %% ── 7. OPTICAL FLOW (horizontal velocity estimate) ──
    of_velocity = velocity(1:2) + OF_NOISE * randn(1,2);

    %% ── 8. SENSOR FUSION (complementary filter) ───
    alpha     = 0.85;
    of_pos_h  = fused_pos(1:2) + of_velocity * dt;
    fused_pos(1:2) = alpha * imu_position(1:2) + (1-alpha) * of_pos_h;
    fused_pos(3)   = alpha * imu_position(3)   + (1-alpha) * position(3);

    %% ── 9. STORE RESULTS ───
    pos_history(i,:)   = position;
    imu_history(i,:)   = imu_position   + IMU_DISP;
    fused_history(i,:) = fused_pos      + FUSED_DISP;
    vel_history(i,:)   = velocity;
    error_history(i)   = dist_goal;
    of_history(i,:)    = of_velocity;
    z_history(i)       = position(3);

    %% ── 10. UPDATE LIVE PLOTS ───
    if mod(i, 4) == 0 && isvalid(h2_drone)

        % ── 2D top-down view ──
        set(h2_true,  'XData', pos_history(1:i,1),   'YData', pos_history(1:i,2));
        set(h2_imu,   'XData', imu_history(1:i,1),   'YData', imu_history(1:i,2));
        set(h2_fused, 'XData', fused_history(1:i,1), 'YData', fused_history(1:i,2));
        set(h2_drone, 'XData', position(1), 'YData', position(2));

        % Sensor rays (2D projection)
        for r = 1:RAY_COUNT
            set(h2_rays(r), ...
                'XData', [position(1), ray_endpoints(r,1)], ...
                'YData', [position(2), ray_endpoints(r,2)]);
        end

        % ── 3D perspective view ───
        set(h3_true,  'XData', pos_history(1:i,1),   ...
                      'YData', pos_history(1:i,2),   ...
                      'ZData', pos_history(1:i,3));
        set(h3_imu,   'XData', imu_history(1:i,1),   ...
                      'YData', imu_history(1:i,2),   ...
                      'ZData', imu_history(1:i,3));
        set(h3_fused, 'XData', fused_history(1:i,1), ...
                      'YData', fused_history(1:i,2), ...
                      'ZData', fused_history(1:i,3));
        set(h3_drone, 'XData', position(1), ...
                      'YData', position(2), ...
                      'ZData', position(3));

        % Shadow path on Z=0 plane (shows XY footprint)
        set(h3_shadow, 'XData', pos_history(1:i,1), ...
                       'YData', pos_history(1:i,2), ...
                       'ZData', zeros(i,1));

        % Vertical altitude bar from shadow to drone
        set(h3_alt, 'XData', [position(1), position(1)], ...
                    'YData', [position(2), position(2)], ...
                    'ZData', [0, position(3)]);

        % Update altitude display
        alt_text.String = sprintf('ALT: %.1f m  |  Z_goal: %.1f m', ...
            position(3), GOAL(3));

        drawnow;
        pause(0.04);
    end

    %% ── 11. CHECK GOAL ───
    if dist_goal < GOAL_TOL
        fprintf('Goal reached at t = %.2f s  |  Final altitude: %.2f m\n', ...
            t(i), position(3));
        reached_goal = true;
        break;
    end
end

if ~reached_goal
    fprintf('Simulation ended — goal not reached within %.0f s.\n', T);
end

%% RESULTS ANALYSIS PLOTS %%


steps = min(i, N);

figure('Name', 'Storm Cartographer 3D — Analysis', ...
       'Position', [50 50 1300 850], ...
       'Color', [0.05 0.05 0.08]);

dark = [0.08 0.08 0.12];

%% Plot 1 — 3D trajectory final view
subplot(2,3,1);
hold on; grid on;
set(gca, 'Color', dark, 'XColor','w','YColor','w','ZColor','w');

% Draw obstacles first
for j = 1:size(OBSTACLES,1)
    cx=OBSTACLES(j,1); cy=OBSTACLES(j,2);
    cz=OBSTACLES(j,3); cr=OBSTACLES(j,4);
    surf(cx+cr*sx, cy+cr*sy, cz+cr*sz, ...
        'FaceColor',[0.6 0.3 0.1],'EdgeColor','none','FaceAlpha',0.5);
end

% Plot trajectories and capture handles explicitly
p_true  = plot3(pos_history(1:steps,1), pos_history(1:steps,2), ...
                pos_history(1:steps,3), '-','Color',[0 0.7 1],'LineWidth',2);
p_imu   = plot3(imu_history(1:steps,1), imu_history(1:steps,2), ...
                imu_history(1:steps,3), 'y--','LineWidth',1);
p_fused = plot3(fused_history(1:steps,1), fused_history(1:steps,2), ...
                fused_history(1:steps,3), 'w:','LineWidth',1.2);
p_start = plot3(START(1),START(2),START(3), 'o', ...
                'MarkerSize',10,'MarkerFaceColor','g','MarkerEdgeColor','g');
p_goal  = plot3(GOAL(1),GOAL(2),GOAL(3), 'r*', ...
                'MarkerSize',12,'LineWidth',2);

view(-35, 25);
title('3D Trajectory','Color','w');
xlabel('X (m)','Color','w');
ylabel('Y (m)','Color','w');
zlabel('Z (m)','Color','w');

legend([p_true, p_imu, p_fused, p_start, p_goal], ...
    'True', 'IMU', 'Fused', 'Start', 'Goal', ...
    'TextColor','w', 'Color', dark, ...
    'EdgeColor', [0.3 0.3 0.4]);
%% Plot 2 — Distance to goal over time
subplot(2,3,2);
hold on; grid on;
set(gca,'Color',dark,'XColor','w','YColor','w');
plot(t(1:steps), error_history(1:steps), '-','Color',[0 0.7 1],'LineWidth',1.5);
yline(GOAL_TOL,'r--','LineWidth',1);
title('3D Distance to Goal','Color','w');
xlabel('Time (s)','Color','w'); ylabel('Distance (m)','Color','w');
legend('3D Distance','Goal Threshold','TextColor','w','Color',dark);

%% Plot 3 — Altitude over time (buoyancy behaviour)
subplot(2,3,3);
hold on; grid on;
set(gca,'Color',dark,'XColor','w','YColor','w');
plot(t(1:steps), z_history(1:steps), '-','Color',[0.5 0.8 1],'LineWidth',1.8);
yline(GOAL(3),'r--','LineWidth',1);
yline(START(3),'g--','LineWidth',1);
title('Altitude Over Time (Buoyancy)','Color','w');
xlabel('Time (s)','Color','w'); ylabel('Altitude Z (m)','Color','w');
legend('Drone Altitude','Goal Altitude','Start Altitude', ...
    'TextColor','w','Color',dark);

%% Plot 4 — Horizontal position error vs ground truth
subplot(2,3,4);
hold on; grid on;
set(gca,'Color',dark,'XColor','w','YColor','w');
imu_drift = vecnorm(imu_history(1:steps,:) - pos_history(1:steps,:), 2, 2);
fused_drift = vecnorm(fused_history(1:steps,:) - pos_history(1:steps,:), 2, 2);
plot(t(1:steps), imu_drift,   'y-','LineWidth',1.5);
plot(t(1:steps), fused_drift, 'c-','LineWidth',1.5);
title('3D Position Error vs Ground Truth','Color','w');
xlabel('Time (s)','Color','w'); ylabel('Error (m)','Color','w');
legend('IMU Only','Fused','TextColor','w','Color',dark);

%% Plot 5 — Velocity components over time
subplot(2,3,5);
hold on; grid on;
set(gca,'Color',dark,'XColor','w','YColor','w');
plot(t(1:steps), vel_history(1:steps,1), 'r-','LineWidth',1.5);
plot(t(1:steps), vel_history(1:steps,2), 'b-','LineWidth',1.5);
plot(t(1:steps), vel_history(1:steps,3), '-','Color',[0.5 0.8 1],'LineWidth',1.5);
title('Velocity Components Over Time','Color','w');
xlabel('Time (s)','Color','w'); ylabel('Velocity (m/s)','Color','w');
legend('Vx','Vy','Vz (buoyancy)','TextColor','w','Color',dark);

%% Plot 6 — Summary
subplot(2,3,6);
set(gca,'Color',dark,'XColor','w','YColor','w');
axis off;
final_imu_err   = mean(imu_drift);
final_fused_err = mean(fused_drift);
improvement     = (1 - final_fused_err/final_imu_err) * 100;
final_alt       = position(3);
summary = {
    '-- 3D NAVIGATION SUMMARY --',
    sprintf('Goal reached:        %s',      mat2str(reached_goal)),
    sprintf('Time to goal:        %.1f s',  t(steps)),
    sprintf('Final altitude:      %.2f m',  final_alt),
    sprintf('Goal altitude:       %.2f m',  GOAL(3)),
    sprintf('IMU mean error:      %.3f m',  final_imu_err),
    sprintf('Fused mean error:    %.3f m',  final_fused_err),
    sprintf('Fusion improvement:  %.1f%%',  improvement),
};
for k = 1:length(summary)
    text(0.04, 1 - k*0.10, summary{k}, ...
        'Color','w','FontName','Courier New', ...
        'FontSize',8.5,'Units','normalized');
end
title('Results Summary','Color','w');

sgtitle('Storm Cartographer 3D — Navigation Analysis', ...
        'Color','w','FontSize',13);

fprintf('\n 3D SIMULATION COMPLETE: \n');
fprintf('Goal reached:       %s\n',     mat2str(reached_goal));
fprintf('Time to goal:       %.2f s\n', t(steps));
fprintf('Final altitude:     %.2f m\n', position(3));
fprintf('IMU mean error:     %.4f m\n', final_imu_err);
fprintf('Fused mean error:   %.4f m\n', final_fused_err);
fprintf('Fusion improvement: %.1f%%\n', improvement);

%% RAYCAST SENSOR — 3D
%  Casts rays in horizontal plane (heading-biased).
%  Returns horizontal repulsive force and ray endpoints (XY only).


function [ray_force, ray_endpoints] = raycast_sensor_3d( ...
         position, velocity, obstacles, ...
         ray_count, ray_range, ray_steps, ray_k_rep)

    ray_force     = [0, 0];           % horizontal only
    ray_endpoints = zeros(ray_count, 2);

    if norm(velocity(1:2)) > 0.01
        heading = atan2(velocity(2), velocity(1));
    else
        heading = 0;
    end

    for r = 1:ray_count
        ray_angle = heading + (r-1) * (2*pi / ray_count);
        ray_dir   = [cos(ray_angle), sin(ray_angle)];  % XY direction
        ray_end   = position(1:2) + ray_dir * ray_range;
        hit       = false;

        for step = 1:ray_steps
            frac      = step / ray_steps;
            % Ray travels horizontally at drone's current altitude
            ray_pt_3d = [position(1:2) + ray_dir * ray_range * frac, position(3)];

            for j = 1:size(obstacles, 1)
                obs_centre = obstacles(j, 1:3);
                obs_radius = obstacles(j, 4);
                dist_3d    = norm(ray_pt_3d - obs_centre) - obs_radius;

                if dist_3d <= 0.05
                    hit      = true;
                    hit_dist = ray_range * frac;
                    ray_end  = position(1:2) + ray_dir * ray_range * frac;

                    if hit_dist > 0
                        strength  = ray_k_rep * (1/hit_dist - 1/ray_range) / hit_dist^2;
                        ray_force = ray_force - strength * ray_dir;
                    end
                    break;
                end
            end
            if hit; break; end
        end

        ray_endpoints(r,:) = ray_end;
    end

    if norm(ray_force) > 5
        ray_force = 5 * ray_force / norm(ray_force);
    end
end
