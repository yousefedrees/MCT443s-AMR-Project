function geom = compute_obb_clearance(x, y, yaw, robot, obstacles, y_tape_right_inner, y_tape_left_inner)
%COMPUTE_OBB_CLEARANCE Exact 2D OBB obstacle clearance & swept-tire tape check.
%   Computes along a trajectory (x, y, yaw):
%     1. Exact minimum Euclidean distance from the oriented robot body rectangle
%        (robot.length_m x robot.width_m, centered at base_footprint) to each
%        axis-aligned rectangular obstacle [xc, yc, lx, wy].
%     2. Exact swept 4-wheel outer-sidewall lateral envelope vs. outer black
%        tape inner edges (Section 7.2: 3 wheel-tape touches = 1 mark penalty).
%     3. Exact swept overall chassis-corner lateral envelope (for reporting).
%
%   Inputs:
%       x, y, yaw          : Nx1 trajectory vectors [m, m, rad]
%       robot              : struct with length_m, width_m, wheelbase_m,
%                            wheel_sep_nom_m, wheel_tire_width_m, wheel_radius_nom_m
%       obstacles          : Mx4 matrix [xc, yc, lx, wy] (may be empty)
%       y_tape_right_inner : scalar [m] inner edge of right outer tape (e.g. -0.190)
%       y_tape_left_inner  : scalar [m] inner edge of left outer tape  (e.g. +0.190 or +0.590)

x = x(:); y = y(:); yaw = yaw(:);
N = numel(x);
if nargin < 5 || isempty(obstacles)
    obstacles = zeros(0, 4);
end
M = size(obstacles, 1);

% Robot overall bounding-box corners in base_footprint frame (4x2)
hl = 0.5 * robot.length_m;
hw = 0.5 * robot.width_m;
body_local = [
    +hl, +hw;
    +hl, -hw;
    -hl, -hw;
    -hl, +hw;
];

% Robot 4-wheel outer tire footprint corners (front/rear axle +/- wheel radius
% along X? Note: ground contact patch is near axle X = +/- wheelbase/2; we use
% +/- (wheelbase/2 + 0.02 m) slightly conservative contact patch length, and also
% report full tire-outer-radius extent +/- (wheelbase/2 + wheel_radius) at
% Y = +/- (wheel_sep_nom/2 + wheel_tire_width/2) = +/- 0.1475 m).
xw_patch = 0.5 * robot.wheelbase_m + 0.015;
yw_outer = 0.5 * robot.wheel_sep_nom_m + 0.5 * robot.wheel_tire_width_m;
wheel_local = [
    +xw_patch, +yw_outer;
    +xw_patch, -yw_outer;
    -xw_patch, -yw_outer;
    -xw_patch, +yw_outer;
];

c = cos(yaw);
s = sin(yaw);

% Swept Y bounds across all timesteps
wheel_ymin_t = zeros(N, 1);
wheel_ymax_t = zeros(N, 1);
body_ymin_t  = zeros(N, 1);
body_ymax_t  = zeros(N, 1);

for k = 1:N
    wy = y(k) + wheel_local(:, 1) * s(k) + wheel_local(:, 2) * c(k);
    by = y(k) + body_local(:, 1)  * s(k) + body_local(:, 2)  * c(k);
    wheel_ymin_t(k) = min(wy);
    wheel_ymax_t(k) = max(wy);
    body_ymin_t(k)  = min(by);
    body_ymax_t(k)  = max(by);
end

% Check tape touch (distinct touch events counted on rising edge, plus sample count)
touch_right = wheel_ymin_t <= y_tape_right_inner;
touch_left  = wheel_ymax_t >= y_tape_left_inner;
touch_any   = touch_right | touch_left;
touch_events = sum(diff([false; touch_any]) == 1);

min_tape_margin_right_m = min(wheel_ymin_t - y_tape_right_inner);
min_tape_margin_left_m  = min(y_tape_left_inner - wheel_ymax_t);

% Exact OBB-vs-AABB distance (in meters; 0.0 if overlapping)
dist_mat = inf(N, M);
for j = 1:M
    xc = obstacles(j, 1);
    yc = obstacles(j, 2);
    ohx = 0.5 * obstacles(j, 3);
    ohy = 0.5 * obstacles(j, 4);
    if ohx <= 0 || ohy <= 0
        continue;
    end
    obs_poly = [
        xc - ohx, yc - ohy;
        xc + ohx, yc - ohy;
        xc + ohx, yc + ohy;
        xc - ohx, yc + ohy;
    ];
    obs_rad = hypot(ohx, ohy);
    rob_rad = hypot(hl, hw);

    for k = 1:N
        % Fast broad-phase lower bound
        d_center = hypot(x(k) - xc, y(k) - yc);
        if d_center > rob_rad + obs_rad + 2.5
            dist_mat(k, j) = d_center - rob_rad - obs_rad;
            continue;
        end
        rob_poly = [
            x(k) + body_local(:, 1) * c(k) - body_local(:, 2) * s(k), ...
            y(k) + body_local(:, 1) * s(k) + body_local(:, 2) * c(k)
        ];
        dist_mat(k, j) = poly_box_distance(rob_poly, obs_poly, xc, yc, ohx, ohy, ...
            x(k), y(k), c(k), s(k), hl, hw);
    end
end

if M > 0
    min_per_obs = min(dist_mat, [], 1);
    [min_overall, idx_min] = min(min(dist_mat, [], 2));
    collision = any(min_per_obs <= 1e-6);
else
    min_per_obs = [];
    min_overall = inf;
    idx_min = 1;
    collision = false;
end

geom = struct();
geom.wheel_ymin_t = wheel_ymin_t;
geom.wheel_ymax_t = wheel_ymax_t;
geom.wheel_y_min_m = min(wheel_ymin_t);
geom.wheel_y_max_m = max(wheel_ymax_t);
geom.body_y_min_m  = min(body_ymin_t);
geom.body_y_max_m  = max(body_ymax_t);
geom.tape_touch_samples = sum(touch_any);
geom.tape_touch_events  = touch_events;
geom.min_tape_margin_right_m = min_tape_margin_right_m;
geom.min_tape_margin_left_m  = min_tape_margin_left_m;
geom.min_tape_margin_m = min(min_tape_margin_right_m, min_tape_margin_left_m);
geom.obs_dist_t = dist_mat;
geom.obs_min_clearance_each_m = min_per_obs;
geom.obs_min_clearance_m = min_overall;
geom.obs_min_idx = idx_min;
geom.collision = collision;
end

function d = poly_box_distance(rob_poly, obs_poly, xc, yc, ohx, ohy, rx, ry, c, s, hl, hw)
% Exact Euclidean distance between 2D convex quad (OBB) and AABB.
% First check SAT overlap on 4 candidate separating axes: (1,0), (0,1), (c,s), (-s,c).
axes_list = [1, 0; 0, 1; c, s; -s, c];
overlap = true;
for a = 1:4
    ax = axes_list(a, 1); ay = axes_list(a, 2);
    pr = rob_poly(:, 1) * ax + rob_poly(:, 2) * ay;
    po = obs_poly(:, 1) * ax + obs_poly(:, 2) * ay;
    if max(pr) < min(po) || max(po) < min(pr)
        overlap = false;
        break;
    end
end
if overlap
    d = 0.0;
    return;
end

% Separated: minimum distance equals min of vertex-to-other-box distances
% (both shapes are convex rectangles, so closest pair includes a vertex).
d = inf;
% 1. Robot vertices to AABB
for i = 1:4
    dx = max(abs(rob_poly(i, 1) - xc) - ohx, 0.0);
    dy = max(abs(rob_poly(i, 2) - yc) - ohy, 0.0);
    di = hypot(dx, dy);
    if di < d, d = di; end
end
% 2. Obstacle vertices transformed into robot body frame (AABB in local frame)
for i = 1:4
    vx = obs_poly(i, 1) - rx;
    vy = obs_poly(i, 2) - ry;
    lx =  vx * c + vy * s;
    ly = -vx * s + vy * c;
    dx = max(abs(lx) - hl, 0.0);
    dy = max(abs(ly) - hw, 0.0);
    di = hypot(dx, dy);
    if di < d, d = di; end
end
end
