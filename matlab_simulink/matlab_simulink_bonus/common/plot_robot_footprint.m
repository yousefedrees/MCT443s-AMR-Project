function h = plot_robot_footprint(ax, x, y, yaw, length_m, width_m, color, alpha_val)
%PLOT_ROBOT_FOOTPRINT Draw oriented rectangular robot outline on axes ax.
if nargin < 7, color = [0.1 0.45 0.85]; end
if nargin < 8, alpha_val = 0.20; end
hl = 0.5 * length_m;
hw = 0.5 * width_m;
local = [hl, hw; hl, -hw; -hl, -hw; -hl, hw; hl, hw];
c = cos(yaw); s = sin(yaw);
wx = x + local(:, 1) * c - local(:, 2) * s;
wy = y + local(:, 1) * s + local(:, 2) * c;
h = patch(ax, wx, wy, color, 'FaceAlpha', alpha_val, 'EdgeColor', color, 'LineWidth', 1.1);
end
