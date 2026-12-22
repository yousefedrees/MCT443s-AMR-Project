function buses = define_ros2_buses(assign_base)
%DEFINE_ROS2_BUSES Define Simulink.Bus objects matching the ROS 2 topic contract.
%   Mirrors the frozen MCT443s AMR interfaces (using double precision inside
%   Simulink for numerical cleanliness):
%     - LaneStateBus     <-> /perception/lane_state     (amr_interfaces/msg/LaneState)
%     - ObstacleStateBus <-> /perception/obstacle_state (amr_interfaces/msg/ObstacleState)
%     - Odometry2DBus    <-> /odometry/filtered         (nav_msgs/msg/Odometry + liveness flags)
%     - CmdVelBus        <-> /cmd_vel                   (geometry_msgs/msg/Twist)
%
%   Usage:
%       buses = define_ros2_buses()      % creates & assigns in base workspace
%       buses = define_ros2_buses(false) % returns struct without assigning

if nargin < 1
    assign_base = true;
end

% 1. LaneStateBus (/perception/lane_state @ 30 Hz)
% REP-103: e_y > 0 lane center is LEFT of robot; e_psi > 0 lane points LEFT.
LaneStateBus = make_bus('Mirrors amr_interfaces/msg/LaneState (+ stamp_s)', {
    'e_y',        1, 'double', 'm',   'Lateral offset of active lane center (+ = left)';
    'e_psi',      1, 'double', 'rad', 'Heading of active lane relative to robot (+ = left)';
    'confidence', 1, 'double', '1',   'Detection confidence in [0, 1]';
    'stamp_s',    1, 'double', 's',   'Message arrival/sample timestamp';
});

% 2. ObstacleStateBus (/perception/obstacle_state @ 25 Hz)
ObstacleStateBus = make_bus('Mirrors amr_interfaces/msg/ObstacleState (+ stamp_s)', {
    'detected',   1, 'boolean', '1', 'Hysteresis-latched obstacle detection flag';
    'dist_m',     1, 'double',  'm', 'Median/spike-filtered obstacle distance';
    'raw_m',      1, 'double',  'm', 'Latest raw ToF range reading';
    'stamp_s',    1, 'double',  's', 'Message arrival/sample timestamp';
});

% 3. Odometry2DBus (/odometry/filtered @ 50 Hz + independent raw-stream flags)
Odometry2DBus = make_bus('Mirrors 2D nav_msgs/msg/Odometry + raw sensor liveness', {
    'x',          1, 'double',  'm',       'Estimated X position in odom frame';
    'y',          1, 'double',  'm',       'Estimated Y position in odom frame';
    'yaw',        1, 'double',  'rad',     'Estimated CCW heading yaw in odom frame';
    'vx',         1, 'double',  'm/s',     'Estimated forward linear velocity';
    'wz',         1, 'double',  'rad/s',   'Estimated yaw rate (+ = CCW)';
    'vx_cov',     1, 'double',  'm^2/s^2', 'twist.covariance[0]';
    'wz_cov',     1, 'double',  'rad^2/s^2','twist.covariance[35]';
    'stamp_s',    1, 'double',  's',       'EKF odometry timestamp';
    'raw_odom_ok',1, 'boolean', '1',       'Independent /wheel/odom_raw freshness/validity';
    'raw_imu_ok', 1, 'boolean', '1',       'Independent /imu/data_raw freshness/validity';
});

% 4. CmdVelBus (/cmd_vel @ 50 Hz)
CmdVelBus = make_bus('Mirrors geometry_msgs/msg/Twist (planar)', {
    'linear_x',   1, 'double', 'm/s',   'Commanded forward linear velocity';
    'angular_z',  1, 'double', 'rad/s', 'Commanded CCW angular velocity';
});

buses = struct( ...
    'LaneStateBus', LaneStateBus, ...
    'ObstacleStateBus', ObstacleStateBus, ...
    'Odometry2DBus', Odometry2DBus, ...
    'CmdVelBus', CmdVelBus);

if assign_base
    names = fieldnames(buses);
    for i = 1:numel(names)
        assignin('base', names{i}, buses.(names{i}));
    end
end
end

function bus = make_bus(desc, spec)
bus = Simulink.Bus;
bus.Description = desc;
n = size(spec, 1);
elems(n) = Simulink.BusElement;
for i = 1:n
    e = Simulink.BusElement;
    e.Name = spec{i, 1};
    e.Dimensions = spec{i, 2};
    e.DataType = spec{i, 3};
    e.Complexity = 'real';
    e.SampleTime = -1;
    e.SamplingMode = 'Sample based';
    e.Unit = spec{i, 4};
    e.Description = spec{i, 5};
    elems(i) = e;
end
bus.Elements = elems;
end
