%% ROS 2 Toolbox Adapter Template (OFFLINE REFERENCE — NOT TESTED LIVE)
% =========================================================================
% This template shows how to connect MATLAB/Simulink (with ROS Toolbox) to
% the live MCT443s AMR ROS 2 Jazzy stack (either Gazebo Harmonic on Ubuntu
% or the physical Raspberry Pi 4 over DDS).
%
% STATUS: PROPOSED / DOCUMENTED TEMPLATE ONLY.
%   Direct ROS 2 communication could NOT be tested on the Windows build host
%   because ROS 2 Jazzy and compiled amr_interfaces are not installed there.
%
% IMPORTANT CAMERA RULE:
%   Do NOT subscribe to /camera/image_raw in the controller model or create
%   a second camera/OpenCV driver. Reuse the existing lane_node and
%   obstacle_node outputs below.
%
% Prerequisites (on a machine with ROS 2 + MATLAB ROS Toolbox):
%   1. Register custom messages from the existing repo (relative path):
%        bonus_dir = fileparts(fileparts(mfilename('fullpath')));
%        repo_root = fileparts(bonus_dir);
%        ros2genmsg(fullfile(repo_root, 'ros2_ws', 'src', 'amr_interfaces'));
%      (Requires Python 3.x + CMake + C++ compiler supported by your MATLAB
%      release; restart MATLAB and verify with `ros2 msg list | grep amr`.)
%   2. Set matching ROS_DOMAIN_ID and stop the Python `control_node` before
%      publishing on /cmd_vel (control_node enforces single-publisher safety!).
%   3. Verify DDS discovery with `ros2 topic list`.
%
% Frozen Topic <-> Simulink Bus Mapping:
%   Topic                         ROS 2 Type                         Rate   Simulink Bus
%   /perception/lane_state        amr_interfaces/LaneState           30 Hz  LaneStateBus
%   /perception/obstacle_state    amr_interfaces/ObstacleState       25 Hz  ObstacleStateBus
%   /odometry/filtered            nav_msgs/Odometry                  50 Hz  Odometry2DBus
%   /wheel/odom_raw               nav_msgs/Odometry (liveness only)  50 Hz  raw_odom_ok
%   /imu/data_raw                 sensor_msgs/Imu (liveness only)    50 Hz  raw_imu_ok
%   /cmd_vel                      geometry_msgs/Twist (OUT)          50 Hz  CmdVelBus
%   /task/active_lane             std_msgs/Int8 (OUT)                20 Hz  active_lane
%   /control/state                std_msgs/String (OUT, optional)    50 Hz  fsm_state
% =========================================================================

function ros2_adapter_template()
if ~license('test', 'ROS_Toolbox')
    error('ROS Toolbox license is required to use this template.');
end

fprintf('=== MCT443s AMR ROS 2 Adapter Template ===\n');
fprintf('Inspecting ROS Toolbox availability (MATLAB %s)...\n', version('-release'));

% Example command sequence (guarded so running this file does not fail
% when custom messages or a live ROS 2 network are absent):
run_live = false;
if ~run_live
    fprintf('run_live = false (offline mode). Edit run_live = true only on a\n');
    fprintf('host with ROS 2 Jazzy + compiled amr_interfaces + stopped control_node.\n');
    return;
end

% --- Step 1: Create ROS 2 node ---
setenv('ROS_DOMAIN_ID', '0');
node = ros2node('/simulink_control_adapter');

% --- Step 2: Subscribers (reuse existing perception & EKF nodes) ---
sub_lane = ros2subscriber(node, '/perception/lane_state', 'amr_interfaces/LaneState', ...
    'Reliability', 'reliable', 'Depth', 10);
sub_obs  = ros2subscriber(node, '/perception/obstacle_state', 'amr_interfaces/ObstacleState', ...
    'Reliability', 'reliable', 'Depth', 10);
sub_odom = ros2subscriber(node, '/odometry/filtered', 'nav_msgs/Odometry', ...
    'Reliability', 'reliable', 'Depth', 10);

% --- Step 3: Publishers (ONLY while Python control_node is NOT running!) ---
[pub_cmd, cmd_msg]   = ros2publisher(node, '/cmd_vel', 'geometry_msgs/Twist');
[pub_lane, lane_msg] = ros2publisher(node, '/task/active_lane', 'std_msgs/Int8');

% --- Step 4: Example unpacking (replace with ROS 2 Subscribe/Publish blocks
%     in a wrapper Simulink model feeding Task1_Safety_and_Controller or
%     Task2_Supervisory_FSM_and_Controller) ---
lane_in = receive(sub_lane, 2.0);
obs_in  = receive(sub_obs, 2.0);
odom_in = receive(sub_odom, 2.0);

q = odom_in.pose.pose.orientation;
yaw = atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y^2 + q.z^2));
fprintf('Lane: e_y=%.4f m, e_psi=%.4f rad, conf=%.2f | Obs: det=%d, d=%.2f m | Yaw=%.3f rad\n', ...
    lane_in.e_y, lane_in.e_psi, lane_in.confidence, obs_in.detected, obs_in.dist_m, yaw);

% Safe zero command on exit
cmd_msg.linear.x = 0.0;
cmd_msg.angular.z = 0.0;
send(pub_cmd, cmd_msg);

lane_msg.data = int8(1);
send(pub_lane, lane_msg);
end
