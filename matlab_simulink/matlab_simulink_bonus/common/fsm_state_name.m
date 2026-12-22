function name = fsm_state_name(code)
%FSM_STATE_NAME Map numeric FSM state code (0..8) to control_node.py state string.
names = {
    'WAIT_SENSORS', ...       % 0
    'LANE_FOLLOW', ...        % 1
    'SWITCH_INITIATE', ...    % 2
    'SWITCH_TRANSITION', ...  % 3
    'LANE_SETTLE', ...        % 4
    'FINISH_COAST', ...       % 5
    'FINISHED', ...           % 6
    'SAFE_STOP', ...          % 7
    'EMERGENCY_STOP' ...      % 8
};
idx = round(code) + 1;
if idx >= 1 && idx <= numel(names)
    name = names{idx};
else
    name = sprintf('UNKNOWN(%g)', code);
end
end
