function register_param_buses(robot, track, plant, sensor, ctrl, pid, scen)
%REGISTER_PARAM_BUSES Create Simulink.Bus types for parameter structs in base.
%   Allows MATLAB Function blocks to accept typed tunable/non-tunable struct
%   parameters cleanly under Simulink R2024b code generation.

pairs = {
    'RobotParamsBus',  robot;
    'TrackParamsBus',  track;
    'PlantParamsBus',  plant;
    'SensorParamsBus', sensor;
    'CtrlParamsBus',   ctrl;
    'PidParamsBus',    pid;
    'ScenParamsBus',   scen;
};

for i = 1:size(pairs, 1)
    bus_name = pairs{i, 1};
    s = pairs{i, 2};
    if isempty(s) || ~isstruct(s)
        continue;
    end
    bus = struct_to_bus(s, ['Parameter bus for ' bus_name]);
    assignin('base', bus_name, bus);
end
end

function bus = struct_to_bus(s, desc)
bus = Simulink.Bus;
bus.Description = desc;
fnames = fieldnames(s);
n = numel(fnames);
elems(n) = Simulink.BusElement;
for i = 1:n
    fn = fnames{i};
    val = s.(fn);
    e = Simulink.BusElement;
    e.Name = fn;
    sz = size(val);
    if isscalar(val)
        e.Dimensions = 1;
    else
        e.Dimensions = sz;
    end
    if islogical(val)
        e.DataType = 'boolean';
    elseif isnumeric(val)
        e.DataType = class(val);
    else
        error('Parameter field "%s" must be numeric or logical (got %s).', fn, class(val));
    end
    e.Complexity = 'real';
    e.SampleTime = -1;
    e.SamplingMode = 'Sample based';
    elems(i) = e;
end
bus.Elements = elems;
end
