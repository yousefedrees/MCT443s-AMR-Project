function rt_chart = set_mlfn_script(blk_path, script_text, param_specs, io_types, sample_time_str)
%SET_MLFN_SCRIPT Configure a Simulink MATLAB Function block programmatically.
%   Note: MATLAB Function blocks use the Stateflow.EMChart API internally for
%   programmatic authoring in Simulink, but they do NOT require a Stateflow
%   license to open, simulate, or edit (unlike Stateflow Chart blocks).
%
%   Inputs:
%       blk_path        : full block path (e.g. 'task1_lane_follow/Sub/Fn')
%       script_text     : MATLAB function source code (char)
%       param_specs     : cell array Nx2 or Nx3: {name, dataType [, tunable]}
%       io_types        : cell array Mx2: {name, dataType} (optional)
%       sample_time_str : char (e.g. '1/50') or '' for inherited

if nargin < 3, param_specs = {}; end
if nargin < 4, io_types = {}; end
if nargin < 5, sample_time_str = ''; end

rt = sfroot;
rt_chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_path);
if isempty(rt_chart)
    error('Could not find Stateflow.EMChart at "%s".', blk_path);
end
rt_chart.Script = script_text;
rt_chart.SupportVariableSizing = false;

if ~isempty(sample_time_str)
    rt_chart.ChartUpdate = 'DISCRETE';
    rt_chart.SampleTime = sample_time_str;
else
    rt_chart.ChartUpdate = 'INHERITED';
end

% Configure Parameter-scope arguments
for i = 1:size(param_specs, 1)
    pname = param_specs{i, 1};
    ptype = param_specs{i, 2};
    tunable = true;
    if size(param_specs, 2) >= 3
        tunable = logical(param_specs{i, 3});
    end
    d = rt_chart.find('-isa', 'Stateflow.Data', 'Name', pname);
    if isempty(d)
        error('Parameter "%s" not found in function header of "%s".', pname, blk_path);
    end
    d.Scope = 'Parameter';
    d.Tunable = tunable;
    if ~isempty(ptype)
        d.DataType = ptype;
    end
end

% Configure Input/Output data types (e.g. Bus types)
for i = 1:size(io_types, 1)
    ioname = io_types{i, 1};
    iotype = io_types{i, 2};
    d = rt_chart.find('-isa', 'Stateflow.Data', 'Name', ioname);
    if isempty(d)
        error('I/O "%s" not found in function header of "%s".', ioname, blk_path);
    end
    d.DataType = iotype;
end
end
