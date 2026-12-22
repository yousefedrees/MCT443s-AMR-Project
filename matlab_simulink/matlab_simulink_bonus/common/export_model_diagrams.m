function export_model_diagrams()
%EXPORT_MODEL_DIAGRAMS Save crisp PNG screenshots of both Simulink models.
%   Saves into matlab_simulink_bonus/figures/simulink_diagrams/ for use in the
%   project technical report and viva slides.

common_dir = fileparts(mfilename('fullpath'));
bonus_dir  = fileparts(common_dir);
out_dir    = fullfile(bonus_dir, 'figures', 'simulink_diagrams');
if ~isfolder(out_dir), mkdir(out_dir); end

t1_path = fullfile(bonus_dir, 'task1_lane_follow', 'task1_lane_follow.slx');
t2_path = fullfile(bonus_dir, 'task2_obstacle_avoidance', 'task2_avoidance.slx');

configure_simulink_cache();
load_system(t1_path);
load_system(t2_path);

targets = {
    'task1_lane_follow',                                  'task1_top_level.png';
    'task1_lane_follow/Task1_Safety_and_Controller',      'task1_controller_subsystem.png';
    'task1_lane_follow/AMR_4WD_Plant',                    'amr_4wd_plant_subsystem.png';
    'task2_avoidance',                                    'task2_top_level.png';
    'task2_avoidance/Task2_Supervisory_FSM_and_Controller','task2_controller_subsystem.png';
    'task2_avoidance/Virtual_ToF_and_ObstacleFilter',     'task2_tof_filter_subsystem.png';
};

for i = 1:size(targets, 1)
    sys = targets{i, 1};
    fp  = fullfile(out_dir, targets{i, 2});
    try
        set_param(sys, 'PaperOrientation', 'landscape');
        print(['-s' sys], '-dpng', '-r200', fp);
        fprintf('Exported %s\n', fp);
    catch ME
        warning('Could not export %s: %s', sys, ME.message);
    end
end
end
