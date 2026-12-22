function cache_dir = configure_simulink_cache()
%CONFIGURE_SIMULINK_CACHE Keep Simulink slprj/slxc files inside matlab_simulink_bonus.
%   Prevents build artifacts from being created inside the original repository.

common_dir = fileparts(mfilename('fullpath'));
bonus_dir  = fileparts(common_dir);
cache_dir  = fullfile(bonus_dir, 'build_cache');
if ~isfolder(cache_dir)
    mkdir(cache_dir);
end

cfg = Simulink.fileGenControl('getConfig');
if ~strcmpi(cfg.CacheFolder, cache_dir) || ~strcmpi(cfg.CodeGenFolder, cache_dir)
    Simulink.fileGenControl('set', ...
        'CacheFolder', cache_dir, ...
        'CodeGenFolder', cache_dir, ...
        'createDir', true);
end
end
