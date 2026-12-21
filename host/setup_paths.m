function [params, paths] = setup_paths()
%SETUP_PATHS Add the host model to the MATLAB path and load the system parameters.
%   [PARAMS, PATHS] = SETUP_PATHS() locates the repository relative to this file,
%   adds host/model and (if it exists) host/reference to the MATLAB search path,
%   returns the standard repository directories in PATHS, and loads the system
%   parameters from host/artifacts/system_parameters.mat.
%
%   Outputs:
%     PARAMS - Parameter struct stored in system_parameters.mat (variable 'params')
%     PATHS  - Struct containing canonical paths for:
%              .root, .host, .model, .reference, .artifacts, .profiles,
%              .results
%
%   Errors if system_parameters.mat is missing.

host_dir = fileparts(mfilename('fullpath'));
repo_root = fileparts(host_dir);

paths.root = repo_root;
paths.host = host_dir;
paths.model = fullfile(host_dir, 'model');
paths.reference = fullfile(host_dir, 'reference');
paths.artifacts = fullfile(host_dir, 'artifacts');
paths.profiles = fullfile(host_dir, 'Data', 'Driving profiles');
paths.results = fullfile(repo_root, 'results');

% Ensure directories are on the MATLAB path
addpath(paths.model);
if isfolder(paths.reference)
    addpath(paths.reference);
end

param_file = fullfile(paths.artifacts, 'system_parameters.mat');
if ~isfile(param_file)
    error('setup_paths:missingParameters', ...
        'System parameters not found: %s', param_file);
end
loaded = load(param_file, 'params');
params = loaded.params;
end
