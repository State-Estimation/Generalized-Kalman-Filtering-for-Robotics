function run_GMKMCKF_Gaussian()
%RUN_GMKMCKF_GAUSSIAN Gaussian-noise DOB comparison for __GMKMCKF.
%   Prerequisite: run DOB scripts in Disturbance_G_control/ once if
%   *_error.mat files are missing.

thisDir = fileparts(mfilename('fullpath'));
addpath(genpath(thisDir));
cd(fullfile(thisDir, 'Disturbance_G_control'));

fprintf('[__GMKMCKF] Running Disturbance_G_control/comparison\n');
comparison;

fprintf('[__GMKMCKF] Done.\n');
end
