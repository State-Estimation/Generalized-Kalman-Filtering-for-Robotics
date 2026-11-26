function run_GMKMCKF()
%RUN_GMKMCKF Primary entry for __GMKMCKF.
%   Default demo: Laplace-noise disturbance-observer comparison plot.
%   Prerequisite: run DOB scripts in Laplace_Dis_control/ once if
%   *_error.mat files are missing (KF_DOB, ESO_DOB, MCKF_DOB,
%   MKKF_DOB, MKKF_DOB1, PF_DOB).
%
%   Usage: open folder __GMKMCKF, then run:
%            run_GMKMCKF
%
%   Gaussian-noise variant:
%            run_GMKMCKF_Gaussian

thisDir = fileparts(mfilename('fullpath'));
addpath(genpath(thisDir));
cd(fullfile(thisDir, 'Laplace_Dis_control'));

fprintf('[__GMKMCKF] Running Laplace_Dis_control/comparison\n');
comparison;

fprintf('[__GMKMCKF] Done.\n');
end
