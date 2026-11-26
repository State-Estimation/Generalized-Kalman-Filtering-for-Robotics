function run_BiasVariance_Tradeoff()
%RUN_BIASVARIANCE_TRADEOFF Primary entry for __BiasVariance_Tradeoff.
%   Default demo: vehicle-tracking performance comparison
%   (SISE / KF-DOB / MKCKF-DOB / IMMKF-DOB).
%
%   Usage: open folder __BiasVariance_Tradeoff, then run:
%            run_BiasVariance_Tradeoff

thisDir = fileparts(mfilename('fullpath'));
addpath(genpath(thisDir));
cd(fullfile(thisDir, 'Demo_Code_Tracking'));

fprintf('[__BiasVariance_Tradeoff] Running Demo_Code_Tracking/Performance_comparison\n');
Performance_comparison();

fprintf('[__BiasVariance_Tradeoff] Done.\n');
end
