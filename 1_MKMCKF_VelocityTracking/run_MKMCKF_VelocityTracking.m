function run_MKMCKF_VelocityTracking()
%RUN_MKMCKF_VELOCITYTRACKING Primary entry for 1_MKMCKF_VelocityTracking.
%   Runs three velocity-tracking examples:
%     ex1 - non-Gaussian process noise   (MKMCKF1)
%     ex2 - unknown process disturbance  (MKMCKF2)
%     ex3 - unknown measurement disturbance (MKMCKF3_)
%
%   Usage: open folder 1_MKMCKF_VelocityTracking, then run:
%            run_MKMCKF_VelocityTracking

thisDir = fileparts(mfilename('fullpath'));
addpath(genpath(thisDir));
cd(thisDir);

fprintf('[1_MKMCKF_VelocityTracking] Example 1: non-Gaussian process noise\n');
MKMCKF1();

fprintf('[1_MKMCKF_VelocityTracking] Example 2: unknown process disturbance\n');
MKMCKF2();

fprintf('[1_MKMCKF_VelocityTracking] Example 3: unknown measurement disturbance\n');
MKMCKF3_();

fprintf('[1_MKMCKF_VelocityTracking] Done.\n');
end
