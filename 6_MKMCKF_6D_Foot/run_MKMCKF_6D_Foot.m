function run_MKMCKF__D_Foot()
%RUN_MKMCKF__D_FOOT Primary entry for __MKMCKF__D_Foot.
%   Default demo: square/rectangle loop with optical motion capture
%   (Square_walking_OPC/walking_square).
%
%   Usage: open folder __MKMCKF__D_Foot, then run:
%            run_MKMCKF__D_Foot
%
%   Other demos (call manually if needed):
%     Simulation/smoother_impulsive_measurement.m
%     Square_walking/square_walking_rfoot_lfoot.m
%     Stair_walking/stair_walking_rfoot_lfoot.m
%     Stair_slope_walking/stair_slope_walking_rfoot_lfoot.m
%     Stair_outdoor/stair_walking_pilot_s3_intersection_rfoot_lfoot.m

thisDir = fileparts(mfilename('fullpath'));
addpath(genpath(thisDir));
cd(fullfile(thisDir, 'Square_walking_OPC'));

fprintf('[__MKMCKF__D_Foot] Running Square_walking_OPC/walking_square\n');
walking_square();

fprintf('[__MKMCKF__D_Foot] Done.\n');
end
