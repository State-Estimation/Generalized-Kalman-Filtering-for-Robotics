function run_MKMCKF_OE_mag()
%RUN_MKMCKF_OE_MAG Gait AHRS comparison with significant magnetic disturbance.
%   Companion entry of run_MKMCKF_OE for __MKMCKF_OE.

thisDir = fileparts(mfilename('fullpath'));
addpath(genpath(thisDir));
cd(thisDir);

fprintf('[__MKMCKF_OE] Running AHRS_compare_rot2_mag (with mag disturbance)\n');
AHRS_compare_rot2_mag();

fprintf('[__MKMCKF_OE] Done.\n');
end
