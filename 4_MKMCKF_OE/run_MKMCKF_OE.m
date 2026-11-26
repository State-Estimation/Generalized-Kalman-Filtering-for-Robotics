function run_MKMCKF_OE()
%RUN_MKMCKF_OE Primary entry for __MKMCKF_OE.
%   Default demo: gait AHRS comparison with weak/no magnetic disturbance
%   (GD / ESKF / MKMCKF-OE).
%
%   Usage: open folder __MKMCKF_OE, then run:
%            run_MKMCKF_OE
%
%   Magnetic-disturbance variant:
%            run_MKMCKF_OE_mag

thisDir = fileparts(mfilename('fullpath'));
addpath(genpath(thisDir));
cd(thisDir);

fprintf('[__MKMCKF_OE] Running AHRS_compare_rot2 (weak/no mag)\n');
AHRS_compare_rot2();

fprintf('[__MKMCKF_OE] Done.\n');
end
