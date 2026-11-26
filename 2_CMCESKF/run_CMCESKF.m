function run_CMCESKF()
%RUN_CMCESKF Primary entry for 2_CMCESKF.
%   Default demo: dynamic impact orientation comparison
%   (GD / ESKF / MCKF / CMC-ESKF vs encoder).
%
%   Usage: open folder 2_CMCESKF, then run:
%            run_CMCESKF
%
%   Other demos (call manually if needed):
%     compare/linear_motion.m
%     compare/imp_ext_sim.m
%     compare/IMC20948/parameter_tune08.m  (and related gait scripts)

thisDir = fileparts(mfilename('fullpath'));
addpath(genpath(thisDir));
cd(fullfile(thisDir, 'compare'));

fprintf('[2_CMCESKF] Running impact experiment: rotation_with_imp\n');
rotation_with_imp();

fprintf('[2_CMCESKF] Done.\n');
end
