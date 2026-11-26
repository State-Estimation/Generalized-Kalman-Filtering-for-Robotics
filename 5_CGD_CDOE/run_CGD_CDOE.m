%RUN_CGD_CDOE Primary entry for __CGD_CDOE.
%   Experiment-_ comparison: ESKF / MKMCKF-OE / GD / CGD / DOE / CDOE.
%   Requires gait_0.__magd.mat in this folder (or adjust load path).
%
%   Usage: open folder __CGD_CDOE, then run:
%            run_CGD_CDOE

thisDir = fileparts(mfilename('fullpath'));
addpath(genpath(thisDir));
cd(thisDir);

fprintf('[__CGD_CDOE] Running exp___comparison\n');
run('exp___comparison.m');

fprintf('[__CGD_CDOE] Done.\n');
