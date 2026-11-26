function run_IEKF_MKC_Quadruped()
%RUN_IEKF_MKC_QUADRUPED Primary entry for 9_IEKF_MKC_Quadruped.
%   Default demo: Go2 real-robot magnetometer IEKF.
%   Edit data_folder inside go2real/run_iekf_with_mag.m if needed.
%
%   Usage: open folder 9_IEKF_MKC_Quadruped, then run:
%            run_IEKF_MKC_Quadruped
%
%   Other entries (call manually if needed):
%     alingo_simulation/run_iekf_mkc_no_mag.m
%     alingo_simulation/run_iekf_mkc_with_mag.m
%     alingo_real/01_no_mag_IEKF/run_IEKF_IMU_Leg_NoMag.m
%     alingo_real/02_Xsens_mag_IEKF/run_IEKF_IMU_Leg_XsensMag.m
%     go2real/run_iekf_with_mag.m

thisDir = fileparts(mfilename('fullpath'));
addpath(genpath(thisDir));
cd(fullfile(thisDir, 'go2real'));

fprintf('[9_IEKF_MKC_Quadruped] Running go2real/run_iekf_with_mag\n');
fprintf('  Tip: set data_folder in run_iekf_with_mag.m to a valid segment path.\n');
run('run_iekf_with_mag.m');

fprintf('[9_IEKF_MKC_Quadruped] Done.\n');
end
