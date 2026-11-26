function run_ImprovedEKF_DOB()
%RUN_IMPROVEDEKF_DOB Primary entry for 8_ImprovedEKF_DOB.
%   Default demo: exoskeleton DOB post-analysis
%   (EKF / MKCEKF / IMMEKF vs RDOB).
%
%   Usage: open folder 8_ImprovedEKF_DOB, then run:
%            run_ImprovedEKF_DOB
%
%   Other demos (call manually if needed):
%     Demo_Code_1DOF_Manipulator/performance_comparsion.m
%     Demo_Code_Tracking/Performance_comparison.m
%     Demo_Code_1DOF_Torsion/performance_comparison_1DOF_torsion.m

thisDir = fileparts(mfilename('fullpath'));
addpath(genpath(thisDir));
cd(fullfile(thisDir, 'Demo_Code_Exoskeleton'));

fprintf('[8_ImprovedEKF_DOB] Running Demo_Code_Exoskeleton/dob_comparisons_01hz\n');
dob_comparisons_01hz();

fprintf('[8_ImprovedEKF_DOB] Done.\n');
end
