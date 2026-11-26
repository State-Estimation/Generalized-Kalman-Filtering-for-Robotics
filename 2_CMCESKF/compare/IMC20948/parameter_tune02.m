function parameter_tune02()
%% Start of script
close all;                          % close all figures
clear;                              % clear all variables
clc;   

addpath('../../algorithm');

IMU=load('IMU02.mat');
IMU.IMU.t=IMU.IMU.t/1000;
ERR=load('error02hz.mat');

%%
len=length(IMU.IMU.t);
for i=1:len
    normG(i)=norm(IMU.IMU.ACC(i,:));
end
%
FS=500;
%% GD 
addpath('../../algorithm/madgwick_algorithm_matlab');      % include quaternion library
addpath('../../algorithm/madgwick_algorithm_matlab/quaternion_library');      % include quaternion library

AHRS = MadgwickAHRS('SamplePeriod', 1/FS, 'Beta', 0.15);
len=length(IMU.IMU.ACC);
time=0:1/FS:1/FS*(len-1);
quat = zeros(length(time), 4);
for t = 1:length(time)
    AHRS.UpdateIMU(IMU.IMU.GYRO(t,:), IMU.IMU.ACC(t,:));	% gyroscope units must be radians
    quat(t, :) = AHRS.Quaternion;
end

% Plot algorithm output as Euler angles
for i=1:length(quat)
Quat(i)=quaternion(quat(i,1),quat(i,2),quat(i,3),quat(i,4));
end
euler=eulerd(Quat,'ZYX','frame');

%% ESKF
ESKF=orientation_estimation_icm(IMU.IMU.ACC,IMU.IMU.GYRO,FS,10,0.3);
%% MCC
MCCESKF=orientation_estimation_mcc_2_icm(IMU.IMU.ACC,IMU.IMU.GYRO,FS,10,0.3,0.2);

figure
plot(IMU.IMU.t,-euler(:,2))
hold on
plot(IMU.IMU.t,-ESKF.elu(:,2))
hold on
plot(IMU.IMU.t,-MCCESKF.elu(:,2))
plot(ERR.error.enc_t,ERR.error.enc_theta)

legend('GD','KF','CMCKF','Enc')



indIMU=find(IMU.IMU.t>ERR.error.enc_t(1)&IMU.IMU.t<ERR.error.enc_t(end));
indEnc=find(ERR.error.enc_t>ERR.error.enc_t(1)&ERR.error.enc_t<=ERR.error.enc_t(end));


%% error
error.t=ERR.error.enc_t(indEnc);
error.gd=-euler(indIMU,2)+1;
error.kf=-ESKF.elu(indIMU,2);
error.cmc=-MCCESKF.elu(indIMU,2)-0.2;
error.enc=ERR.error.enc_theta(indEnc);

error.gde=error.gd-error.enc;
error.kfe=error.kf-error.enc;
error.cmce=error.cmc-error.enc;

error.gdrms=rms(error.gde);
error.kfrms=rms(error.kfe);
error.cmcrms=rms(error.cmce);

error.gdmax=max(abs(error.gde));
error.kfmax=max(abs(error.kfe));
error.cmcmax=max(abs(error.cmce));

figure
plot(error.t,error.gde,error.t,error.kfe,error.t,error.cmce)
legend('GD E','KF E','CMCKF E')



save CMCError02.mat error

end