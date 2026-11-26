function parameter_tune005()
%% Start of script
close all;                          % close all figures
clear;                              % clear all variables
clc;   

addpath('../../algorithm');

IMU005=load('IMU005.mat');
IMU005.IMU.t=IMU005.IMU.t/1000;

error005=load('error005hz.mat');
%%
len=length(IMU005.IMU.t);
for i=1:len
    normG05(i)=norm(IMU005.IMU.ACC(i,:));
end


%% 0.05
FS=500;


%% GD 
addpath('../../algorithm/madgwick_algorithm_matlab');      % include quaternion library
addpath('../../algorithm/madgwick_algorithm_matlab/quaternion_library');      % include quaternion library

AHRS = MadgwickAHRS('SamplePeriod', 1/FS, 'Beta', 0.12);
len=length(IMU005.IMU.ACC);
time=0:1/FS:1/FS*(len-1);
quat = zeros(length(time), 4);
for t = 1:length(time)
    AHRS.UpdateIMU(IMU005.IMU.GYRO(t,:), IMU005.IMU.ACC(t,:));	% gyroscope units must be radians
    quat(t, :) = AHRS.Quaternion;
end

% Plot algorithm output as Euler angles
for i=1:length(quat)
Quat(i)=quaternion(quat(i,1),quat(i,2),quat(i,3),quat(i,4));
end
euler=eulerd(Quat,'ZYX','frame');

%% ESKF
ESKF=orientation_estimation_icm(IMU005.IMU.ACC,IMU005.IMU.GYRO,FS,20,0.3);
%% MCC
MCCESKF=orientation_estimation_mcc_2_icm(IMU005.IMU.ACC,IMU005.IMU.GYRO,FS,20,0.3,0.5);

figure
plot(IMU005.IMU.t,-euler(:,2))
hold on
plot(IMU005.IMU.t,-ESKF.elu(:,2))
hold on
plot(IMU005.IMU.t,-MCCESKF.elu(:,2))
plot(error005.error.enc_t,error005.error.enc_theta+0.1)

legend('GD','KF','CMCKF','Enc')


indIMU=find(IMU005.IMU.t>error005.error.enc_t(1)&IMU005.IMU.t<error005.error.enc_t(end));
indEnc=find(error005.error.enc_t>error005.error.enc_t(1)&error005.error.enc_t<=error005.error.enc_t(end));


%% error
error.t=error005.error.enc_t(indEnc);
error.gd=-euler(indIMU,2);
error.kf=-ESKF.elu(indIMU,2);
error.cmc=-MCCESKF.elu(indIMU,2);
error.enc=error005.error.enc_theta(indEnc);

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


save CMCError005.mat error

end