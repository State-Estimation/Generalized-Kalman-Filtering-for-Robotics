function parameter_tune08()
%% Start of script
close all;                          % close all figures
clear;                              % clear all variables
clc;   

addpath('../../algorithm');

IMU=load('IMU08.mat');
IMU.IMU.t=IMU.IMU.t/1000;
ERR=load('error08hz.mat');
%%
len=length(IMU.IMU.t);
for i=1:len
    normG(i)=norm(IMU.IMU.ACC(i,:));
end

FS=500;
index=6650:13241;
gyro=IMU.IMU.GYRO(index,:);
acce=IMU.IMU.ACC(index,:);

len1=length(index);
time1=0:1/FS:1/FS*(len1-1);

% plot sensor data
figure('Name', 'Sensor Data');
x(1) = subplot(2,1,1);
box on
hold on;
plot(time1, gyro(:,2), 'red','LineWidth',1);
plot(time1, gyro(:,1), 'black','LineWidth',1);
plot(time1, gyro(:,3), 'blue','LineWidth',1);
legend('X', 'Y', 'Z','interpreter','latex');
ylabel('${y_{G,k}}$ ({rad/s})','interpreter','latex');
title('Gyroscope','interpreter','latex');
set(gca,'FontSize',16);
xticks([])
hold off;
x(2) = subplot(2,1,2);
box on
hold on;
plot(time1, acce(:,2), 'red','LineWidth',1);
plot(time1, acce(:,1), 'black','LineWidth',1);
plot(time1, acce(:,3), 'blue','LineWidth',1);
legend('X', 'Y', 'Z','interpreter','latex');
xlabel('time (s)','interpreter','latex');
ylabel('$y_{A,k}$ (m/s$^{2}$)','interpreter','latex');
title('Accelerometer','interpreter','latex');
set(gca,'FontSize',16);
hold off;
linkaxes(x,'x')
axis([0 12 -40 40])
set(gcf,'position',[100 100 700 600])

%% 0.8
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

indIMU=find(IMU.IMU.t>ERR.error.enc_t(1)&IMU.IMU.t<ERR.error.enc_t(end));
indEnc=find(ERR.error.enc_t>ERR.error.enc_t(1)&ERR.error.enc_t<ERR.error.enc_t(end));

figure
plot(IMU.IMU.t,-euler(:,2))
hold on
plot(IMU.IMU.t,-ESKF.elu(:,2))
hold on
plot(IMU.IMU.t,-MCCESKF.elu(:,2))
plot(ERR.error.enc_t,ERR.error.enc_theta)

legend('GD','KF','CMCKF','Enc')


%% error
error.t=ERR.error.enc_t(indEnc)-ERR.error.enc_t(indEnc(1));
error.gd=-euler(indIMU,2);
error.kf=-ESKF.elu(indIMU,2);
error.cmc=-MCCESKF.elu(indIMU,2);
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



figure;
x1=subplot(2,1,1);
plot(error.t,error.enc,'red','LineWidth',1);
ylabel('angle (deg)','interpreter','latex')
lg=legend('Encoder','Interpreter','latex');
set(lg,'FontSize',14)
set(gca,'FontSize',16)
axis([0 12 -60 20])
xticks([])
x2=subplot(2,1,2);
plot(error.t,error.gde,'r',error.t,error.kfe,'black',error.t,error.cmce,'--blue','LineWidth',1);
xlabel('time (s)','interpreter','latex')
ylabel('angle error (deg)','interpreter','latex')
lg=legend('GD','ESKF','CMKMC-ESKF','Interpreter','latex');
set(lg,'FontSize',14)
set(gca,'FontSize',16)
axis([0 10 -4 5])
linkaxes([x1,x2],'x');
set(gcf,'Position',[100 100 700 600]);


len=length(MCCESKF.t);
for i=1:len
MCCESKF.ERnorm(i)=norm(MCCESKF.ER(i,:));
end

save CMCError08.mat error

end