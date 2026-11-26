function rotation_with_imp()

% note: the step in GD should not be normalized AHRS.UpdateIMU
%% Start of script
close all;                          % close all figures
clear;                              % clear all variables
clc;   

addpath('../data/Xsense__');
addpath('../algorithm');

load('SIN60.mat');
load('SIN60TRC.mat');

IMU=SIN60;
Accelerometer=IMU.Acceleration;
Gyroscope=IMU.Gyroscope;
fs=IMU.fs;

R=[0 1 0;0 0 1; 1 0 0];
R=R';
index=3600:9200;
acce=Accelerometer(index,:)*R;
gyro=Gyroscope(index,:)*R;



len=length(acce);
time=0:1/fs:1/fs*(len-1);

% plot sensor data
figure('Name', 'Sensor Data');
x(1) = subplot(2,1,1);
box on
hold on;
plot(time, gyro(:,2), 'red','LineWidth',1);
plot(time, gyro(:,1), 'black','LineWidth',1);
plot(time, gyro(:,3), 'blue','LineWidth',1);
legend('X', 'Y', 'Z','interpreter','latex');
ylabel('${y_{G,k}}$ ({rad/s})','interpreter','latex');
title('Gyroscope','interpreter','latex');
set(gca,'FontSize',16);
xticks([])
hold off;
x(2) = subplot(2,1,2);
box on
hold on;
plot(time, acce(:,2), 'red','LineWidth',1);
plot(time, acce(:,1), 'black','LineWidth',1);
plot(time, acce(:,3), 'blue','LineWidth',1);
legend('X', 'Y', 'Z','interpreter','latex');
xlabel('time (s)','interpreter','latex');
ylabel('$y_{A,k}$ (m/s$^{2}$)','interpreter','latex');
title('Accelerometer','interpreter','latex');
set(gca,'FontSize',16);
hold off;
linkaxes(x,'x')
axis([0 14 -11 30])
set(gcf,'position',[100 100 700 600])





% plot sensor data
figure('Name', 'Sensor Data');
hold on;
plot(time, acce(:,2), 'red','LineWidth',1);
plot(time, acce(:,1), 'black','LineWidth',1);
plot(time, acce(:,3), 'blue','LineWidth',1);
legend('X', 'Y', 'Z','interpreter','latex');
xlabel('time (s)','interpreter','latex');
ylabel('$y_{A,k}$ (m/s$^{2}$)','interpreter','latex');
title('Accelerometer','interpreter','latex');
set(gca,'FontSize',16);
hold off;
axis([2 6 -11 30])
set(gcf,'position',[100 100 700 600])



%% GD 
addpath('../algorithm/madgwick_algorithm_matlab');      % include quaternion library
addpath('../algorithm/madgwick_algorithm_matlab/quaternion_library');      % include quaternion library

AHRS = MadgwickAHRS('SamplePeriod', 1/fs, 'Beta', 0.08);
len=length(gyro);
time=0:1/fs:1/fs*(len-1);
quat = zeros(length(time), 4);
for t = 1:length(time)
    AHRS.UpdateIMU(gyro(t,:), acce(t,:));	% gyroscope units must be radians
    quat(t, :) = AHRS.Quaternion;
end

% Plot algorithm output as Euler angles
for i=1:length(quat)
Quat(i)=quaternion(quat(i,1),quat(i,2),quat(i,3),quat(i,4));
end
euler=eulerd(Quat,'ZXY','frame');


%% error state kalman filter
ESKF=orientation_estimation(acce,gyro,fs,0.1,0.3);
euler_ahrs=eulerd(ESKF.Quat,'ZXY','frame');


%% mckf
MCESKF=orientation_estimation_mcc_1(acce,gyro,fs,0.1,0.3,100);
euler_mc=eulerd(MCESKF.Quat,'ZXY','frame');


%% cmckf
CMCESKF=orientation_estimation_mcc_2(acce,gyro,fs,0.1,0.3,0.2);
euler_cmc=eulerd(CMCESKF.Quat,'ZXY','frame');



timeEncoder=SIN60TRC.t2-3.267;
Pos=SIN60TRC.pos;

Pos_inter=interp1(timeEncoder,Pos,time);
Pos_inter=Pos_inter';

offset=0.367;
figure
plot(time,euler(:,3)-offset,'m',time,euler_ahrs(:,3)-offset,'r',time,euler_cmc(:,3)-offset,'black',time,Pos_inter,'blue','LineWidth',1);
legend('GD','kf','CMC','Enc')
xlabel('time/s')
ylabel('degree')
set(gca,'FontSize',16)
%% error

error.t=time;
error.gd=Pos_inter-(euler(:,3)-offset);
error.kf=Pos_inter-(euler_ahrs(:,3)-offset);
error.cmc=Pos_inter-(euler_cmc(:,3)-offset);
error.mc=Pos_inter-(euler_mc(:,3)-offset);

error.GD_rms=rms(error.gd);
error.kf_rms=rms(error.kf);
error.cmc_rms=rms(error.cmc);

error.GD_max=max(abs(error.gd));
error.kf_max=max(abs(error.kf));
error.cmc_max=max(abs(error.cmc));



figure('Name', 'Sensor Data');
x1=subplot(2,1,1);
plot(time,Pos_inter,'red','LineWidth',1);
ylabel('angle (deg)','interpreter','latex')
lg=legend('Encoder','Interpreter','latex');
set(lg,'FontSize',12)

set(gca,'FontSize',20)
axis([0 14 -60 65])
xticks([])
x2=subplot(2,1,2);
plot(time,error.gd,'r',time,error.kf,'black',time,error.cmc,'--blue','LineWidth',1);
xlabel('time (s)','interpreter','latex')
ylabel('angle error (deg)','interpreter','latex')
lg=legend('GD','ESKF','CMKMC-ESKF','Interpreter','latex');
set(lg,'FontSize',12)
set(gca,'FontSize',20)
axis([0 14 -2 2])
linkaxes([x1,x2],'x');
set(gcf,'position',[100 100 750 600])








end