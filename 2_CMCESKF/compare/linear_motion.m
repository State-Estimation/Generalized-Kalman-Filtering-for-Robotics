function linear_motion()


%% Start of script
close all;                          % close all figures
clear;                              % clear all variables
clc;   

addpath('../data/Xsense_acc');
addpath('../algorithm');

load('acc.mat');
IMU=acc;
Accelerometer=IMU.Acceleration;
Gyroscope=IMU.Gyroscope;
fs=IMU.fs;

%
R=[0 1 0;0 0 1; 1 0 0];
index=6000:6600;
acce=R*Accelerometer(index,:)';
gyro=R*Gyroscope(index,:)';
acce=acce';
gyro=gyro';

len=length(acce);
time=0:1/fs:1/fs*(len-1);
% plot sensor data
figure('Name', 'Sensor Data');
x(1) = subplot(2,1,1);
hold on;
plot(time, gyro(:,2), 'red','LineWidth',1);
plot(time, gyro(:,1), 'black','LineWidth',1);
plot(time, gyro(:,3), 'blue','LineWidth',1);
legend('X', 'Y', 'Z','interpreter','latex');
ylabel('${y_{G,k}}$(${rad/s}$)','interpreter','latex');
title('Gyroscope','interpreter','latex');
set(gca,'FontSize',20);
axis([0 1.5 -0.5 0.5])
xticks([])
hold off;
x(2) = subplot(2,1,2);
hold on;
plot(time, acce(:,2), 'red','LineWidth',1);
plot(time, acce(:,1), 'black','LineWidth',1);
plot(time, acce(:,3), 'blue','LineWidth',1);
legend('X', 'Y', 'Z','interpreter','latex');
xlabel('time(s)','interpreter','latex');
ylabel('$y_{A,k}$($m/s^{2}$)','interpreter','latex');
title('Accelerometer','interpreter','latex');
set(gca,'FontSize',20);
hold off;
linkaxes(x,'x')
axis([0 1.5 -3 12])
linkaxes(x,'x')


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

% obtain accG
accS_ahrs=ESKF.accS;
accG_ahrs=[];
for i=1:len
    dcm = angle2dcm(pi, euler_ahrs(i,2)/180*pi, euler_ahrs(i,3)/180*pi,'ZYX' );
    accG_ahrs(i,:)=dcm'*accS_ahrs(i,:)';
end

%% mckf
% MCESKF=orientation_estimation_mcc_1(acce,gyro,fs,0.1,0.3,10);
% euler_mc=eulerd(MCESKF.Quat,'ZXY','frame');
% 
% 
% % obtain accG
% accS_mc=MCESKF.accS;
% accG_mc=[];
% for i=1:len
%     dcm = angle2dcm(pi, euler_mc(i,2)/180*pi, euler_mc(i,3)/180*pi,'ZYX' );
%     accG_mc(i,:)=dcm'*accS_mc(i,:)';
% end

%% cmckf
CMCESKF=orientation_estimation_mcc_2(acce,gyro,fs,0.1,0.3,1);
euler_cmc=eulerd(CMCESKF.Quat,'ZXY','frame');


% obtain accG
accS_cmc=CMCESKF.accS;
accG_cmc=[];
for i=1:len
    dcm = angle2dcm(pi, euler_cmc(i,2)/180*pi, euler_cmc(i,3)/180*pi,'ZYX' );
    accG_cmc(i,:)=dcm'*accS_cmc(i,:)';
end

%
time=0:1/fs:1/fs*(len-1);

%% obtain the true acceleration
load('q.mat');
enc.t=q(:,5)-9.7485;
enc.pos=q(:,2);
enc.vel=q(:,3);
enc.acc=gradient(enc.vel).*500/1000;
% enc.acc=[enc.acc;0];




%% compare acc
enc.t_i=interp1(enc.t,enc.t,time)';
enc.pos_i=interp1(enc.t,enc.pos,time)';
enc.vel_i=interp1(enc.t,enc.vel,time)';
enc.acc_i=interp1(enc.t,enc.acc,time)';


figure
plot(time,accG_ahrs(:,1)-enc.acc_i,time,accG_cmc(:,1)-enc.acc_i);




vel=0;
pos=0;
velmc=0;
posmc=0;
int.KF_VEL=zeros(len,1);
int.KF_POS=zeros(len,1);
int.CMC_VEL=zeros(len,1);
int.CMC_POS=zeros(len,1);
for i=1:len
    vel=vel+accG_ahrs(i,1)/fs;
    pos=pos+vel/fs;
    int.KF_VEL(i)=vel;
    int.KF_POS(i)=pos;
    
    velmc=velmc+accG_cmc(i,1)/fs;
    posmc=posmc+velmc/fs;
    int.CMC_VEL(i)=velmc;
    int.CMC_POS(i)=posmc;
end

int.KF_VEL=int.KF_VEL*1000;
int.KF_POS=int.KF_POS*1000;
int.CMC_VEL=int.CMC_VEL*1000;
int.CMC_POS=int.CMC_POS*1000;

figure 
x1=subplot(2,1,1);
plot(time,int.KF_VEL-enc.vel_i,'red',time,int.CMC_VEL-enc.vel_i,'--black','LineWidth',2)
legend('ESKF','CMC-ESKF','Interpreter','latex')
set(gca,'FontSize',24)
xlabel('Time(s)')
ylabel('Vel(mm/s)')
title('Velocity error')
x2=subplot(2,1,2);
plot(time,int.KF_POS-enc.pos_i,'red',time,int.CMC_POS-enc.pos_i,'--black','LineWidth',2)
legend('ESKF','CMC-ESKF','Interpreter','latex')
set(gca,'FontSize',24)
xlabel('Time(s)')
ylabel('Pos(mm)')
title('Position error')
linkaxes([x1,x2],'x')



offset=-5.286;
figure
x1=subplot(2,1,1);
plot(time,euler(:,3)-offset,'blue',time,euler_ahrs(:,3)-offset,'r',time,euler_cmc(:,3)-offset,'--black','LineWidth',1);
legend('GD','ESKF','CMKMC-ESKF','Interpreter','latex')
ylabel('pitch angle error (deg)','Interpreter','latex')
xticks([])
axis([0 1.5 -2 2])

set(gca,'FontSize',20)
x2=subplot(2,1,2);
plot(time,int.KF_POS-enc.pos_i,'red',time,int.CMC_POS-enc.pos_i,'--black','LineWidth',1)
legend('ESKF','CMKMC-ESKF','Interpreter','latex')
set(gca,'FontSize',20)
xlabel('time(s)','Interpreter','latex')
ylabel('pos error (mm)','Interpreter','latex')
axis([0 1.5 -5 3])
linkaxes([x1,x2],'x')



end