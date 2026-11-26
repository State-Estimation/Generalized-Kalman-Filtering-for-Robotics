function Xsense_modelUncertainty()

%% Start of script
close all;                          % close all figures
clear;                              % clear all variables
clc;                                % clear the command terminal
addpath('.\data\Xsense__');
% addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\senior');
addpath('.\algorithm\madgwick_algorithm_matlab')
addpath('.\algorithm\madgwick_algorithm_matlab\quaternion_library');      % include quaternion library
load('acc.mat');
IMU=acc;
Accelerometer=IMU.Acceleration;
Gyroscope=IMU.Gyroscope;
fs=IMU.fs;



%% xsense data
% R=[0 0 1;0 -1 0; -1 0 0];
R=[0 1 0;0 0 1; 1 0 0];
Accelerometer=-Accelerometer;
acce=R*Accelerometer';
gyro=R*Gyroscope';
acce=acce';
gyro=gyro';

len=length(acce);
time=0:1/fs:1/fs*(len-1);
% plot sensor data
figure('Name', 'Sensor Data');
x(1) = subplot(2,1,1);
hold on;
plot(time, -gyro(:,2), 'red','LineWidth',2);
plot(time, -gyro(:,1), 'black','LineWidth',2);
plot(time, -gyro(:,3), 'blue','LineWidth',2);
legend('X', 'Y', 'Z');
xlabel('Time (s)');
ylabel('Angular rate (rad/s)');
title('Gyroscope');
axis([15.2 16.5 -0.5 0.5])
set(gca,'FontSize',26);
hold off;
x(2) = subplot(2,1,2);
hold on;
plot(time, -acce(:,2), 'red','LineWidth',2);
plot(time, -acce(:,1), 'black','LineWidth',2);
plot(time, -acce(:,3), 'blue','LineWidth',2);
legend('X', 'Y', 'Z');
xlabel('Time (s)');
ylabel('Acceleration (m/s*s)');
title('Accelerometer');
set(gca,'FontSize',26);
hold off;
axis([15.2 16.5 -10 12])
linkaxes(x,'x')

%% gradient descent 
% Process sensor data through algorithm

AHRS = MadgwickAHRS('SamplePeriod', 1/400, 'Beta', 0.04);
quaternion = zeros(length(time), 4);
for t = 1:length(time)
%     AHRS.Update(Gyroscope(t,:), Accelerometer(t,:), Magnetometer(t,:));	% gyroscope units must be radians
    AHRS.UpdateIMU(-gyro(t,:), -acce(t,:));	% gyroscope units must be radians
    quaternion(t, :) = AHRS.Quaternion;
end
euler = quatern2euler(quaternConj(quaternion)) * (180/pi);	% use conjugate for sensor frame relative to Earth and convert to degrees.

% plot(time,euler(:,2))

% obtain angle and error
%% error state kalman filter
data=orientation_estimation_fun_rotate_general(acce,gyro,fs,0.1,0.5);
elu=data.elu;
off=data.offset;

len=length(elu);
% obtain accG
accS=data.accS;
accG=[];
for i=1:len
    dcm = angle2dcm(0, elu(i,2)/180*pi, elu(i,3)/180*pi,'ZYX' );
    accG(i,:)=dcm'*accS(i,:)';
end



%% mckf zyx
dataMc=orientation_estimation_mcc_fun_rotate_general_mod1(acce,gyro,fs,0.1,0.5,10);
elumc=dataMc.elu;
off_mc=dataMc.offset;

% obtain accG
accSmc=dataMc.accS;
accGmc=[];
for i=1:len
    dcm = angle2dcm(0, elu(i,2)/180*pi, elu(i,3)/180*pi,'ZYX' );
    accGmc(i,:)=dcm'*accSmc(i,:)';
end



% obtain the true acceleration
load('q.mat');
timeAcc=q(:,5);
posa=q(:,2);
vela=q(:,3);
acc=diff(vela).*500/1000;
acc=[acc;0];
timeAcc=timeAcc+5.248;
% plot(timeAcc,acc,time,accG(:,1),time,accGmc(:,1))

index1=find(time>=9&time<=30);
index2=find(timeAcc>=9&timeAcc<30);
acc_int=interp1(timeAcc(index2),acc(index2),time(index1));
vel_int=interp1(timeAcc(index2),vela(index2),time(index1));
pos_int=interp1(timeAcc(index2),posa(index2),time(index1));


figure
x1=subplot(3,1,2);
hold on
plot(time(index1),off((index1),2),'r',time(index1),off_mc((index1),2),'--black','LineWidth',2);
xlabel('Time (s)');
ylabel('Angular rate(rad/s)');
legend('ESKF','CMC-ESKF')
title('X Axis Gyroscope Offset Error')
set(gca,'FontSize',20)
x2=subplot(3,1,3);
hold on
plot(time(index1)',accG((index1),1)-acc_int','r',time(index1)',accGmc((index1),1)-acc_int','--black','LineWidth',2);
xlabel('Time (s)');
ylabel('Acc(m/s*s)');
legend('ESKF','CMC-ESKF')
title('Y Axis Acceleration Error')
set(gca,'FontSize',20)
x3=subplot(3,1,1);
hold on
plot(time(index1),elu((index1),2)-5.3,'r',time(index1),elumc((index1),2)-5.3,'--black',time(index1),-euler((index1),2)-5.3,'m','LineWidth',2);
legend('ESKF','CMC-ESKF','Gradient')
xlabel('Time (s)');
ylabel('Angle(deg)')
title('X Axis Angle Error')
set(gca,'FontSize',20)
linkaxes([x1,x2,x3],'x');
axis([15.2 16.5 -4 4])


figure
x1=subplot(3,1,2);
hold on
plot(time(index1),off((index1),2),'r',time(index1),off_mc((index1),2),'--black','LineWidth',2);
xlabel('Time(s)');
ylabel('Angular rate(rad/s)');
legend('ESKF','CMC-ESKF','Interpreter','latex')
title('X axis gyroscope offset error')
set(gca,'FontSize',24)
x2=subplot(3,1,3);
hold on
plot(time(index1)',accG((index1),1)-acc_int','r',time(index1)',accGmc((index1),1)-acc_int','--black','LineWidth',2);
xlabel('Time(s)');
ylabel('Acc(m/s*s)');
legend('ESKF','CMC-ESKF','Interpreter','latex')
title('Y axis acceleration error')
set(gca,'FontSize',24)
x3=subplot(3,1,1);
hold on
plot(time(index1),elu((index1),2)-5.3,'r',time(index1),elumc((index1),2)-5.3,'--black','LineWidth',2);
legend('ESKF','CMC-ESKF','Interpreter','latex')
xlabel('Time(s)');
ylabel('Angle(deg)')
title('X axis angle error')
set(gca,'FontSize',24)
linkaxes([x1,x2,x3],'x');
axis([15.2 16.5 -1 1])
%% obtain position to compare the error of ESKF and MCCESKF

% interval set

index_acc=6000:6600;
accesfk=accG((index_acc),1);
accmcceskf=accGmc((index_acc),1);

vel=0;
pos=0;
velmc=0;
posmc=0;
VEL=[];
POS=[];
VELMC=[];
POSMC=[];
% obtain velocity
lenV=length(index_acc);
for i=1:lenV
    
    vel=vel+accesfk(i)/fs;
    pos=pos+vel/fs;
    VEL(i)=vel;
    POS(i)=pos;
    
    velmc=velmc+accmcceskf(i)/fs;
    posmc=posmc+velmc/fs;
    VELMC(i)=velmc;
    POSMC(i)=posmc;
end
% obtain real velocity and real position with the use of time

index_racc=2400+2:3000+2;
time_r=time(index_acc)';
acc_r=acc_int(index_racc)';
vel_r=vel_int(index_racc);
pos_r=pos_int(index_racc);

VEL=VEL*1000;
VELMC=VELMC*1000;
POS=POS*1000;
POSMC=POSMC*1000;
figure 
x1=subplot(2,1,1);
plot(time_r,VEL-vel_r,'red',time_r,VELMC-vel_r,'--black','LineWidth',2)
legend('ESKF','CMC-ESKF','Interpreter','latex')
set(gca,'FontSize',26)
xlabel('Time(s)')
ylabel('Vel(mm/s)')
title('Velocity error')
x2=subplot(2,1,2);
plot(time_r,POS-pos_r,'red',time_r,POSMC-pos_r,'--black','LineWidth',2)
legend('ESKF','CMC-ESKF','Interpreter','latex')
set(gca,'FontSize',26)
xlabel('Time(s)')
ylabel('Pos(mm)')
title('Position error')
linkaxes([x1,x2],'x')
axis([15.2 16.5 -4 4])


end