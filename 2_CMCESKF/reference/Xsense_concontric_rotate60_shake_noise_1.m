function Xsense_concontric_rotate60_shake_noise_1()

% 
%% Start of script
close all;                          % close all figures
clear;                              % clear all variables
clc;                                % clear the command terminal
addpath('.\data\Xsense__');
% addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\senior');
addpath('.\algorithm\madgwick_algorithm_matlab')
addpath('.\algorithm\madgwick_algorithm_matlab\quaternion_library');      % include quaternion library

load('SIN60.mat');
load('SIN60TRC.mat');
IMU=SIN60;
Accelerometer=IMU.Acceleration;
Accelerometer=-Accelerometer;
Gyroscope=IMU.Gyroscope;
fs=IMU.fs;


%% xsense data
xsenseq=IMU.Quaternion;
xsenseq=quaternion(xsenseq);
Q_=[0   90/180*pi     0];
Q_delta=quaternion(Q_,'rotvec');
Q_delta_conj=conj(Q_delta);
xsenseq=Q_delta*xsenseq*Q_delta_conj;
xsenseElu=eulerd(xsenseq,'XZY','frame');




R=[0 1 0;0 0 1; 1 0 0];
% R=[0 0 1;1 0 0;0 1 0];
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
plot(time, gyro(:,2), 'red','LineWidth',2);
plot(time, gyro(:,1), 'black','LineWidth',2);
plot(time, gyro(:,3), 'blue','LineWidth',2);
legend('X', 'Y', 'Z');
xlabel('Time (s)');
ylabel('Angular rate (rad/s)');
title('Gyroscope');
axis([8 18 -6 6])
set(gca,'FontSize',30);
hold off;
x(2) = subplot(2,1,2);
hold on;
plot(time, acce(:,2), 'red','LineWidth',2);
plot(time, acce(:,1), 'black','LineWidth',2);
plot(time, acce(:,3), 'blue','LineWidth',2);
legend('X', 'Y', 'Z');
xlabel('Time (s)');
ylabel('Acceleration (m/s*s)');
title('Accelerometer');
set(gca,'FontSize',30);
hold off;
axis([8 18 -11 30])
linkaxes(x,'x')

%% gradient descent 
% Process sensor data through algorithm

AHRS = MadgwickAHRS('SamplePeriod', 1/400, 'Beta', 0.08);
quaternion = zeros(length(time), 4);
for t = 1:length(time)
%     AHRS.Update(Gyroscope(t,:), Accelerometer(t,:), Magnetometer(t,:));	% gyroscope units must be radians
    AHRS.UpdateIMU(gyro(t,:), acce(t,:));	% gyroscope units must be radians
    quaternion(t, :) = AHRS.Quaternion;
end
euler = quatern2euler(quaternConj(quaternion)) * (180/pi);	% use conjugate for sensor frame relative to Earth and convert to degrees.


%% error state kalman filter
data=orientation_estimation_fun_rotate_general(acce,gyro,fs,0.1,0.3);
elu=data.elu;

%% mckf
dataMc=orientation_estimation_mcc_fun_rotate_general_mod1(acce,gyro,fs,0.1,0.3,10);
eluMc=dataMc.elu;


timeEncoder=SIN60TRC.t2;
Pos=SIN60TRC.pos;
Pos1=Pos;

timeE=0:0.001:198.111;
PosE=interp1(timeEncoder,Pos1,timeE);

timeEncoder=timeEncoder+ 5.7340-0.005;
figure
plot(time,elu(:,2)-0.3743,'r',time,eluMc(:,2)-0.3976,'black',timeEncoder,Pos1,'blue',time,euler(:,2)-0.397,'m','LineWidth',1);
legend('kf','mckf','encoder1','gradient')
xlabel('time/s')
ylabel('degree')
title('north')
set(gca,'FontSize',16)

% 6-203
time=0:1/fs:1/fs*(len-1);
time=time';
index1=find(time>=6&time<=203);
index2=find(timeEncoder>=6&timeEncoder<203);
time_interp1=interp1(timeEncoder(index2),timeEncoder(index2),time(index1));
Pos_interp1=interp1(timeEncoder(index2),Pos(index2),time(index1));



figure('Name', 'Sensor Data');
x1=subplot(2,1,1);
plot(time(index1),Pos_interp1,'red','LineWidth',2);
xlabel('Time(s)')
ylabel('Angle(deg)')
title('Roll angle')
legend('Encoder','Interpreter','latex')
set(gca,'FontSize',26)
axis([8 18 -60 70])
x3=subplot(2,1,2);
plot(time(index1),elu(index1,2)-Pos_interp1-0.36,'r',time(index1),eluMc(index1,2)-Pos_interp1-0.36,'--black',time(index1),euler(index1,2)-Pos_interp1-0.36,'blue','LineWidth',2);
xlabel('Time(s)')
ylabel('Angle(deg)')
title('Roll angle error')
legend('ESKF','CMC-ESKF','Gradient','Interpreter','latex')
set(gca,'FontSize',26)
axis([8 18 -3 3])
linkaxes([x1,x3],'x');



figure('Name', 'Sensor Data');
x1=subplot(2,1,1);
plot(time(index1),Pos_interp1,'red','LineWidth',2);
xlabel('Time(s)')
ylabel('Angle(deg)')
title('Roll angle')
legend('Encoder','Interpreter','latex')
set(gca,'FontSize',26)
axis([8 18 -60 70])
x3=subplot(2,1,2);
plot(time(index1),elu(index1,2)-Pos_interp1-0.36,'r',time(index1),eluMc(index1,2)-Pos_interp1-0.36,'--black','LineWidth',2);
xlabel('Time(s)')
ylabel('Angle(deg)')
title('Roll angle error')
legend('ESKF','CMC-ESKF','Interpreter','latex')
set(gca,'FontSize',26)
axis([8 18 -3 3])
linkaxes([x1,x3],'x');


figure('Name', 'Sensor Data');
x1=subplot(2,1,1);
plot(time(index1),elu(index1,2)-0.36,'r',time(index1),eluMc(index1,2)-0.36,'--black','LineWidth',2);
xlabel('Time(s)')
ylabel('Angle(deg)')
title('Roll angle')
legend('ESKF','CMC-ESKF','Interpreter','latex')
set(gca,'FontSize',20)
axis([8 18 -50 70])
x3=subplot(2,1,2);
plot(time(index1),elu(index1,2)-Pos_interp1-0.36,'r',time(index1),eluMc(index1,2)-Pos_interp1-0.36,'--black','LineWidth',2);
xlabel('Time(s)')
ylabel('Angle(deg)')
title('Roll angle error')
legend('ESKF','CMC-ESKF')
set(gca,'FontSize',20)
axis([8 18 -3 3])
linkaxes([x1,x3],'x');




J_eskf=elu(index1,2)-Pos_interp1-0.36;
J_mceskf=eluMc(index1,2)-Pos_interp1-0.36;
J_gradient=euler(index1,2)-Pos_interp1-0.36;
J_eskf(1:3)=[];
J_mceskf(1:3)=[];
J_gradient(1:3)=[];
J_eskf(end-3:end)=[];
J_mceskf(end-3:end)=[];
J_gradient(end-3:end)=[];
n=length(J_eskf);

J_eskf_rms=rms(J_eskf);
J_mceskf_rms=rms(J_mceskf);
J_gradient_rms=rms(J_gradient);

J_eskf_max=max(abs(J_eskf));
J_mceskf_max=max(abs(J_mceskf));
J_gradient_rms=max(abs(J_gradient));


J_eskf_mean=mean(abs(J_eskf));
J_mceskf_mean=mean(abs(J_mceskf));
J_gradient_mean=mean(abs(J_gradient));


J_eskf_var=var(abs(J_eskf));
J_mceskf_var=var(abs(J_mceskf));
J_gradient_var=var(abs(J_gradient));

end