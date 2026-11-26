function Xsens_walk4()
%% Start of script
close all;                          % close all figures
clear;                              % clear all variables
clc;                                % clear the command terminal
addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\data\Xsense_walk');
addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\senior');
addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\gradient\madgwick_algorithm_matlab')
addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\gradient\madgwick_algorithm_matlab\quaternion_library');      % include quaternion library
load('walk4.mat');
IMU=walk4;
Accelerometer=IMU.Acceleration;
Accelerometer=-Accelerometer;
Gyroscope=IMU.Gyroscope;
fs=IMU.fs;


% R=[0 1 0;0 0 1; 1 0 0];
R=[0 -1 0; 0 0 1; -1 0 0];
acce=R*Accelerometer';
gyro=R*Gyroscope';
acce=acce';
gyro=gyro';

len=length(acce);
time=0:1/fs:1/fs*(len-1);
% 使用罗德里格斯公式获得重新整定加速度方向
acc_now=mean(acce(1:100,:));
acc_target=[0,0,9.7810];
%转为单位向量
nv1 = acc_now/norm(acc_now);
nv2 = acc_target/norm(acc_target);
if norm(nv1+nv2)==0
    q = [0 0 0 0];
else
    u = cross(nv1,nv2);         
    u = u/norm(u);
    
    theta = acos(sum(nv1.*nv2))/2;
    q = [cos(theta) sin(theta)*u];
end
%由四元数构造旋转矩阵
R=[2*q(1).^2-1+2*q(2)^2  2*(q(2)*q(3)+q(1)*q(4)) 2*(q(2)*q(4)-q(1)*q(3));
    2*(q(2)*q(3)-q(1)*q(4)) 2*q(1)^2-1+2*q(3)^2 2*(q(3)*q(4)+q(1)*q(2));
    2*(q(2)*q(4)+q(1)*q(3)) 2*(q(3)*q(4)-q(1)*q(2)) 2*q(1)^2-1+2*q(4)^2];
% 
acce_n=acce*R;
gyro_n=gyro*R;


figure('Name', 'Sensor Data');
x(1) = subplot(2,1,1);
hold on;
plot(time, gyro_n(:,1), 'red','LineWidth',2);
plot(time, gyro_n(:,2), 'black','LineWidth',2);
plot(time, gyro_n(:,3), 'blue','LineWidth',2);
legend('X', 'Y', 'Z');
xlabel('Time (s)');
ylabel('Angular rate (rad/s)');
title('Gyroscope');
set(gca,'FontSize',20);
hold off;
x(2) = subplot(2,1,2);
hold on;
plot(time, acce_n(:,1), 'red','LineWidth',2);
plot(time, acce_n(:,2), 'black','LineWidth',2);
plot(time, acce_n(:,3), 'blue','LineWidth',2);
legend('X', 'Y', 'Z');
xlabel('Time (s)');
ylabel('Acceleration (m/s*s)');
title('Accelerometer');
set(gca,'FontSize',20);
hold off;
linkaxes(x,'x')
axis([10.5 26 -101 80])

%% error state kalman filter
data=orientation_estimation_fun_rotate_general(acce_n,gyro_n,fs,1,0.5);
elu=data.elu;

% eskf
accSkf=data.accS;
accG_kf=[];
for i=1:len
    dcm = angle2dcm( 0, elu(i,2)/180*pi, elu(i,3)/180*pi,'ZYX' );
    accG_kf(i,:)=dcm'*accSkf(i,:)';
end
accGkf=accG_kf;

%% mckf zyx
dataMc=orientation_estimation_mcc_fun_rotate_general_mod1(acce_n,gyro_n,fs,1,0.5,0.1);
eluMc=dataMc.elu;

% mceskf
accSMc=dataMc.accS;
accG_mc=[];
for i=1:len
    dcm = angle2dcm(0, eluMc(i,2)/180*pi, eluMc(i,3)/180*pi,'ZYX' );
    accG_mc(i,:)=dcm'*accSMc(i,:)';
end
accGMc=accG_mc;

velkf=zeros(1,3);
poskf=zeros(1,3);
velMc=zeros(1,3);
posMc=zeros(1,3);
index=[4504,4851,5115-10,5558,5884-10,6268,6547-10,6919,7229-10,7558,7904-10,8286,8547-10,8914,9207-10,9584-10];
plot(accG_mc(:,1))
hold on
plot(index,accG_mc(index,1),'o')

for i=1:len
    if(i<index(1)||i>index(16))
    velMc=0; 
    velkf=0;
    elseif((i>index(2)&&i<index(3))||(i>index(4)&&i<index(5))||(i>index(6)&&i<index(7))||(i>index(8)&&i<index(9))||(i>index(10)&&i<index(11))||(i>index(12)&&i<index(13))||(i>index(14)&&i<index(15)))
    velMc=0;
    velkf=0;
    % update segment
    end
    velMc=velMc+accGMc(i,:)/fs;
    velkf=velkf+accGkf(i,:)/fs;
    VELMC(i,:)=velMc;
    VELKF(i,:)=velkf;
end



end