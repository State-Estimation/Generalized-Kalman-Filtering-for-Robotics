function Xsens_walk()
%% Start of script   
close all;                          % close all figures
clear;                              % clear all variables
clc;                                % clear the command terminal
addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\data\Xsense_walk');
addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\senior');
addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\gradient\madgwick_algorithm_matlab')
addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\gradient\madgwick_algorithm_matlab\quaternion_library');      % include quaternion library
load('walk3.mat');
IMU=walk3;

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
set(gca,'FontSize',26);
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
set(gca,'FontSize',26);
hold off;
linkaxes(x,'x')
axis([11 26 -101 80])

%% error state kalman filter
data=orientation_estimation_fun_rotate_general(acce_n,gyro_n,fs,2,0.5);
elu=data.elu;

% eskf
accSkf=data.accS;
accG_kf=[];
for i=1:len
    dcm = angle2dcm( -0.14, elu(i,2)/180*pi, elu(i,3)/180*pi,'ZYX' );
    accG_kf(i,:)=dcm'*accSkf(i,:)';
end
accGkf=accG_kf;

%% mckf zyx
dataMc=orientation_estimation_mcc_fun_rotate_general_mod1(acce_n,gyro_n,fs,2,0.5,1);
eluMc=dataMc.elu;

% mceskf
accSMc=dataMc.accS;
accG_mc=[];
for i=1:len
    dcm = angle2dcm(-0.14, eluMc(i,2)/180*pi, eluMc(i,3)/180*pi,'ZYX' );
    accG_mc(i,:)=dcm'*accSMc(i,:)';
end
accGMc=accG_mc;

% calculate velocity and position
index=[4623-10,4894+80,5164-10,5484+80,5746-10,6063+80,6297-10,6592+80,6830-10,7126+80,7339-10,7671+80,7921-10,8228+80,8461-10,8785+80,9019-10,9336+80,9567-10,9885+80];
% plot(accG_mc(:,1))
% hold on
% plot(index,accG_mc(index,1),'o')
velkf=zeros(1,3);
poskf=zeros(1,3);
velMc=zeros(1,3);
posMc=zeros(1,3);
VELMC=zeros(len,3);
VELKF=zeros(len,3);
for i=1:len
    if(i<4623||i>9885)
    velMc=0; 
    velkf=0;
    elseif((i>index(2)&&i<index(3))||(i>index(4)&&i<index(5))||(i>index(6)&&i<index(7))||(i>index(8)&&i<index(9))||(i>index(10)&&i<index(11))||(i>index(12)&&i<index(13))||(i>index(14)&&i<index(15))||(i>index(16)&&i<index(17))||(i>index(18)&&i<index(19)))
    velMc=0;
    velkf=0;
    % update segment
    else
    velMc=velMc+accGMc(i,:)/fs;
    velkf=velkf+accGkf(i,:)/fs;
    VELMC(i,:)=velMc;
    VELKF(i,:)=velkf;
    end
end

% handle the data again by zvc
deltaMCV=zeros(len,3);
deltaKFV=zeros(len,3);
for j=1:10
   m=index(2*j)-index(2*j-1);
   delta_mcv=VELMC(index(2*j),:)/(index(2*j)-index(2*j-1));
   delta_kfv=VELKF(index(2*j),:)/(index(2*j)-index(2*j-1));
   for k=1:m
       deltaMCV(index(2*j-1)+k,:)=delta_mcv*k;
       deltaKFV(index(2*j-1)+k,:)=delta_kfv*k;
   end
end
% correct the data
VELKF_C=zeros(len,3);
VELMC_C=zeros(len,3);
for i=1:len
    VELKF_C(i,:)=VELKF(i,:)-deltaKFV(i,:);
    VELMC_C(i,:)=VELMC(i,:)-deltaMCV(i,:);
end

posMc=zeros(1,3);
posKf=zeros(1,3);
for i=1:len
    posMc=posMc+VELMC_C(i,:)./fs;
    posKf=posKf+VELKF_C(i,:)./fs;
    POSMC(i,:)=posMc;
    POSKF(i,:)=posKf;
end

%% give true position of foot
POS_TRUE=nan(len,3);
pos_temp=[53.1,0.254,0;167.1,-2.8,0;287.8,-2.8,0;408.4,-4.3,0;530.4,-6.6,0;650.5,-4.3,0;770.4,-0.8,0;894.6,-2.8,0;1018.8,-0.76,0;1136.1,1.1,0];
pos_temp=pos_temp./100;
pos=zeros(10,3);
pos(:,2)=pos_temp(:,1);
pos(:,1)=pos_temp(:,2);
index_new=[index,index(end)+200];
for j=1:10
   m=index_new(2*j+1)-index(2*j);
   for k=1:m
       POS_TRUE(index_new(2*j)+k,:)=pos(j,:);
   end
end
% obtain discrete foot position
poskf=zeros(10,3);
posmckf=zeros(10,3);
for j=1:10
    poskf(j,:)=POSKF(index(2*j)+1,:);
    posmckf(j,:)=POSMC(index(2*j)+1,:);
end
pos_=zeros(10,3);
poskf_=zeros(10,3);
posmckf_=zeros(10,3);
% pos poskf posmckf
for j=1:10
    if(j==1)
        pos_(j,:)=pos(j,:);
        poskf_(j,:)=poskf(j,:);
        posmckf_(j,:)=posmckf(j,:);
    else
        pos_(j,:)=pos(j,:)-pos(j-1,:);
        poskf_(j,:)=poskf(j,:)-poskf(j-1,:);
        posmckf_(j,:)=posmckf(j,:)-posmckf(j-1,:);
    end
end
% stride position error
pos_kf_error=abs(poskf_-pos_);
pos_mckf_error=abs(posmckf_-pos_);
J_eskf=rms(pos_kf_error);
J_mckf=rms(pos_mckf_error);

J_eskf_max=max(pos_kf_error);
J_mceskf_max=max(pos_mckf_error);

figure
x1=subplot(3,1,1);
hold on
plot(time,POSKF(:,1),'-.b',time,POSMC(:,1),'--black',time,POS_TRUE(:,1),'r','LineWidth',2);
legend('ESKF','CMC-ESKF','Footprint','Interpreter','latex')
xlabel('Time(s)')
ylabel('Position (m)')
title('Position on X axis')
set(gca,'FontSize',16)
axis([10.5 27 -1 1])
x2=subplot(3,1,2);
hold on
plot(time,POSKF(:,2),'-.b',time,POSMC(:,2),'--black',time,POS_TRUE(:,2),'r','LineWidth',2);
legend('ESKF','CMC-ESKF','Footprint','Interpreter','latex')
xlabel('Time(s)')
ylabel('Position (m)')
title('Position on Y axis')
set(gca,'FontSize',16)
axis([10.5 27 -1 12])
x3=subplot(3,1,3);
hold on
plot(time,-POSKF(:,3),'-.b',time,-POSMC(:,3),'--black',time,-POS_TRUE(:,3),'r','LineWidth',2);
legend('ESKF','CMC-ESKF','Footprint','Interpreter','latex')
xlabel('Time(s)')
ylabel('Position (m)')
title('Position on Z axis')
set(gca,'FontSize',16)
linkaxes([x1,x2,x3],'x');
axis([10.5 27 -1 1])



figure
x1=subplot(2,1,1);
hold on
plot(time,POSKF(:,1),'--b',time,POSMC(:,1),'--black',time,POS_TRUE(:,1),'r','LineWidth',3);
hold on
plot(time,POS_TRUE(:,1),'r','LineWidth',3);
legend('ESKF','CMC-ESKF','Footprint','Interpreter','latex')
xlabel('Time(s)')
ylabel('Position (m)')
title('Position on x axis')
set(gca,'FontSize',26)
axis([10.5 27 -1 1])
x2=subplot(2,1,2);
hold on
plot(time,POSKF(:,2),'--b',time,POSMC(:,2),'--black',time,POS_TRUE(:,2),'r','LineWidth',3);
hold on
plot(time,POS_TRUE(:,2),'r','LineWidth',3);
legend('ESKF','CMC-ESKF','Footprint','Interpreter','latex')
xlabel('Time(s)')
ylabel('Position (m)')
title('Position on y axis')
linkaxes([x1,x2],'x');
set(gca,'FontSize',26)
axis([10.5 27 -1 13])


figure
x1=subplot(2,1,1);
hold on;
plot(time,elu(:,3),'red',time,eluMc(:,3),'--black','LineWidth',2);
xlabel('Time(s)')
ylabel('Angle(deg)')
title('Roll angle')
legend('ESKF','CMC-ESKF','Interpreter','latex')
set(gca,'FontSize',26)
x2=subplot(2,1,2);
hold on
plot(time,elu(:,2),'red',time,eluMc(:,2),'--black','LineWidth',2);
xlabel('Time(s)')
ylabel('Angle(deg)')
title('Pitch angle')
legend('ESKF','CMC-ESKF','Interpreter','latex')
set(gca,'FontSize',26)
linkaxes([x1,x2],'x');
axis([10 28 -20 20])




end