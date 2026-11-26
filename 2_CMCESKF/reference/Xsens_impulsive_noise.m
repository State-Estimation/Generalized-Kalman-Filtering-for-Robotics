function Xsens_impulsive_noise()

%% Start of script
close all;                          % close all figures
clear;                              % clear all variables
clc;                                % clear the command terminal
addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\data\hammer');
addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\senior');
% include quaternion library
load('hammer2.mat');
IMU=hammer2;
Accelerometer=IMU.Acceleration;
Gyroscope=IMU.Gyroscope;
fs=IMU.fs;

%%  data
Accelerometer=-Accelerometer;
R=eye(3);
acce=R*Accelerometer';
gyro=R*Gyroscope';
acce=acce';
gyro=gyro';
% obtain data from [3510 6900]
acce_m=acce(3510:6900,:);
gyro_m=gyro(3510:6900,:);
acce_m=[acce_m;acce_m];
gyro_m=[gyro_m;gyro_m];

len_m=length(acce_m);
time=0:1/fs:(len_m-1)/fs;

% add noise to y axis
index=[2001,4001];
noise_amp=[5,5];

acce_m_n=acce_m;
len=length(acce_m);
acce_true=zeros(len,3);
acce_true_n=acce_true;
for i=1:2
    if(i==1)
    acce_m_n(index(i),2)=acce_m(index(i),2)+noise_amp(i);
    acce_m_n(index(i)+1,2)=acce_m(index(i)+1,2)-noise_amp(i);
    acce_true_n(index(i),2)=acce_true(index(i),2)+noise_amp(i);
    acce_true_n(index(i)+1,2)=acce_true(index(i)+1,2)-noise_amp(i);
    else
    acce_m_n(index(i),2)=acce_m(index(i),2)+noise_amp(i);
    acce_true_n(index(i),2)=acce_true(index(i),2)+noise_amp(i);
    end
end


% x = tiledlayout(2,1,'TileSpacing','Compact','Padding','Compact');
% % 1
% x(1)=nexttile;
% hold on;
% plot(time, gyro_m(:,1), '--r','LineWidth',2);
% plot(time, gyro_m(:,2), '-.black','LineWidth',2);
% plot(time, gyro_m(:,3), 'blue','LineWidth',2);
% legend('X', 'Y', 'Z');
% xlabel('Time (s)');
% ylabel('Angular rate (rad/s)');
% title('Gyroscope');
% set(gca,'FontSize',26);
% hold off;
% % 2
% x(2)=nexttile;
% hold on;
% plot(time, acce_m_n(:,1), '--red','LineWidth',2);
% plot(time, acce_m_n(:,2), '-.black','LineWidth',2);
% plot(time, acce_m_n(:,3), 'blue','LineWidth',2);
% legend('X', 'Y', 'Z');
% xlabel('Time (s)');
% ylabel('Acceleration (m/s*s)');
% title('Accelerometer');
% set(gca,'FontSize',26);
% hold off;
% linkaxes(x,'x')
% axis([0 18 -11 11])

figure
x(1)=subplot(2,1,1);
hold on;
plot(time, gyro_m(:,1), '--r','LineWidth',2);
plot(time, gyro_m(:,2), '-.black','LineWidth',2);
plot(time, gyro_m(:,3), 'blue','LineWidth',2);
legend('X', 'Y', 'Z');
xlabel('Time (s)');
ylabel('Angular rate (rad/s)');
title('Gyroscope');
set(gca,'FontSize',26);
hold off;
% 2
x(2)=subplot(2,1,2);
hold on;
plot(time, acce_m_n(:,1), '--red','LineWidth',2);
plot(time, acce_m_n(:,2), '-.black','LineWidth',2);
plot(time, acce_m_n(:,3), 'blue','LineWidth',2);
legend('X', 'Y', 'Z');
xlabel('Time (s)');
ylabel('Acceleration (m/s*s)');
title('Accelerometer');
set(gca,'FontSize',26);
hold off;
linkaxes(x,'x')
axis([0 18 -11 11])


%% with impulsive noise 
data_n=orientation_estimation_fun_rotate_general(acce_m_n,gyro_m,fs,0.25,0.3);
elu_n=data_n.elu;
off_n=data_n.offset;

accS_n=data_n.accS;
accG_n=[];
for i=1:len
    dcm = angle2dcm(0, elu_n(i,2)/180*pi, elu_n(i,3)/180*pi,'ZYX' );
    accG_n(i,:)=dcm'*accS_n(i,:)';
end

data_n1=orientation_estimation_fun_rotate_general(acce_m_n,gyro_m,fs,0.5,0.3);
elu_n1=data_n1.elu;
off_n1=data_n1.offset;

accS_n1=data_n1.accS;
accG_n1=[];
for i=1:len
    dcm = angle2dcm(0, elu_n1(i,2)/180*pi, elu_n1(i,3)/180*pi,'ZYX' );
    accG_n1(i,:)=dcm'*accS_n1(i,:)';
end

data_n2=orientation_estimation_fun_rotate_general(acce_m_n,gyro_m,fs,1,0.3);
elu_n2=data_n2.elu;
off_n2=data_n2.offset;

accS_n2=data_n2.accS;
accG_n2=[];
for i=1:len
    dcm = angle2dcm(0, elu_n2(i,2)/180*pi, elu_n2(i,3)/180*pi,'ZYX' );
    accG_n2(i,:)=dcm'*accS_n2(i,:)';
end



%% mckf zyx
dataMc=orientation_estimation_mcc_fun_rotate_general_mod1(acce_m_n,gyro_m,fs,0.5,0.3,10);
elumc=dataMc.elu;
off_mc=dataMc.offset;

% obtain accG
accSmc=dataMc.accS;
accGmc=[];
for i=1:len
    dcm = angle2dcm(0, elumc(i,2)/180*pi, elumc(i,3)/180*pi,'ZYX' );
    accGmc(i,:)=dcm'*accSmc(i,:)';
end

% 
% tiledlayout(2,1,'TileSpacing','Compact','Padding','Compact');
% x1=nexttile;
% pos1=get(x1,'Position');
% hold on
% plot(time,elu_n(:,3)+0.43,'red',time,elu_n1(:,3)+0.43,'--black',time,elu_n2(:,3)+0.43,'-.blue',time,elumc(:,3)+0.4+0.03,'green','LineWidth',3);
% lg1=legend('$ESKF(0.25R_z)$','$ESKF(0.5R_z)$','$ESKF(R_z)$','$CMC-ESKF(0.5R_z)$','Interpreter','latex');
% set(lg1,'FontSize',20)
% xlabel('Time (s)');
% ylabel('Angle(deg)')
% title('X axis angle error')
% set(gca,'FontSize',26)
% 
% x2=nexttile;
% pos2=get(x2,'Position');
% hold on
% plot(time,off_n(:,1)-0.001,'red',time,off_n1(:,1)-0.001,'--black',time,off_n2(:,1)-0.001,'-.blue',time,off_mc(:,1)-0.001,'green','LineWidth',3);
% xlabel('Time (s)');
% ylabel('Angular rate (rad/s)');
% lg2=legend('$ESKF(0.25R_z)$','$ESKF(0.5R_z)$','$ESKF(R_z)$','$CMC-ESKF(0.5R_z)$','Interpreter','latex');
% set(lg2,'FontSize',20)
% title('X axis gyroscope offset error')
% set(gca,'FontSize',26)
% linkaxes([x1,x2],'x');


figure
x1=subplot(2,1,1);
hold on
plot(time,elu_n(:,3)+0.43,'red',time,elu_n1(:,3)+0.43,'--black',time,elu_n2(:,3)+0.43,'-.blue',time,elumc(:,3)+0.4+0.03,'green','LineWidth',3);
lg1=legend('$ESKF(0.25R_z)$','$ESKF(0.5R_z)$','$ESKF(R_z)$','$CMC-ESKF(0.5R_z)$','Interpreter','latex');
set(lg1,'FontSize',20)
xlabel('Time (s)');
ylabel('Angle(deg)')
title('X axis angle error')
set(gca,'FontSize',26)
x2=subplot(2,1,2);
hold on
plot(time,off_n(:,1)-0.001,'red',time,off_n1(:,1)-0.001,'--black',time,off_n2(:,1)-0.001,'-.blue',time,off_mc(:,1)-0.001,'green','LineWidth',3);
xlabel('Time (s)');
ylabel('Angular rate (rad/s)');
lg2=legend('$ESKF(0.25R_z)$','$ESKF(0.5R_z)$','$ESKF(R_z)$','$CMC-ESKF(0.5R_z)$','Interpreter','latex');
set(lg2,'FontSize',20)
title('X axis gyroscope offset error')
set(gca,'FontSize',26)



end