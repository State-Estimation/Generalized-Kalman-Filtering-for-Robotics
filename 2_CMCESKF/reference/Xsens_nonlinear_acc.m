%% Start of script
close all;                          % close all figures
clear;                              % clear all variables
clc;                                % clear the command terminal
addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\data\hammer');
addpath('D:\PhD\Study&Research\research\CMC-IMU\Github\IMU\senior');
% load('hammer1.mat');
% IMU=hammer1;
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

acce_m=acce(3510:6900,:);
gyro_m=gyro(3510:6900,:);
acce_m=[acce_m;acce_m];
gyro_m=[gyro_m;gyro_m];
len=length(gyro_m);
acce_true=zeros(len,3);

len_m=length(acce_m);
time=0:1/fs:(len_m-1)/fs;

% add noise to z axis
index=0:1:2000;
acc_n=10*sin(1/100*pi*index);

acce_m_n=acce_m;
acce_true_n=acce_true;
for i=1:2001
    acce_m_n(100+index(i),2)=acce_m(100+index(i),2)+acc_n(i);
    acce_true_n(100+index(i),2)=acce_true(100+index(i),2)+acc_n(i);
end

% plot sensor data
figure('Name', 'Sensor Data');
x(1) = subplot(2,1,1);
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
x(2) = subplot(2,1,2);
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


%% ¦Ç=0.3
data_n=orientation_estimation_fun_rotate_general(acce_m_n,gyro_m,fs,1,0.3);
elu_n=data_n.elu;
off_n=data_n.offset;

accS_n=data_n.accS;
accG_n=[];
for i=1:len
    dcm = angle2dcm(0, elu_n(i,2)/180*pi, elu_n(i,3)/180*pi,'ZYX' );
    accG_n(i,:)=dcm'*accS_n(i,:)';
end

%% ¦Ç=0.5
data_n1=orientation_estimation_fun_rotate_general(acce_m_n,gyro_m,fs,1,0.5);
elu_n1=data_n1.elu;
off_n1=data_n1.offset;

accS_n1=data_n1.accS;
accG_n1=[];
for i=1:len
    dcm = angle2dcm(0, elu_n1(i,2)/180*pi, elu_n1(i,3)/180*pi,'ZYX' );
    accG_n1(i,:)=dcm'*accS_n1(i,:)';
end

%% ¦Ç=0.8
data_n2=orientation_estimation_fun_rotate_general(acce_m_n,gyro_m,fs,1,0.8);
elu_n2=data_n2.elu;
off_n2=data_n2.offset;

accS_n2=data_n2.accS;
accG_n2=[];
for i=1:len
    dcm = angle2dcm(0, elu_n2(i,2)/180*pi, elu_n2(i,3)/180*pi,'ZYX' );
    accG_n2(i,:)=dcm'*accS_n2(i,:)';
end


figure
x1=subplot(3,1,2);
hold on
plot(time,off_n(:,1),'r',time,off_n1(:,1),'--black',time,off_n2(:,1),'-.blue','LineWidth',2);
xlabel('Time (s)');
ylabel('Angular rate (rad/s)');
legend('¦Ç=0.3','¦Ç=0.5','¦Ç=0.8')
title('X Axis Gyroscope Offset Error')
set(gca,'FontSize',20)
x2=subplot(3,1,3);
hold on
plot(time,-accG_n(:,2)-acce_true_n(:,2),'r',time,-accG_n1(:,2)-acce_true_n(:,2),'--black',time,-accG_n2(:,2)-acce_true_n(:,2),'-.blue','LineWidth',2);
xlabel('Time (s)');
ylabel('Acc (m/s*s)');
legend('¦Ç=0.3','¦Ç=0.5','¦Ç=0.8')
title('Y Axis Acceleration Error')
set(gca,'FontSize',20)
x3=subplot(3,1,1);
hold on
plot(time,elu_n(:,3)+0.4,'r',time,elu_n1(:,3)+0.4,'--black',time,elu_n2(:,3)+0.4,'-.blue','LineWidth',2);
legend('¦Ç=0.3','¦Ç=0.5','¦Ç=0.8')
xlabel('Time (s)');
ylabel('Angle(deg)')
title('X Axis Angle Error')
set(gca,'FontSize',20)
linkaxes([x1,x2,x3],'x');
axis([0 18 -10 18])



%% 0.5R
data_n=orientation_estimation_fun_rotate_general(acce_m_n,gyro_m,fs,0.5,0.5);
elu_n=data_n.elu;
off_n=data_n.offset;

accS_n=data_n.accS;
accG_n=[];
for i=1:len
    dcm = angle2dcm(0, elu_n(i,2)/180*pi, elu_n(i,3)/180*pi,'ZYX' );
    accG_n(i,:)=dcm'*accS_n(i,:)';
end

%% R
data_n1=orientation_estimation_fun_rotate_general(acce_m_n,gyro_m,fs,1,0.5);
elu_n1=data_n1.elu;
off_n1=data_n1.offset;

accS_n1=data_n1.accS;
accG_n1=[];
for i=1:len
    dcm = angle2dcm(0, elu_n1(i,2)/180*pi, elu_n1(i,3)/180*pi,'ZYX' );
    accG_n1(i,:)=dcm'*accS_n1(i,:)';
end

%% 2R
data_n2=orientation_estimation_fun_rotate_general(acce_m_n,gyro_m,fs,2,0.5);
elu_n2=data_n2.elu;
off_n2=data_n2.offset;

accS_n2=data_n2.accS;
accG_n2=[];
for i=1:len
    dcm = angle2dcm(0, elu_n2(i,2)/180*pi, elu_n2(i,3)/180*pi,'ZYX' );
    accG_n2(i,:)=dcm'*accS_n2(i,:)';
end




%% mckf zyx with constraint
dataMc=orientation_estimation_mcc_fun_rotate_general_mod1(acce_m_n,gyro_m,fs,1,0.5,0.5);
elumc=dataMc.elu;
off_mc=dataMc.offset;

% obtain accG
accSmc=dataMc.accS;
accGmc=[];
for i=1:len
    dcm = angle2dcm(0, elumc(i,2)/180*pi, elumc(i,3)/180*pi,'ZYX' );
    accGmc(i,:)=dcm'*accSmc(i,:)';
end
figure
x1=subplot(3,1,2);
hold on
plot(time,off_n(:,1),'r',time,off_mc(:,1),'--black','LineWidth',2);
xlabel('Time (s)');
ylabel('Angular rate (rad/s)');
legend('ESKF ¦Ç=0.3','CMC-ESKF ¦Ç=0.3')
title('X Axis Gyroscope Offset Error')
set(gca,'FontSize',20)
x2=subplot(3,1,3);
hold on
plot(time,-accG_n(:,2)-acce_true_n(:,2),'r',time,-accGmc(:,2)-acce_true_n(:,2),'--black','LineWidth',2);
xlabel('Time (s)');
ylabel('Acc (m/s*s)');
legend('ESKF ¦Ç=0.3','CMC-ESKF ¦Ç=0.3')
title('Y Axis Acceleration Error')
set(gca,'FontSize',20)
x3=subplot(3,1,1);
hold on
plot(time,elu_n(:,3)+0.4,'r',time,elumc(:,3)+0.4,'--black','LineWidth',2);
legend('ESKF ¦Ç=0.3','CMC-ESKF ¦Ç=0.3')
xlabel('Time (s)');
ylabel('Angle(deg)')
title('X Axis Angle Error')
set(gca,'FontSize',20)
linkaxes([x1,x2,x3],'x');
axis([0 18 -10 18])


figure
x1=subplot(3,1,2);
hold on
plot(time,off_n(:,1),'r',time,off_n1(:,1),'--black',time,off_n2(:,1),'-.blue',time,off_mc(:,1),'black','LineWidth',2);
xlabel('Time (s)');
ylabel('Angular rate (rad/s)');
l1=legend('ESKF($\eta=0.3$)','ESKF($\eta=0.5$)','ESKF($\eta=0.8$)','CMC-ESKF($\eta=0.3$)','Interpreter','latex');
set(l1,'FontSize',14)
title('Gyroscope offset error in x axis')
set(gca,'FontSize',20)
x2=subplot(3,1,3);
hold on
plot(time,-accG_n(:,2)-acce_true_n(:,2),'r',time,-accG_n1(:,2)-acce_true_n(:,2),'--black',time,-accG_n2(:,2)-acce_true_n(:,2),'-.blue',time,-accGmc(:,2)-acce_true_n(:,2),'black','LineWidth',2);
xlabel('Time (s)');
ylabel('Acc (m/s*s)');
l2=legend('ESKF($\eta=0.3$)','ESKF($\eta=0.5$)','ESKF($\eta=0.8$)','CMC-ESKF($\eta=0.3$)','Interpreter','latex');
set(l2,'FontSize',14)
title('Acceleration error in y axis')
set(gca,'FontSize',20)
x3=subplot(3,1,1);
hold on
plot(time,elu_n(:,3)+0.4,'r',time,elu_n1(:,3)+0.4,'--black',time,elu_n2(:,3)+0.4,'-.blue',time,elumc(:,3)+0.4,'black','LineWidth',2);
l3=legend('ESKF($\eta=0.3$)','ESKF($\eta=0.5$)','ESKF($\eta=0.8$)','CMC-ESKF($\eta=0.3$)','Interpreter','latex');
set(l3,'FontSize',14)
xlabel('Time (s)');
ylabel('Angle(deg)')
title('Angle error in x axis')
set(gca,'FontSize',20)
linkaxes([x1,x2,x3],'x');
axis([0 18 -10 18])

