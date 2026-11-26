function imp_ext_sim()

% this is a function to simulate the pefromance of GD, ESKF, and CMC-ESKF
% with impulsive noises and external acceleration.

close all;                          % close all figures
clear;                              % clear all variables
clc;  

addpath('../algorithm');
addpath('../data/hammer');

load('hammer2.mat');

IMU=hammer2;
Accelerometer=IMU.Acceleration;
Gyroscope=IMU.Gyroscope;
fs=IMU.fs;

%%  data
Accelerometer=-Accelerometer;
acce=Accelerometer;
gyro=Gyroscope;

acce_m=acce(3600:6800,:);
gyro_m=gyro(3600:6800,:);
acce_m=[acce_m;acce_m];
gyro_m=[gyro_m;gyro_m];

len_m=length(acce_m);
time=0:1/fs:(len_m-1)/fs;



acce_m_n=acce_m;
acce_t=zeros(len_m,3);
% add noise to y axis
for i=1:len_m
    if(i==500)
        acce_m_n(i,2)=acce_m_n(i,2)+10;
        acce_t(i,2)=10;
    elseif(i>2000&&i<3200)
        t=(i-4000)/fs;
        d=4*sin(2*pi*1*t);
        acce_m_n(i,2)=acce_m_n(i,2)+d;
        acce_t(i,2)=d;
    end
end

% plot signals


figure
x(1)=subplot(2,1,1);
hold on;
plot(time, gyro_m(:,1), '--r','LineWidth',2);
plot(time, gyro_m(:,2), '-.black','LineWidth',2);
plot(time, gyro_m(:,3), 'blue','LineWidth',2);
lg1=legend('X', 'Y', 'Z','interpreter','latex');
set(lg1,'FontSize',20)
ylabel('${y_{G,k}}$(${rad/s}$)','interpreter','latex');
title('Gyroscope','interpreter','latex');
set(gca,'FontSize',24);
hold off;
axis([0 16.5 -0.02 0.02])
xticks([])

% 2
x(2)=subplot(2,1,2);
hold on;
plot(time, acce_m_n(:,1), '--red','LineWidth',2);
plot(time, acce_m_n(:,2), '-.black','LineWidth',2);
plot(time, acce_m_n(:,3), 'blue','LineWidth',2);
lg2=legend('X', 'Y', 'Z','interpreter','latex');
xlabel('time(s)','interpreter','latex');
ylabel('$y_{A,k}$($m/s^{2}$)','interpreter','latex');
set(lg2,'FontSize',20)
title('Accelerometer','interpreter','latex');
set(gca,'FontSize',24);
hold off;
linkaxes(x,'x')
axis([0 16 -6 11])

%% GD method
addpath('../algorithm/madgwick_algorithm_matlab');      % include quaternion library
addpath('../algorithm/madgwick_algorithm_matlab/quaternion_library');      % include quaternion library

AHRS = MadgwickAHRS('SamplePeriod', 1/fs, 'Beta', 0.03);
len=length(gyro_m);
time=0:1/fs:1/fs*(len-1);
quat = zeros(length(time), 4);
for t = 1:length(time)
    AHRS.UpdateIMU(gyro_m(t,:), acce_m_n(t,:));	% gyroscope units must be radians
    quat(t, :) = AHRS.Quaternion;
end

% Plot algorithm output as Euler angles
for i=1:length(quat)
Quat(i)=quaternion(quat(i,1),quat(i,2),quat(i,3),quat(i,4));
end
euler=eulerd(Quat,'ZXY','frame');


%% ESKF 
R=1;
ESKF_4R=orientation_estimation(acce_m_n,gyro_m,fs,4*R,0.3);
euler_ahrs_4R=eulerd(ESKF_4R.Quat,'ZXY','frame');
ESKF_2R=orientation_estimation(acce_m_n,gyro_m,fs,2*R,0.3);
euler_ahrs_2R=eulerd(ESKF_2R.Quat,'ZXY','frame');
ESKF_R=orientation_estimation(acce_m_n,gyro_m,fs,R,0.3);
euler_ahrs_R=eulerd(ESKF_R.Quat,'ZXY','frame');


%% MCESKF
sigma=0.3;
MCESKF=orientation_estimation_mcc_1(acce_m_n,gyro_m,fs,1,0.3,sigma);
euler_mc=eulerd(MCESKF.Quat,'ZXY','frame');


%% CMCESKF
sigma=0.3;
CMCESKF=orientation_estimation_mcc_2(acce_m_n,gyro_m,fs,1,0.3,sigma);
euler_cmc=eulerd(CMCESKF.Quat,'ZXY','frame');


offset=0.43;
figure
plot(time,euler(:,2)+offset,'--red','LineWidth',1.5)
hold on
plot(time,euler_ahrs_4R(:,2)+offset,'--black','LineWidth',1.5)
plot(time,euler_ahrs_2R(:,2)+offset,'green','LineWidth',1.5)
plot(time,euler_ahrs_R(:,2)+offset,'blue','LineWidth',1.5)
plot(time,euler_mc(:,2)+offset,'c','LineWidth',1)
plot(time,euler_cmc(:,2)+offset,'red','LineWidth',1.5)

set(gca,'FontSize',20)
%lg=legend('GD','ESKF($4R_{z}$)','ESKF($2R_{z}$)','ESKF($R_{z}$)','CMC($R_{z}$)','interpreter','latex');
lg=legend('GD','ESKF($4R_{z}$)','ESKF($2R_{z}$)','ESKF($R_{z}$)','MCKF($R_{z}$)','CMC($R_{z}$)','interpreter','latex');
set(lg, 'FontSize',16)
xlabel('time(s)','interpreter','latex')
ylabel('pitch error($\deg$)','interpreter','latex')
axis([0 16 -6 8])


%% acceleration estimation

accS_n=ESKF_4R.accS;
accG_n_4R=[];
for i=1:len
    dcm = angle2dcm(pi, euler_ahrs_4R(i,2)/180*pi, euler_ahrs_4R(i,3)/180*pi,'ZYX' );
    accG_n_4R(i,:)=dcm'*accS_n(i,:)';
end


accS_n=ESKF_2R.accS;
accG_n_2R=[];
for i=1:len
    dcm = angle2dcm(pi, euler_ahrs_2R(i,2)/180*pi, euler_ahrs_2R(i,3)/180*pi,'ZYX' );
    accG_n_2R(i,:)=dcm'*accS_n(i,:)';
end

accS_n=ESKF_R.accS;
accG_n_R=[];
for i=1:len
    dcm = angle2dcm(pi, euler_ahrs_R(i,2)/180*pi, euler_ahrs_R(i,3)/180*pi,'ZYX' );
    accG_n_R(i,:)=dcm'*accS_n(i,:)';
end

accS_n=MCESKF.accS;
accG_n_mc=[];
for i=1:len
    dcm = angle2dcm(pi, euler_mc(i,2)/180*pi, euler_mc(i,3)/180*pi,'ZYX' );
    accG_n_mc(i,:)=dcm'*accS_n(i,:)';
end


accS_n=CMCESKF.accS;
accG_n_cmc=[];
for i=1:len
    dcm = angle2dcm(pi, euler_cmc(i,2)/180*pi, euler_cmc(i,3)/180*pi,'ZYX' );
    accG_n_cmc(i,:)=dcm'*accS_n(i,:)';
end


acc_t=acce_t(:,2);
figure
hold on
plot(time,accG_n_4R(:,2)-acc_t,'--black','LineWidth',1)
plot(time,accG_n_2R(:,2)-acc_t,'green','LineWidth',1)
plot(time,accG_n_R(:,2)-acc_t,'blue','LineWidth',1)
plot(time,accG_n_mc(:,2)-acc_t,'--','Color',[1.00,0.00,1.00],'Marker','+','MarkerSize',4,'MarkerIndices',1:100:length(time),'LineWidth',1)
plot(time,accG_n_cmc(:,2)-acc_t,'red','LineWidth',1)
set(gca,'FontSize',16)
%lg=legend('ESKF($4R_{z}$)','ESKF($2R_{z}$)','ESKF($R_{z}$)','CMC($R_{z}$)','interpreter','latex');
lg=legend('ESKF($4R_{z}$)','ESKF($2R_{z}$)','ESKF($R_{z}$)','MCKF($R_{z}$)','CMC($R_{z}$)','interpreter','latex');
set(lg, 'FontSize',12)
xlabel('time(s)','interpreter','latex')
ylabel('acceleration error($\deg$)','interpreter','latex')
axis([0 16 -6 8])


figure
x1=subplot(2,1,1);
plot(time,euler(:,2)+offset,'--red','LineWidth',1.2)
hold on
plot(time,euler_ahrs_4R(:,2)+offset,'--black','LineWidth',1.2)
plot(time,euler_ahrs_2R(:,2)+offset,'green','LineWidth',1.2)
plot(time,euler_ahrs_R(:,2)+offset,'blue','LineWidth',1.2)
plot(time,euler_mc(:,2)+offset,'--','Color',[1.00,0.00,1.00],'Marker','+','MarkerSize',4,'MarkerIndices',1:100:length(time),'LineWidth',1.2)
plot(time,euler_cmc(:,2)+offset,'black','LineWidth',1.2)
set(gca,'FontSize',20)
lg1=legend('GD','ESKF($4R_{z}$)','ESKF($2R_{z}$)','ESKF($R_{z}$)','MCKF($R_{z}$)','CMKMC-ESKF($R_{z}$)','interpreter','latex');
set(lg1, 'FontSize',12)
ylabel('pitch error($\deg$)','interpreter','latex')
xticks([])
box on

x2=subplot(2,1,2);
hold on
plot(time,accG_n_4R(:,2)-acc_t,'--black','LineWidth',1.2)
plot(time,accG_n_2R(:,2)-acc_t,'green','LineWidth',1.2)
plot(time,accG_n_R(:,2)-acc_t,'blue','LineWidth',1.2)
plot(time,accG_n_mc(:,2)-acc_t,'--','Color',[1.00,0.00,1.00],'Marker','+','MarkerSize',4,'MarkerIndices',1:100:length(time),'LineWidth',1.2)
plot(time,accG_n_cmc(:,2)-acc_t,'black','LineWidth',1.2)
set(gca,'FontSize',20)
%lg2=legend('ESKF($4R_{z}$)','ESKF($2R_{z}$)','ESKF($R_{z}$)','CMC-ESKF($R_{z}$)','interpreter','latex');
lg2=legend('ESKF($4R_{z}$)','ESKF($2R_{z}$)','ESKF($R_{z}$)','MCKF($R_{z}$)','CMKMC-ESKF($R_{z}$)','interpreter','latex');
set(lg2, 'FontSize',12)
xlabel('time(s)','interpreter','latex')
ylabel('acc error($m/s^{2}$)','interpreter','latex')
linkaxes([x1,x2],'x')
axis([0 16 -10.1 5])
box on

end