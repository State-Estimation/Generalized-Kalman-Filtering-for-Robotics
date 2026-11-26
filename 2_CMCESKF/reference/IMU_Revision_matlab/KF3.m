function KF3()

clear all
T=0.1;
for n=1:1
signal=signalGeneration3(T);
%% Kalman filter
Q=[0.01, 0;0,0.01];
R=[0.04];

Phi=[1,0;0,0.8];    %
H=[1,1];

P=[0.01 0 ; 0,0.01];

z=[signal.v_n];
% initialization
len=length(signal.v_n);
X=[1;0];
for i=1:len
    %%
    % prediction 
    X_=Phi*X;
    % prediction covariance
    P_=Phi*P*Phi'+Q;
    %%
    K=P_*H'/(H*P_*H'+R);
    P=(eye(2)-K*H)*P_;
    X=X_+K*(z(:,i)-H*X_);
    
    state(i,:)=X';
    
    error.trace(n,i)=trace(P);

end

    error.v(n,:)=state(:,1)-signal.v';
    error.a(n,:)=state(:,2)-signal.a';
    
    error.v_esti(n,:)=state(:,1);
    error.v_true(n,:)=signal.v';
    error.a_esti(n,:)=state(:,2);
    error.a_true(n,:)=signal.a';
    
    error.v_m(n,:)=signal.v_n';
    
    
end



error.v1=reshape(error.v',[1,10^3*n]);
error.a1=reshape(error.a',[1,10^3*n]);

error.rmse_v=rms(error.v1);
error.rmse_a=rms(error.a1);

t=0:T:T*(len*n-1);
% figure
% subplot(2,1,1)
% plot(t,error.v1,'Linewidth',2)
% legend('vel')
% set(gca,'FontSize',20)
% subplot(2,1,2)
% plot(t,error.a1,'Linewidth',2)
% legend('d')
% set(gca,'FontSize',20)

% figure
% x1=subplot(2,1,1);
% plot(t,error.v1,'Linewidth',2)
% legend('vel')
% set(gca,'FontSize',20)
% x2=subplot(2,1,2);
% plot(t,error.a1,'Linewidth',2)
% legend('acc')
% set(gca,'FontSize',20)
% linkaxes([x1,x2],'x')


t_mean=0:0.1:(1000-1)*0.1;
figure
subplot(2,1,1)
plot(t_mean,mean(error.a_true,1),t_mean,mean(error.a_esti,1),'LineWidth',2)
legend('d true','d esti')
xlabel('time/s')
ylabel('vel/m/s')
set(gca,'FontSize',24)
subplot(2,1,2)
plot(t_mean,mean(error.a_true-error.a_esti,1),'LineWidth',2)
legend('d error')
xlabel('time/s')
ylabel('vel/m/s')
set(gca,'FontSize',24)
title('disturbance error')

figure
subplot(2,1,1)
plot(t_mean,mean(error.v_true,1),t_mean,mean(error.v_esti,1),'LineWidth',2)
legend('d true','d esti')
xlabel('time/s')
ylabel('vel/m/s')
set(gca,'FontSize',24)
title('velocity error')

subplot(2,1,2)
plot(t_mean,mean(error.v_true-error.v_esti,1),'LineWidth',2)
legend('d error')
xlabel('time/s')
ylabel('vel/m/s')
set(gca,'FontSize',24)


IMU_KF=error;
save IMU_KF.mat IMU_KF

end