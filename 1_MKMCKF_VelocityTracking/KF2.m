function KF2()

clear all
% example of Kalman filter with unknown input (or disturbance)
T=0.1;
tic
for n=1:2
signal=signalGeneration2(T);
%% Kalman filter
Q=[0.01, 0; 0 ,0.01];
R=[0.04];

Phi=[1,0;T,1];    %
H=[0,1]; % 
P=[0.01 0 ; 0,0.01];
z=[signal.v_n];
% initialization
len=length(signal.v_n);
X=[0;1]; % x1 is the acceleration, x2 is the velocity 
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
end

    error.v(n,:)=state(:,2)-signal.v';
    error.a(n,:)=state(:,1)-signal.a';
    error.v_esti(n,:)=state(:,2);
    error.v_true(n,:)=signal.v';
    error.a_esti(n,:)=state(:,1);
    error.a_true(n,:)=signal.a';
    
end
toc
error.v1=reshape(error.v',[1,10^3*n]);
error.a1=reshape(error.a',[1,10^3*n]);
error.rmse_v=rms(error.v1);
error.rmse_a=rms(error.a1);
t=0:T:T*(len*n-1);

figure
subplot(2,1,1)
plot(t,error.v1,'Linewidth',2)
legend('vel')
set(gca,'FontSize',20)
subplot(2,1,2)
plot(t,error.a1,'Linewidth',2)
legend('acc')
set(gca,'FontSize',20)


time=0:T:T*(len-1);
figure
plot(time,state(:,1),time,signal.a','Linewidth',2)
legend('acc esti','acc true')
set(gca,'FontSize',20)






end