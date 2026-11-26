function KF1()

clear all
T=0.1;
tic
for n=1:2
signal=signalGeneration1(T);
%% Kalman filter
Q=[0.01, 0; 0 ,0.01];
R=[0.04];

Phi=[1,T;0,1];    %
H=[1,0];

P=[0.01 0 ; 0,0.01];

z=[signal.v_n];
% initialization
len=length(signal.v);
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
end

    error.v(n,:)=state(:,1)-signal.v';
    error.a(n,:)=state(:,2)-signal.a';
    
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


figure
subplot(2,1,1)
hv=histogram(error.v1,'BinLimits',[-5,5],'BinWidth',0.05,'Normalization','pdf');
legend('vel')
set(gca,'FontSize',20)
subplot(2,1,2)
ha=histogram(error.a1,'BinLimits',[-50,50],'BinWidth',0.5,'Normalization','pdf');
legend('acc')
set(gca,'FontSize',20)

error.hv=hv;
error.ha=ha;

kf_error1=error;



end