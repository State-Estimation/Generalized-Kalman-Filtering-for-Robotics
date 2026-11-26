function CMCKF()

% this is a compact maximum correntropy fucntion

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

sigma_p=[10^4 10^4]';
sigma_r=[5]';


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
    % 
    cnt=1;
    num=1;
    while(num>0)
        %    
        X_tlast=X_;
        br = chol(R,'lower') ;
        z_=[z(:,i)];
        dr= br\z_;

        wr= inv(br)*H*X_tlast;
        er=dr-wr;
        % 
        Cy=diag(exp(-er.*er./(2*sigma_r.*sigma_r)));
        for kk=1:1
            if(Cy(kk,kk)<10^(-8))
                Cy(kk,kk)=10^(-8);
            end
        end
        P_1=P_;
        R_1=br/Cy*br';
        
        if(norm(er)<4)
        K_1=P_1*H'/(H*P_1*H'+R_1);    
        else
        K_1=P_1*H'/(H*P_1*H'+R_1);
        K_1(2)=0.99;
        end
        K_1=P_1*H'/(H*P_1*H'+R_1);

        %X_t=X_+K_1*(z(:,i)-H*X_); 
        X_t=X_+K_1*(z_-H*X_);
        num=num-1;
        
    end 
        P=(eye(2)-K_1*H)*P_1;
        X=X_t;
        state(i,:)=X';
        
        ER(i,:)=er;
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

% t=0:T:T*(len*n-1);
% figure
% subplot(2,1,1)
% plot(t,error.v1,'Linewidth',2)
% legend('vel')
% set(gca,'FontSize',20)
% subplot(2,1,2)
% plot(t,error.a1,'Linewidth',2)
% legend('acc')
% set(gca,'FontSize',20)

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


end