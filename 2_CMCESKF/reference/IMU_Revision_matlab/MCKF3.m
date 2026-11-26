function MCKF3()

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

sigma_p=[5 5]';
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
    cnt=5;
    num=5;
    while(num>0)
         % 
        if(num==cnt)
          X_tlast=X_; 
        else  
          X_tlast=X_t; 
        end
        bp = chol(P_,'lower') ;
        br = chol(R,'lower') ;
        dp= bp\X_;
        z_=[z(:,i)];
        dr= br\z_;

        wp= bp\X_tlast;
        wr= inv(br)*H*X_tlast;
        ep=dp-wp;
        er=dr-wr;
        % ¸üÕý P_ and R
        Cx=diag(exp(-ep.*ep./(2*sigma_p.*sigma_p)));
        Cy=diag(exp(-er.*er./(2*sigma_r.*sigma_r)));
        for kk=1:1
            if(Cy(kk,kk)<0.00001)
                Cy(kk,kk)=0.00001;
                num=1;
            end
        end
        for kk=1:2
            if(Cx(kk,kk)<0.00001)
                Cx(kk,kk)=0.00001;
                num=1;
            end   
        end
        R_1=br/Cy*br';
        P_1=bp/Cx*bp';
        K_1=P_1*H'/(H*P_1*H'+R_1);
        % obtain the new measurement
        
        %X_t=X_+K_1*(z(:,i)-H*X_); 
        X_t=X_+K_1*(z_-H*X_);
        num=num-1;
        
        xe(cnt-num,i)=norm(X_t-X_tlast)/(norm(X_tlast));
        
        if(xe(cnt-num,i)<0.00001)
            break
        end
        
        threshold(cnt-num,i)=xe(cnt-num,i);
    end 
        P=(eye(2)-K_1*H)*P_1;
        X=X_t;
        state(i,:)=X';
        iteration(i)=cnt-num;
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





IMU_MCKF=error;
save IMU_MCKF.mat IMU_MCKF

end