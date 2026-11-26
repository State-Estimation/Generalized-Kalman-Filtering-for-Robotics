function MKMCKF2()

clear all
% Multi-Kernel Maximum Correntropy Kalman Filter: example 2
% Multi-kernel correntropy Kalman filter with unknown input disturbance
T=0.1;
tic
for n=1:2
% 
signal=signalGeneration2(T); %x_1 is the velocity, x_2 is the acceleration 
%% Kalman filter
Q=[0.01, 0; 0 ,0.01];
R=[0.04];
Phi=[1,0;T,1];    %
H=[0,1];
P=[0.01 0 ; 0,0.01];

sigma_p=[1.5 100000]';
sigma_r=[10000]';

z=[signal.v_n];
% initialization
len=length(signal.v_n);
X=[0;1];

for i=1:len
    %%
    % state prediction 
    X_=Phi*X;
    % prediction covariance
    P_=Phi*P*Phi'+Q;
    %%
    cnt=5;
    num=5;
    while(num>0)
        bp = chol(P_,'lower') ;
        br = chol(R,'lower') ;
        dp= bp\X_;
        dr= br\z(:,i);
        % 
        if(num==cnt)
          X_tlast=X_; 
        else  
          X_tlast=X_t; 
        end
        wp= bp\X_tlast;
        wr= inv(br)*H*X_tlast;
        ep=dp-wp;
        er=dr-wr;
        % 
        Cx_array=exp(-ep.*ep./(2*sigma_p.*sigma_p));
        Cy_array=exp(-er.*er./(2*sigma_r.*sigma_r));
        for kk=1:2
            if(Cx_array(kk))<0.00001
                Cx_array(kk)=0.00001;
                num=1;
            end
        end
        for kk=1:1
            if(Cy_array(kk))<0.00001
                Cy_array(kk)=0.00001;
                num=1;
            end
        end
        Cx=diag(Cx_array);
        Cy=diag(Cy_array);
        
        R_1=br/Cy*br';
        P_1=bp/Cx*bp';
        K_1=P_1*H'/(H*P_1*H'+R_1);
        
        X_t=X_+K_1*(z(:,i)-H*X_); 
        num=num-1;
        
        xe(cnt-num,i)=norm(X_t-X_tlast)/(norm(X_tlast));
        
        if(xe(cnt-num,i)<0.0001)
            break
        end
        
    end 
        P=(eye(2)-K_1*H)*P_1;
        X=X_t;
        state(i,:)=X';
        Trace(i)=trace(P_1);
        iteration(i)=cnt-num;
end

    error.v(n,:)=state(:,2)-signal.v';
    error.a(n,:)=state(:,1)-signal.a';
    error.iter(n,:)=iteration';
   
    error.v_esti(n,:)=state(:,2);
    error.v_true(n,:)=signal.v';
    error.a_esti(n,:)=state(:,1);
    error.a_true(n,:)=signal.a';
    
    error.trace(n,:)=Trace';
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