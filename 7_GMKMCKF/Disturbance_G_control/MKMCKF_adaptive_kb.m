function MKMCKF_adaptive_kb()

clear all

%  This system dynamic is as follows
%  x=[d; \dot{\theta};\theta]
%  x_{k+1}=Phi x_{k} + F u_{k} +Gw_{k}
%  y_{k}= H x_{k}
 
m=0.1; k=0.1; b=1; T=0.01;
Phi=[1,0,0; T/m, 1- b/m*T, -k/m*T; 0, T, 1];
F=[0;T/m;0];
H=[0,0,1];

len=1000;
t=0:T:(len-1)*T;
theta=15*sin(2*pi*0.2*t);
theta_d=15*2*pi*0.2*cos(2*pi*0.2*t);
theta_dd=-15*2*pi*0.2*2*pi*0.2*sin(2*pi*0.2*t);
theta=theta';theta_d=theta_d';theta_dd=theta_dd';
tic

% initial state
X=[0;0;0];
X_last=[0;0;0];
Q=[0.01,0,0;0,0.0001,0;0,0,0.0001];
R=0.0001;
P=2*Q;
S=zeros(len,3);U=zeros(len,5);X_R=zeros(len,3);Y=zeros(len,1);
% disturbance in simulation
d=zeros(len,1);
d(400:600)=50;

% real system
X_r=[0;0;0];
X_rlast=[0;0;0];
u=0;

sigma=10;
l=1;
dd=[l 1 1]';
beta_p=[sigma 100000000 100000000]';
beta_r=[100000000]';

pos_last=0;
vel_last=0;
u_last=0;
split=100;

for i=1:len
    %% real system 
    X_rlast=X_r;
    X_last=X;
    %% generate state
    [X_r,y]=systemDynamic(m,k,b,T,X_rlast,u,d(i));
    %% naive disturbance estimation
    pos=y;
    vel=(pos-pos_last)/T;
    acc=(vel-vel_last);
    pos_last=pos;
    vel_last=vel;
    % T/m*X(1)+(1-b*T/m)*X(2)+(-k*T/m)*X(3)+T/m*u
    if(i<3)
    d_esti=0;  
    else
    d_esti=m*acc+b*vel+k*pos-u_last;
    end
    d_naive(i,1)=d_esti;
    %%
    % state prediction 
    X_=Phi*X+F*u;
    % prediction covariance
    P_=Phi*P*Phi'+Q;
    %%
    cnt=3;
    num=3;
    while(num>0)
        bp = chol(P_,'lower') ;
        br = chol(R,'lower') ;
        dp= bp\X_;
        dr= br\y;
        % 
        if(num==cnt)
          X_tlast=X_; 
        else  
          X_tlast=X_t; 
        end
        wp= bp\X_tlast;
        wr= br\H*X_tlast;
        ep=dp-wp;
        er=dr-wr;
        ep_abs=abs(ep);
        er_abs=abs(er);
        % 
        if(i<=(split+1))
            Cx_array=exp(-ep_abs.^(2)./(2*dd.^2.*beta_p.^2));
            Cy_array=exp(-er_abs.^(2)./(2*beta_r.^2));
        else
            sigma=zzz(i-1,1);
            l=zzz(i-1,2);
            dd=[1 1 1]';
            Q(1,1)=1/l^2;
            beta_p=[sigma 100000000 100000000]';
            beta_r=[100000000]';
            Cx_array=exp(-ep_abs.^(2)./(2*dd.^2.*beta_p.^2));
            Cy_array=exp(-er_abs.^(2)./(2*beta_r.^2));
        end
        for kk=1:3
            if(Cx_array(kk)<0.00001)
                Cx_array(kk)=0.00001;
                num=1;
            end
        end
        for kk=1:1
            if(Cy_array(kk)<0.00001)
                Cy_array(kk)=0.00001;
            end
        end
        Cx=diag(Cx_array);
        Cy=diag(Cy_array);
        
        R_1=br/Cy*br';
        P_1=bp/Cx*bp';
        K_1=P_1*H'/(H*P_1*H'+R_1);
        
        X_t=X_+K_1*(y-H*X_); 
        num=num-1;       
        xe(cnt-num,i)=norm(X_t-X_tlast)/(norm(X_tlast));  
        if(xe(cnt-num,i)<0.005)
            break
        end
    end 
        %P=(eye(3)-K_1*H)*P_1;
        temp=eye(3)-K_1*H;
        P= temp*P_*temp'+K_1*R*K_1';
        X=X_t;
        S(i,:)=X';
        Trace(i)=trace(P_1);
        ER(i,:)=ep;
    %% control
    u1=m*theta_dd(i)+b*theta_d(i)+k*theta(i);
    u2=-X(1);
    kp=100;kd=10;
    u3=kp*(theta(i)-X(3));
    u4=kd*(theta_d(i)-X(2));
    u=u1+u2+u3+u4;
    u_last=u;
    %% data
    S(i,:)=X';
    U(i,:)=[u1,u2,u3,u4,u];
    X_R(i,:)=X_r;
    Y(i)=y;
    %% kernel bandwidth optimization
    % obtian the error
    ee(i)=d_naive(i)-S(i,1);
    % 
    if(i<=split)
        zz=[0;0];
        zzz(i,:)=abs(zz);
    else
        eed=ee(i-split:i);
        save eed.mat eed
        if(i==split+1)
            zz=[10;1];
        else
            zz=zz_last;
        end
        % obtain eei
        fun=@ko_value_mat;
        options = optimoptions(@fminunc,'Display','iter','Algorithm','quasi-newton');
        [zz,fval,exitflag,output] = fminunc(fun,zz,options) ;
        zz_last=zz;
        zzz(i,:)=abs(zz);
    end
     
end

n=1;
error.d(:,n)=S(:,1)-X_R(:,1);
error.v(:,n)=S(:,2)-X_R(:,2);
error.p(:,n)=S(:,3)-X_R(:,3);
error.p_d(:,n)=theta;
error.p_a(:,n)=X_R(:,3);
error.p_err(:,n)=theta-X_R(:,3);
error.u=U(:,5);

error.d1=reshape(error.d,[len*n,1]);
error.v1=reshape(error.v,[len*n,1]);
error.p1=reshape(error.p,[len*n,1]);
error.p_err=reshape(error.p_err,[len*n,1]);
error.drms=rms(error.d1);
error.vrms=rms(error.v1);
error.prms=rms(error.p1);
error.p_err_rms=rms(error.p_err);

figure
subplot(2,1,1)
plot(t,theta,t,S(:,3))
legend('$\theta_{r}$','$\theta$','interpreter','latex')
subplot(2,1,2)
plot(t,theta_d,t,S(:,2))
legend('$\dot{\theta}_{r}$','$\dot{\theta}$','interpreter','latex')


figure
subplot(3,1,1)
plot(t,S(:,1),t,X_R(:,1))
hold on
plot(t,S(:,1)-X_R(:,1))
plot(t,d_naive);
legend('$d$','$d_r$','$d-d_r$','$d_{naive}$','interpreter','latex')
subplot(3,1,2)
plot(t,S(:,2),t,X_R(:,2))
hold on
plot(t,S(:,2)-X_R(:,2))
legend('$\dot{\theta}$','$\dot{\theta}_r$','$\dot{\theta}-\dot{\theta}_r$','interpreter','latex')
subplot(3,1,3)
plot(t,S(:,3),t,X_R(:,3))
hold on
plot(t,S(:,3)-X_R(:,3))
legend('${\theta}$','${\theta}_r$','${\theta}-{\theta}_r$','interpreter','latex')



end