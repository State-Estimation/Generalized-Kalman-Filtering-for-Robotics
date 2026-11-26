function PF_DOB()

clear all
% 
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

for n=1:10

% initial state
X=[0;0;0];
X_last=[0;0;0];
Q=30*[0.01*80,0,0;0,0.0001,0;0,0,0.0001];
R=0.0001;
P=2*Q;
S=zeros(len,3);U=zeros(len,5);X_R=zeros(len,3);Y=zeros(len,1);

d=zeros(len,1);
d(400:600)=50;

% real system
X_r=[0;0;0];
X_rlast=[0;0;0];
u=0;
%
N=1000;
% init
X_samples=X+zeros(3,N);

tic
for i=1:len
    %% real system 
    X_rlast=X_r;
    X_last=X;
    %% generate state
    [X_r,y]=systemDynamic(m,k,b,T,X_rlast,u,d(i));
    
    % predictions and predicted measurement as well as distance
    for j=1:N
    X_samples_(:,j)=Phi* X_samples(:,j)+F*u;
    X_samples_(:,j)=X_samples_(:,j)+ sqrt(Q)*randn(3,1); 
    end 
    
    for j=1:N
    z_samples_(:,j)=H*X_samples_(:,j);
    dis(j)=y-z_samples_(:,j);
    weights(j)=(1 / sqrt(R) / sqrt(2*pi)) * exp(-dis(j)^2 / 2 / R); 
    end
    
    % normalize
    weights=weights/sum(weights);
    
    %
    X= X_samples_*weights';
    
    % systematic resample
    cumSumWeights = cumsum(weights);
    
    % check whether resampling is triggered
    squaredSum = sum(weights .^ 2);
    neff = 1 / squaredSum;
    neffRatio = neff / numel(weights);
    minRatio=0.2;
    % Trigger resampling if ratio is less than user-specified
    % threshold
    isTriggered = neffRatio < minRatio;
    isTriggered=true;
    if(isTriggered)
    n1=N;
    m1=N;
    sampleIndices = ones(1,n1,'like',weights);
    numNewParticles=N;
    randSamples = linspace(cast(0,'like',weights), 1-1/numNewParticles, numNewParticles) + ...
                rand(1,1,'like',weights)/numNewParticles;
    i1 = 1;
    j1 = 1;
    while i1 <= n1 && j1 <= m1 
        while cumSumWeights(j1) < randSamples(i1) && j1 < m1
            % Find element in cumulative sum that is greater or
            % equal to random number
            j1 = j1 + 1;
        end

        % Random number falls within the interval defined by the
        % weight at index j. Save the index.
        sampleIndices(i1) = j1;

        % Look at next random number
        i1 = i1 + 1;
    end
    X_samples=X_samples_(:,sampleIndices);
    else
    X_samples= X_samples_; 
    end        
    
    % update state
    S(i,:)=X';
    
    
    %% control
     u1=m*theta_dd(i)+b*theta_d(i)+k*theta(i);
    u2=-X(1);
    kp=50;kd=5;
    u3=kp*(theta(i)-X(3));
    u4=kd*(theta_d(i)-X(2));
    u=u1+u2+u3+u4;
    
    %% data
     S(i,:)=X';
     U(i,:)=[u1,u2,u3,u4,u];
     X_R(i,:)=X_r;
     Y(i)=y;
     
end
    toc
    error.d(:,n)=S(:,1)-X_R(:,1);
    error.v(:,n)=S(:,2)-X_R(:,2);
    error.p(:,n)=S(:,3)-X_R(:,3);
    error.p_d(:,n)=theta;
    error.p_a(:,n)=X_R(:,3);
    error.p_err(:,n)=theta-X_R(:,3);
    error.u=U(:,5);
end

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
subplot(2,1,2)
plot(t,theta_d,t,S(:,2))

save PF_error.mat error


figure
subplot(3,1,1)
plot(t,S(:,1),t,X_R(:,1))
hold on
plot(t,S(:,1)-X_R(:,1))
subplot(3,1,2)
plot(t,S(:,2),t,X_R(:,2))
hold on
plot(t,S(:,2)-X_R(:,2))
subplot(3,1,3)
plot(t,S(:,3),t,X_R(:,3))
hold on
plot(t,S(:,3)-X_R(:,3))



end