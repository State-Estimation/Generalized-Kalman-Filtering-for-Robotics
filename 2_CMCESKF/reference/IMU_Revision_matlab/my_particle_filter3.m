function my_particle_filter3()

clear all
T=0.1;
tic
for n=1:10
% true state
signal=signalGeneration3(T);

Q=[0.01, 0.00; 0.00 ,0.2];
R=[0.04];


Phi=[1,0;0,0.8];    %×´Ì¬×ªÒÆ¾ØÕó
H=[1,1];


z=[signal.v_n];
% initialization
len=length(signal.v);
X=[1;0];

N=1000;
% init
X_samples=X+zeros(2,N);
X_samples__=zeros(2,N);
for i=1:len
    % predictions and predicted measurement as well as distance
    for j=1:N
    X_samples_(:,j)=Phi* X_samples(:,j) ;
    X_samples_(:,j)=X_samples_(:,j)+ sqrt(Q)*randn(2,1); 
    end
   
    
    for j=1:N
    z_samples_(:,j)=H*X_samples_(:,j);
    dis(j)=z(i)-z_samples_(:,j);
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
    minRatio=0.5;
    % Trigger resampling if ratio is less than user-specified
    % threshold
    isTriggered = neffRatio < minRatio;
    %isTriggered=true;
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

    state(i,:)=X';
end

    error.v(n,:)=state(:,1)-signal.v';
    error.a(n,:)=state(:,2)-signal.a';
    
    error.v_esti(n,:)=state(:,1);
    error.v_true(n,:)=signal.v';
    error.a_esti(n,:)=state(:,2);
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


figure
subplot(2,1,1)
hv=histogram(error.v1,'BinLimits',[-1,1],'BinWidth',0.01,'Normalization','pdf');
legend('vel')
set(gca,'FontSize',20)
subplot(2,1,2)
ha=histogram(error.a1,'BinLimits',[-5,5],'BinWidth',0.05,'Normalization','pdf');
legend('acc')
set(gca,'FontSize',20)

error.hv=hv;
error.ha=ha;

particle_error3=error;
save particle_error3.mat particle_error3


end