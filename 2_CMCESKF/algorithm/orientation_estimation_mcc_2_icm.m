function data=orientation_estimation_mcc_2_icm(acc,gyro,fs,times_ACC_cov,nv_init,sigma)

%% construct error state Kalman function
  % start up
  len=length(acc);
  % semple frequency
  dT=1/fs;
  % set Q
  cOrientErrVar    = deg2rad(1)*deg2rad(1)*2000e-5; % var in init orientation error estim.
  cGyroBiasErrVar  = deg2rad(1)*deg2rad(1)*250e-3; % var in init gyro bias error estim
  cOrientGyroBiasErrVar = deg2rad(1)*deg2rad(1)*0; % covar orient -gyro bias error estim
  cAccErrVar       = 10e-5 * (9.81^2);  % var in linear accel drift error estim
  % set Q
  theta_w=cOrientErrVar*ones(1,3);
  b_w=cGyroBiasErrVar*ones(1,3);
  a_w=cAccErrVar*ones(1,3);
  w=[theta_w,b_w,a_w]*2;
  Qw=diag(w);
  % set R
  k2=dT*dT;
  % geroscopeDriftNoise
  beta=3.0462*10^(-12);
  % GyroscopeNoise
  yita =9.1385*10^(-4);
  %  AccelerometerNoise
  lamda=0.0019247;
  % LinearAccelerationNoise
  xi=cAccErrVar*times_ACC_cov;
  %LinearAcclerationDecayFactor
  nv=nv_init;

  R= (lamda+xi+k2*(beta+yita))*eye(3);
  % set GyroOffset
  gyro_offset=zeros(1,3);
  % set linear acc prior
  linAccelPrior=zeros(1,3);
  linAccelPost=zeros(1,3);
  % set initial P_
  P_=Qw;
  
  theset=500;
  threshold=zeros(1,800);
  sigma_inf=100000;
  sigma_p=[2*sigma_inf^2;2*sigma_inf^2;2*sigma_inf^2;2*sigma_inf^2;2*sigma_inf^2;2*sigma_inf^2;2*sigma^2;2*sigma^2;2*sigma^2]';
for i=1:len
   accr=acc(i,:);
   gyror=gyro(i,:);
   if(i==1)
   magr=[1,0,0];
   % set initial Q_ with ecompass algorithm
   r1=cross(cross(accr,magr),accr)';
   r1=r1/sqrt(r1(1)^2+r1(2)^2+r1(3)^2);
   r2=cross(accr,magr)';
   r2=r2/sqrt(r2(1)^2+r2(2)^2+r2(3)^2);
   r3=accr';
   r3=r3/sqrt(r3(1)^2+r3(2)^2+r3(3)^2);
   P_=Qw;
   R_=[r1,r2,r3];
   Q__ = quaternion(R_, 'rotmat', 'frame');
   end
   
   % predict
   Q_delta=(gyror(1:3)-gyro_offset)*dT;
   Q_delta=quaternion(Q_delta,'rotvec');
   Q_=Q__*Q_delta;
   % compare with ecompass command

   Rprior = rotmat(Q_, 'frame'); 
   % The Kalman filter measurement:
   g=Rprior(:,3)'*9.98;

   linAccelPrior=nv*linAccelPost;
   % estimate gravity from acceleration
   gAccel=accr+linAccelPrior;
   
   
   ze=(gAccel-g)';
   % there are two parts in z, namely module and theta
   % observer model
   k=dT;
   H=[0 g(3) -g(2) 0 -k*g(3) k*g(2) 1 0 0;
      -g(3) 0 g(1) k*g(3) 0 -k*g(1) 0 1 0;
      g(2) -g(1) 0 -k*g(2) k*g(1) 0 0 0 1];
  %% this is MCC part
  br = chol(R,'lower') ;
  er=br\ze;
  E= norm(er);  
  cnt=2;
  THE=zeros(cnt,1);
  ACCN=norm(accr);
  % adaptive threshold method
  
  
  if(i>1)
  num=cnt;
  X_=zeros(9,1);
  while(num>0) 
   bp = chol(P_,'lower'); 
   if(num==cnt)
   X_tlast=X_; 
   else  
   X_tlast=X_t; 
   end
   
   dp= bp\X_;
   wp= bp\X_tlast;
   ep=dp-wp;
   diax=exp(-ep.*ep./sigma_p');
   for k=1:9
        if(diax(k)<1e-6)
           diax(k)=1e-6;
        end
   end
   Cx=diag(diax);    
   P_1=bp/Cx*bp';
   R_1=R;
    
   K_1=P_1*H'/(H*P_1*H'+R_1);

    X_t=X_+K_1*ze; 
    num=num-1;
    %xee(cnt-num,i)=norm(X_t-X_tlast)/(norm(X_tlast)+10^(-5)); 
    
    thresh=norm(X_t-X_tlast)/(norm(X_tlast)+1e-3);
    THE(cnt-num)=thresh;
    if(thresh<200)
        break;
    end   
  end
  
  
  Xe=X_t;
  K=K_1;
%   
  orientErr = Xe(1:3).';
  gyroOffsetErr = Xe(4:6).';
  linAccelErr = Xe(7:9).';
  else
  % error kalman filter
  % innovation convariance
  S=R+H*(P_)*H';
  % Kalman Gain
  K=(P_)*H'/S';
  % Updata a Posterior Error
  Xe=K*ze;
  % Corrected error estimates
  orientErr = Xe(1:3).';
  gyroOffsetErr = Xe(4:6).';
  linAccelErr = Xe(7:9).';
  end
  

  threshold=circshift(threshold,1);
  threshold(1)=THE(1);

  thresholdResam=threshold(1:10:end);
  theset=500;
  flag=1;
  while(flag)
      if(length(find(threshold<theset))>200)
          break;
      else
          theset=theset+100;
      end
  end
  
  %obtain posterior covariance matrix
  P__=P_-K*(H*P_);
  % update posterior estimate
  qerr = conj(quaternion(orientErr, 'rotvec'));
  Q__=Q_*qerr;
  % Force rotation angle to be positive
  if parts(Q_) < 0
    Q__ = -Q__;
  end
  Q__=normalize(Q__);
  % estimate linear acceleartion
  linAccelPost=linAccelPrior-linAccelErr;
  % estimate Gyroscope Offset
  gyro_offset=gyro_offset-gyroOffsetErr;

  % predict error estimate covariance for next iteration
  k=dT;
  Qw=[P__(1)+k^2*(P__(31)+beta+yita) 0 0 -k*(P__(31)+beta) 0 0 0 0 0;
     0 P__(11)+k^2*(P__(41)+beta+yita) 0 0 -k*(P__(41)+beta) 0 0 0 0;
     0 0 P__(21)+k^2*(P__(51)+beta+yita) 0 0 -k*(P__(51)+beta) 0 0 0;
     -k*(P__(31)+beta) 0 0 P__(31)+beta 0 0 0 0 0;
     0 -k*(P__(41)+beta) 0 0 P__(41)+beta 0 0 0 0;
     0 0 -k*(P__(51)+beta) 0 0 P__(51)+beta 0 0 0;
     0 0 0 0 0 0 nv^2*P__(61)+xi 0 0;
     0 0 0 0 0 0 0 nv^2*P__(71)+xi 0;
     0 0 0 0 0 0 0 0  nv^2*P__(81)+xi];
    % Update error covariance matrix 
    P_=Qw;
    
    trP=trace(P_);
    % compute Augular Velocity
    augVel=gyror-gyro_offset;
    %output
    %output
    Quat(i,:)=Q__; 
    elu(i,:)=eulerd(Q__,'ZYX','frame');
    gAccelEsti(i,:)=gAccel';
    % linear acceleration in sensor frame
    linearAccS(i,:)=linAccelPost';
    % linear acceleration in global frame
    Rposterior = rotmat(Q__, 'frame'); 
    
    
    
    linearAccG(i,:)=Rposterior'*linAccelPost';
    offsetGyro(i,:)=gyro_offset';
    ER(i,:)=er';
    ERN(i)=E;
    THER(:,i)=THE;
    TRP(:,i)=trP;
    LinGSNorm(:,i)=norm(linAccelPost);
    ACCNorm(:,i)=ACCN;
    THEFilter(:,i)=theset;
end

data.t=0:1/fs:1/fs*(len-1);
data.t=data.t';
data.Quat=Quat;
data.elu=elu;
data.accS=linearAccS;
data.accG=linearAccG;
data.gesti=gAccelEsti;
data.offset=offsetGyro;
data.ER=ER;
data.ERN=ERN;
data.THER=THER;
data.TRP=TRP;
data.LinGSNorm=LinGSNorm;
data.ACCNorm=ACCNorm;
data.THEFilter=THEFilter;
end




