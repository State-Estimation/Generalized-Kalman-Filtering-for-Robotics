function data=orientation_estimation_icm(acc,gyro,fs,times_acc,nv_init)

%% construct error state Kalman function
  % start up
  len=length(acc);
  % semple frequency
  dT=1/fs;
  % set Q
  theta_w=0.000006092348396*ones(1,3);
  b_w=0.000076154354947*ones(1,3);
  a_n=0.009623610000000;
  a_w=0.009623610000000*ones(1,3);
  w=[theta_w,b_w,a_w]*2;
  Qw=diag(w);
  % set R
  k2=dT*dT;
  % geroscopeDriftNoise
  beta=3.0462*10^(-13);
  % GyroscopeNoise
  yita =9.1385*10^(-5);
  %  AccelerometerNoise
  lamda=0.00019247;
  % LinearAccelerationNoise
  xi=a_n*times_acc;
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
   R_=[r1,r2,r3];
   Q__ = quaternion(R_, 'rotmat', 'frame');

   end
   % predict
   Q_delta=(gyror(1:3)-gyro_offset)*dT;
   Q_delta=quaternion(Q_delta,'rotvec');
   Q_=Q__*Q_delta;
   %compare with ecompass command

   Rprior = rotmat(Q_, 'frame'); 
   % The Kalman filter measurement:
   g=Rprior(:,3)'*9.98;
   
   linAccelPrior=nv*linAccelPost;
   % estimate gravity from acceleration
   gAccel=accr+linAccelPrior;
   
   z=gAccel-g;
   % calculate the projection of z onto g
   % observer model
   k=dT;
   H=[0 g(3) -g(2) 0 -k*g(3) k*g(2) 1 0 0;
      -g(3) 0 g(1) k*g(3) 0 -k*g(1) 0 1 0;
      g(2) -g(1) 0 -k*g(2) k*g(1) 0 0 0 1];
  % innovation convariance
  S=R+H*(P_)*H';
  % Kalman Gain
  K=(P_)*H'/S';

  K_acc=K(7:9,:);
  % Updata a Posterior Error
  Xe=K*z';
  % Corrected error estimates
  orientErr = Xe(1:3).';
  gyroOffsetErr = Xe(4:6).';
  linAccelErr = Xe(7:9).';
  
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
  
  P__=P_-K*(H*P_);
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
    covariance(i,:)=diag(P_);
    Gain_acc(i,:)=diag(K_acc);
end

data.t=0:1/fs:1/fs*(len-1);
data.t=data.t';
data.Quat=Quat;
data.elu=elu;
data.accS=linearAccS;
data.accG=linearAccG;
data.gesti=gAccelEsti;
data.offset=offsetGyro;
data.cov=covariance;
data.gainAcc=Gain_acc;

end
