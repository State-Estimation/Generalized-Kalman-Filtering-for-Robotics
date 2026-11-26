function signal=signalGeneration3(T)


% constant acceleration situation
v_0=1;
a_0=0;
v=zeros(1,100/T);
ad=zeros(1,100/T);

len=length(ad);
for i=1:len
    t=i/10;
    if(i>500&&i<=600)
        ad(i)=10*sin(2*pi*0.2*t);
    elseif(i==250)
        ad(i)=10;
    else
        ad(i)=0;
    end
end

%% 1
for i=1:1
    for j=1:1:100/T
        if(i==1)
            % constant velocity v_0=10
            if(j==1)
            v_last=v_0;
            a_last=a_0;
            [v(i,j),a(i,j)]=trajectoryGenerator3(v_last,a_last,T);
            else
            v_last=v(i,j-1);
            a_last=ad(i,j);
            [v(i,j),a(i,j)]=trajectoryGenerator3(v_last,a_last,T);
            end
        end
    end
end
% add additional noise and impulsive noise



v_n=0.2*randn(1,100/T)+v+a;

signal.ad=ad;
signal.a=a;
signal.v=v;
signal.v_n=v_n;


end