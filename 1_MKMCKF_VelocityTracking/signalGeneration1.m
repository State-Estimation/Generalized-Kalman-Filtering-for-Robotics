function signal=signalGeneration1(T)

% constant acceleration situation
v=zeros(1,100/T);
a=zeros(1,100/T);
v_0=1;
a_0=0;
for i=1:1
    for j=1:1:100/T
        if(i==1)
            % constant velocity v_0=10
            if(j==1)
            v_last=v_0;
            a_last=a_0;
            [v(i,j),a(i,j)]=trajectoryGenerator1(v_last,a_last,T);
            else
            v_last=v(i,j-1);
            a_last=a(i,j-1);
            [v(i,j),a(i,j)]=trajectoryGenerator1(v_last,a_last,T);
            end
        end
    end
end
% add additional noise and impulsive noise
v_n=0.2*randn(1,100/T)+v;

signal.a=a;
signal.v=v;
signal.v_n=v_n;


end