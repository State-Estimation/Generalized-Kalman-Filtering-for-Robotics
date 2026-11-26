function [v,a]=trajectoryGenerator1(v_last,a_last,T)
% generate true values sigma=0.1
seed=rand(1);
if(seed>=0.9)
    v=v_last+a_last*T+2*randn(1,1);
else
    v=v_last+a_last*T+0.1*randn(1,1);
end

seed=rand(1);
if(seed>=0.9)
   a=a_last+10*randn(1,1); 
else
   a=a_last+0.1*randn(1,1);
end

end