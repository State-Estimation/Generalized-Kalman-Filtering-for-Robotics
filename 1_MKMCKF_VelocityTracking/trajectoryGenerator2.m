function [v,a]=trajectoryGenerator2(v_last,a_last,T)


% generate true values sigma=0.1

v=v_last+a_last*T+0.1*randn(1,1);

a=a_last+0.1*randn(1,1);


end