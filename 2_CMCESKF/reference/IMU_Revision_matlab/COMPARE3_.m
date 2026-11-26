function COMPARE3_()

clear all
load('IMU_KF.mat')
load('IMU_MCKF.mat')
load('IMU_MKMCKF_.mat')
load('particle_error3.mat')


kf_vel=IMU_KF.v_true-IMU_KF.v_esti;
kf_vel_mean=mean(kf_vel);
mc_vel=IMU_MCKF.v_true-IMU_MCKF.v_esti;
mc_vel_mean=mean(mc_vel);
mkmc_vel=IMU_MKMCKF_.v_true-IMU_MKMCKF_.v_esti;
mkmc_vel_mean=mean(mkmc_vel);
pf_vel=particle_error3.v_true-particle_error3.v_esti;


kf_acc=IMU_KF.a_true-IMU_KF.a_esti;
kf_acc_mean=mean(kf_acc);
mc_acc=IMU_MCKF.a_true-IMU_MCKF.a_esti;
mc_acc_mean=mean(mc_acc);
mkmc_acc=IMU_MKMCKF_.a_true-IMU_MKMCKF_.a_esti;
mkmc_acc_mean=mean(mkmc_acc);
pf_acc=particle_error3.a_true-particle_error3.a_esti;


len=1000;
t=0:0.1:0.1*(len-1);
figure
subplot(2,1,1)
plot(t,kf_vel_mean,'red',t,mc_vel_mean,'--blue',t,mkmc_vel_mean,'-.black','LineWidth',2)
ylabel('error of $\mathrm{x}_{1}$($\mathrm{m/s}$)','interpreter','latex')
set(gca,'FontSize',18)
subplot(2,1,2)
plot(t,kf_acc_mean,'red',t,mc_acc_mean,'--blue',t,mkmc_acc_mean,'-.black','LineWidth',2)
xlabel('time(s)','interpreter','latex')
ylabel('error of $\mathrm{x}_{2}$($\mathrm{m/s}$)','interpreter','latex')
set(gca,'FontSize',18)
legend('ASKF','MCKF','MKMCKF','orientation','horizontal','FontSize',16)



len=1000;
t=0:0.1:0.1*(len-1);
figure
subplot(2,1,1)
plot(t,kf_vel(1,:),'red',t,mc_vel(1,:),'--blue',t,mkmc_vel(1,:),'-.black','LineWidth',1.2)
ylabel('error of $\mathrm{x}_{1}$($\mathrm{m/s}$)','interpreter','latex')
set(gca,'FontSize',18)
subplot(2,1,2)
plot(t,kf_acc(1,:),'red',t,mc_acc(1,:),'--blue',t,mkmc_acc(1,:),'-.black','LineWidth',1.2)
xlabel('time(s)','interpreter','latex')
ylabel('error of $\mathrm{x}_{2}$($\mathrm{m/s}$)','interpreter','latex')
set(gca,'FontSize',18)
legend('ASKF','MCKF','MKMCKF','orientation','horizontal','FontSize',14)
axis([0 100 -11 11])




len=1000;
t=0:0.1:0.1*(len-1);
figure
subplot(2,1,1)
plot(t,kf_vel(1,:),'red',t,mc_vel(1,:),'--blue',t,mkmc_vel(1,:),'-.black','LineWidth',1)
hold on
plot(t,pf_vel(1,:),'Color',[0.47,0.67,0.19],'Linestyle','-.','LineWidth',1)
ylabel('error of $\mathrm{x}_{1}$($\mathrm{m/s}$)','interpreter','latex')
set(gca,'FontSize',14)
box off
subplot(2,1,2)
plot(t,kf_acc(1,:),'red',t,mc_acc(1,:),'--blue',t,mkmc_acc(1,:),'-.black','LineWidth',1)
hold on
plot(t,pf_acc(1,:),'Color',[0.47,0.67,0.19],'Linestyle','-.','LineWidth',1)
xlabel('time(s)','interpreter','latex')
ylabel('error of $\mathrm{x}_{2}$($\mathrm{m/s}$)','interpreter','latex')
set(gca,'FontSize',14)
legend('ASKF','MCKF','MKMCKF','PF','orientation','horizontal','FontSize',12)
axis([0 100 -11 11])
box off



len=1000;
t=0:0.1:0.1*(len-1);
figure
subplot(2,1,1)
plot(t,kf_vel(1,:),'red',t,mc_vel(1,:),'--blue',t,mkmc_vel(1,:),'-.black','LineWidth',1)
hold on
plot(t,pf_vel(1,:),'Color',[0.47,0.67,0.19],'Linestyle','-.','LineWidth',1)
set(gca,'FontSize',14)
axis([20 30 -0.8 0.8])
set(gca,'FontSize',12,'XTick',[20 30]);

box off
subplot(2,1,2)
plot(t,kf_acc(1,:),'red',t,mc_acc(1,:),'--blue',t,mkmc_acc(1,:),'-.black','LineWidth',1)
hold on
plot(t,pf_acc(1,:),'Color',[0.47,0.67,0.19],'Linestyle','-.','LineWidth',1)
set(gca,'FontSize',14)
axis([20 30 -0.5 1])
box off
set(gca,'FontSize',12,'XTick',[20 30]);



end