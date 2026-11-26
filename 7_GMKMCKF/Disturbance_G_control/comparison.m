
clear all
KF=load('KF_error.mat');
ESO=load('ESO_error.mat');
MK=load('MK_error.mat');
MK1=load('MK_error1.mat');
PF=load('PF_error.mat');
MC=load('MC_error.mat');

t=0:0.01:0.01*(1000-1);
theta=15*sin(2*pi*0.2*t);
theta=theta';
% 
% figure
% x1=subplot(3,1,1);
% plot(t,KF.error.d(:,1),'red','LineWidth',1)
% hold on
% plot(t,ESO.error.d(:,1),'blue','LineWidth',1)
% plot(t,MC.error.d(:,1),'Color',[0.47,0.67,0.19]','Linestyle','--','LineWidth',1)
% plot(t,MK.error.d(:,1),'black','LineWidth',1.2)
% plot(t,MK1.error.d(:,1),'green','LineWidth',1.2,'Linestyle','--')
% plot(t,PF.error.d(:,1),'--m','LineWidth',0.8)
% ylabel('$d$ error','interpreter','latex','FontSize',20)
% xlabel([])
% xticks([])
% set(gca,'FontSize',18)
% box off
% x2=subplot(3,1,2);
% plot(t,KF.error.v(:,1),'red','LineWidth',1)
% hold on
% plot(t,ESO.error.v(:,1),'blue','LineWidth',1)
% plot(t,MC.error.v(:,1),'Color',[0.47,0.67,0.19]','Linestyle','--','LineWidth',1)
% plot(t,MK.error.v(:,1),'black','LineWidth',1.2)
% plot(t,MK1.error.v(:,1),'green','LineWidth',1.2,'Linestyle','--')
% plot(t,PF.error.v(:,1),'--m','LineWidth',0.5)
% ylabel('$\dot{\theta}$ error','interpreter','latex','FontSize',20)
% set(gca,'FontSize',18)
% box off
% xlabel([])
% x3=subplot(3,1,3);
% plot(t,KF.error.p(:,1),'red','LineWidth',1)
% hold on
% plot(t,ESO.error.p(:,1),'blue','LineWidth',1)
% plot(t,MC.error.p(:,1),'Color',[0.47,0.67,0.19]','Linestyle','--','LineWidth',1)
% plot(t,MK.error.p(:,1),'black','LineWidth',1.2)
% plot(t,MK1.error.p(:,1),'green','LineWidth',1.2,'Linestyle','--')
% plot(t,PF.error.p(:,1),'--m','LineWidth',0.5)
% ylabel('${\theta}$ error','interpreter','latex','FontSize',20)
% set(gca,'FontSize',18)
% legend('KF','ESO','MCKF','MKMCKF($\alpha=1.5$)','MKMCKF($\alpha=2$)','PF','interpreter','latex','FontSize',16,'orientation','horizontal')
% box off
% xlabel('time/s', 'interpreter','latex')
% linkaxes([x1,x2],'x')
% xlim([3,7])
%%
len=length(t);
for i=1:len
    KF.error.d_var(i)=var(KF.error.d(i,:));
    ESO.error.d_var(i)=var(ESO.error.d(i,:));
    MC.error.d_var(i)=var(MC.error.d(i,:));
    MK.error.d_var(i)=var(MK.error.d(i,:));
    MK1.error.d_var(i)=var(MK1.error.d(i,:));
end
% exhibit large variance
% figure
% hold on
% plot(t,var(KF.error.d(:,:)'),'red','LineWidth',1.2)
% plot(t,var(ESO.error.d(:,:)'),'blue','LineWidth',1.2)
% plot(t,var(MC.error.d(:,:)'),'Color',[0.47,0.67,0.19]','Linestyle','--','LineWidth',1.2)
% plot(t,var(MK.error.d(:,:)'),'Color',[0.9290 0.6940 0.1250],'LineWidth',1.2)
% plot(t,var(MK1.error.d(:,:)'),'Color',[0.4940 0.1840 0.5560],'LineWidth',1.2,'Linestyle','--')
%%
figure
plot(t,KF.error.d(:,1),'red','LineWidth',1.2)
hold on
plot(t,ESO.error.d(:,1),'blue','LineWidth',1.2)
plot(t,MC.error.d(:,1),'Color',[0.47,0.67,0.19]','Linestyle','--','LineWidth',1.2)
plot(t,MK.error.d(:,1),'Color',[0.9290 0.6940 0.1250],'LineWidth',1.2)
plot(t,MK1.error.d(:,1),'Color',[0.4940 0.1840 0.5560],'LineWidth',1.2,'Linestyle','--')
plot(t,PF.error.d(:,1),'--m','LineWidth',0.8)
ylabel('$d$ error','interpreter','latex','FontSize',20)
set(gca,'FontSize',18)
box off
lg=legend('KF','ESO','MCKF','GMKMCKF1','GMKMCKF2','PF','interpreter','latex','FontSize',16,'orientation','horizontal');
set(lg,'FontSize',11.5)
xlabel('time/s', 'interpreter','latex')
xlim([3,7])
set(gcf,'position',[100 100 800 600])
box on


figure
hold on
plot(t,theta-KF.error.p_a(:,1),'red','LineWidth',1.2)
plot(t,theta-ESO.error.p_a(:,1),'blue','LineWidth',1)
plot(t,theta-MC.error.p_a(:,1),'Color',[0.47,0.67,0.19]','Linestyle','--','LineWidth',1)
plot(t,theta-MK.error.p_a(:,1),'Color',[0.9290 0.6940 0.1250],'LineWidth',1.2)
plot(t,theta-MK1.error.p_a(:,1),'Color',[0.4940 0.1840 0.5560],'LineWidth',1.2,'Linestyle','--')
plot(t,theta-PF.error.p_a(:,1),'--m','LineWidth',0.5)
ylabel('tracking error','interpreter','latex','FontSize',20)
set(gca,'FontSize',18)
lg=legend('KF','ESO','MCKF','GMKMCKF1','GMKMCKF2','PF','interpreter','latex','FontSize',16,'orientation','horizontal');
set(lg,'FontSize',11.5)
xlabel('time/s', 'interpreter','latex')
box off
xlim([3,7])
set(gcf,'position',[100 100 800 600])
box on
