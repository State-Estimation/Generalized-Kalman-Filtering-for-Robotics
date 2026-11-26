function Influence_function()

%% least p-power criterion p=0.2 p=1 p=2 p=4

x=-2.5:0.001:2.5;
y00=abs(x).^(0.2);
y11=abs(x).^(1);
y22=abs(x).^(2);
y33=abs(x).^(4);


figure
hold on
plot(x,y11,'-','Color','blue','LineWidth',2.5,'MarkerIndices',1:400:length(y11),'markersize',12)
plot(x,y22,'-','Color',[0.8500 0.3250 0.0980],'LineWidth',2.5,'MarkerIndices',1:400:length(y22),'markersize',12)
plot(x,y33,'-','Color','m','LineWidth',2.5,'MarkerIndices',1:400:length(y33),'markersize',12)
lg=legend('$p=1$','$p=2$','$p=4$','interpreter','latex');
set(lg,'FontSize',14)
set(gca,'FontSize',20)
xlabel('e','interpreter','latex')
ylabel('value','interpreter','latex')
xlim([-2.5,2.5])
ylim([0,6])
title('Objective function of $J_{LMP}$','interpreter','latex')
set(gcf,'Position',[100 100 700 600]);
box on
%% JGL

x=-2.5:0.001:2.5;
% 
alpha=1;beta=100;
G=exp(-(abs(x)/beta).^(alpha));
y000=beta^(alpha).*(1-G);

alpha=1;beta=1;
G=exp(-(abs(x)/beta).^(alpha));
y111=beta^(alpha).*(1-G);

alpha=2;beta=100;
G=exp(-(abs(x)/beta).^(alpha));
y222=beta^(alpha).*(1-G);

alpha=2;beta=1;
G=exp(-(abs(x)/beta).^(alpha));
y333=beta^(alpha).*(1-G);

alpha=4;beta=100;
G=exp(-(abs(x)/beta).^(alpha));
y444=beta^(alpha).*(1-G);

alpha=4;beta=1;
G=exp(-(abs(x)/beta).^(alpha));
y555=beta^(alpha).*(1-G);

figure
hold on
plot(x,y000,'Color','blue','linestyle','-','LineWidth',2.5)
plot(x,y111,'Color','blue','linestyle','--','LineWidth',2.5)
plot(x,y222,'Color',[0.8500 0.3250 0.0980],'linestyle','-','LineWidth',2.5)
plot(x,y333,'Color',[0.8500 0.3250 0.0980],'linestyle','--','LineWidth',2.5)
plot(x,y444,'Color','m','linestyle','-','LineWidth',2.5)
plot(x,y555,'Color','m','linestyle','--','LineWidth',2.5)
lg=legend('$\alpha=1,\beta=100$','$\alpha=1,\beta=1$','$\alpha=2,\beta=100$','$\alpha=2,\beta=1$','$\alpha=4,\beta=100$','$\alpha=4,\beta=1$','interpreter','latex');
set(lg,'fontSize',14);
set(gca,'FontSize',20)
xlabel('e','interpreter','latex')
ylabel('value','interpreter','latex')
xlim([-2.5,2.5])
ylim([0,6])
title('Objective function of $J_{GL}$','interpreter','latex')
set(gcf,'Position',[100 100 700 600]);
box on

%% inflence function for JP
% the gradient of |x|^{p} is p*|x|^{p-1}*sign(p);
x=-2.5:0.001:2.5;
% 
p=0.2;
y0=p*abs(x).^(p-1).*sign(x);
p=1;
y1=p*abs(x).^(p-1).*sign(x);
p=2;
y2=p*abs(x).^(p-1).*sign(x);
p=4;
y3=p*abs(x).^(p-1).*sign(x);


figure
hold on
%plot(x,y0,'Color',[0.9290 0.6940 0.1250],'LineWidth',3,'linestyle','-')
plot(x,y1,'Color','blue','LineWidth',2.5,'linestyle','-')
plot(x,y2,'Color',[0.8500 0.3250 0.0980],'LineWidth',2.5,'linestyle','-')
plot(x,y3,'m','LineWidth',2.5,'linestyle','-')
lg=legend('$p=1$','$p=2$','$p=4$','interpreter','latex');
set(lg,'fontSize',14);

set(gca,'FontSize',20)
xlabel('e','interpreter','latex')
ylabel('value','interpreter','latex')
xlim([-2.5,2.5])
ylim([-4,4])
title('Influence function of $J_{LMP}$','interpreter','latex')
set(gcf,'Position',[100 100 700 600]);
box on
%% inflence function for GL

% \alpha*x^{\alpha-1}*sign(x)*exp(-{\frac{abs(x)}{\beta}}^{\alpha})

x=-2.5:0.001:2.5;
% 
alpha=1;beta=100;
G=exp(-(abs(x)/beta).^(alpha));
y_0=alpha.*(abs(x)).^(alpha-1).*G.*sign(x);

alpha=1;beta=1;
G=exp(-(abs(x)/beta).^(alpha));
y_1=alpha.*(abs(x)).^(alpha-1).*G.*sign(x);

alpha=2;beta=100;
G=exp(-(abs(x)/beta).^(alpha));
y_2=alpha.*(abs(x)).^(alpha-1).*G.*sign(x);

alpha=2;beta=1;
G=exp(-(abs(x)/beta).^(alpha));
y_3=alpha.*(abs(x)).^(alpha-1).*G.*sign(x);

alpha=4;beta=100;
G=exp(-(abs(x)/beta).^(alpha));
y_4=alpha.*(abs(x)).^(alpha-1).*G.*sign(x);

alpha=4;beta=1;
G=exp(-(abs(x)/beta).^(alpha));
y_5=alpha.*(abs(x)).^(alpha-1).*G.*sign(x);


figure
hold on
plot(x,y_0,'Color','blue','linestyle','-','LineWidth',2.5)
plot(x,y_1,'Color','blue','linestyle','--','LineWidth',2.5)
plot(x,y_2,'Color',[0.8500 0.3250 0.0980],'linestyle','-','LineWidth',2.5)
plot(x,y_3,'Color',[0.8500 0.3250 0.0980],'linestyle','--','LineWidth',2.5)
plot(x,y_4,'Color','m','linestyle','-','LineWidth',2.5)
plot(x,y_5,'Color','m','linestyle','--','LineWidth',2.5)
lg=legend('$\alpha=1,\beta=100$','$\alpha=1,\beta=1$','$\alpha=2,\beta=100$','$\alpha=2,\beta=1$','$\alpha=4,\beta=100$','$\alpha=4,\beta=1$','interpreter','latex');
set(lg,'fontSize',14);

set(gca,'FontSize',20)
xlabel('e','interpreter','latex')
ylabel('value','interpreter','latex')
xlim([-2.5,2.5])
ylim([-4,4])
title('Influence function of $J_{GL}$','interpreter','latex')
set(gcf,'Position',[100 100 700 600]);
box on





%% 
end