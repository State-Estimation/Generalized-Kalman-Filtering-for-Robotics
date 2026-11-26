function GL_induced_PDF()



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




%% Gaussian distribution \mathcal{N}(0,0.5)
x=-5:0.01:5;
y0=1/(sqrt(2*pi)*sqrt(0.5))*exp(-x.*x/(1));

% 
beta=100;
kernel=2*beta^(2).*(1-exp(-0.5*(abs(x)/beta).^(2)));
y1=exp(-kernel);

beta=2;
kernel=2*beta^(2).*(1-exp(-0.5*(abs(x)/beta).^(2)));
y2=exp(-kernel);

beta=1;
kernel=2*beta^(2).*(1-exp(-0.5*(abs(x)/beta).^(2)));
y3=exp(-kernel);

figure
hold on
plot(x,y0,'black','LineWidth',2,'linestyle','--')
plot(x,y1/1.7725,'red','LineWidth',1,'linestyle','-.','Marker','+','MarkerSize',4,'MarkerIndices',1:50:length(x))
plot(x,y2/1.8774,'Color','red','LineWidth',2,'linestyle','-')
plot(x,y3/2.9428,'blue','LineWidth',2,'linestyle','-')
set(gca,'FontSize',20)
xlabel('e','interpreter','latex')
xlim([-5,5])
ylim([0,0.6])
title('Probability Density Function','interpreter','latex')
legend('$\mathcal{N}(0,0.5)$','$\sigma=100$','$\sigma=2$','$\sigma=1$','interpreter','latex');
box on
set(gcf,'Position',[100 100 700 600]);




end