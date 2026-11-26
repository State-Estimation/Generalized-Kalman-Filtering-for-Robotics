function MKCL_pdf_plot()
% we plot Laplace distrubution, Gaussion distribution
clear all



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


%% 

%quadl(inline('exp(-beta^(alpha).*(1-exp(-(abs(x)/beta).^(alpha))))'),-10,10)


quadl(inline('exp(-2*100^(2).*(1-exp(-0.5*(abs(x)/100).^(2))))'),-5,5)

quadl(inline('exp(-2*2^(2).*(1-exp(-0.5*(abs(x)/2).^(2))))'),-5,5)

quadl(inline('exp(-2*1^(2).*(1-exp(-0.5*(abs(x)/1).^(2))))'),-5,5)


end