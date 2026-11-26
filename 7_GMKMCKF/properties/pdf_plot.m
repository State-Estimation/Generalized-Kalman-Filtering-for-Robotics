function pdf_plot()
% we plot Laplace distrubution, Gaussion distribution

%% Laplace
miu=0;
b=1;
x=-10:0.01:10;
y0=1/(2*b)*exp(-abs(x)/b);


% 
alpha=1;
beta=100;
kernel=beta^(alpha).*(1-exp(-(abs(x)/beta).^(alpha)));
y1=exp(-kernel);

alpha=1;
beta=1;
kernel=beta^(alpha).*(1-exp(-(abs(x)/beta).^(alpha)));
y2=exp(-kernel);


figure
hold on
plot(x,y0,'black','LineWidth',2,'linestyle','--')
plot(x,y1/2.0042,'red','LineWidth',0.5,'linestyle','-.','Marker','+','MarkerSize',4,'MarkerIndices',1:50:length(x))
plot(x,y2/4.6435,'m','LineWidth',2,'linestyle','--')
set(gca,'FontSize',20)
xlabel('e','interpreter','latex')
xlim([-5,5])
ylim([0,0.6])
title('Probability Density Function','interpreter','latex')
legend('$\mathcal{L}(0,1)$','$\alpha=1,\beta=100$','$\alpha=1,\beta=1$','interpreter','latex');


%% Gaussian distribution \mathcal{N}(0,0.5)
x=-10:0.01:10;
y0=1/(sqrt(2*pi)*sqrt(0.5))*exp(-x.*x/(1));

% 
alpha=2;
beta=100;
kernel=beta^(alpha).*(1-exp(-(abs(x)/beta).^(alpha)));
y1=exp(-kernel);

alpha=2;
beta=1;
kernel=beta^(alpha).*(1-exp(-(abs(x)/beta).^(alpha)));
y2=exp(-kernel);


figure
hold on
plot(x,y0,'black','LineWidth',2,'linestyle','--')
plot(x,y1/1.7725,'red','LineWidth',0.5,'linestyle','-.','Marker','+','MarkerSize',4,'MarkerIndices',1:50:length(x))
plot(x,y2/4.6406,'m','LineWidth',2,'linestyle','--')
set(gca,'FontSize',20)
xlabel('e','interpreter','latex')
xlim([-5,5])
ylim([0,0.6])
title('Probability Density Function','interpreter','latex')
legend('$\mathcal{N}(0,0.5)$','$\alpha=2,\beta=100$','$\alpha=2,\beta=1$','interpreter','latex');


%% 

%quadl(inline('exp(-beta^(alpha).*(1-exp(-(abs(x)/beta).^(alpha))))'),-10,10)
alpha=1;
beta=100;
quadl(inline('exp(-100^(1).*(1-exp(-(abs(x)/100).^(1))))'),-5,5)

quadl(inline('exp(-1^(1).*(1-exp(-(abs(x)/1).^(1))))'),-5,5)


quadl(inline('exp(-100^(2).*(1-exp(-(abs(x)/100).^(2))))'),-10,10)

quadl(inline('exp(-1^(2).*(1-exp(-(abs(x)/1).^(2))))'),-5,5)







%% higher order distribution \mathcal{N}(0,0.5)


c1=quadl(inline('exp(-100^(4).*(1-exp(-(abs(x)/100).^(4))))'),-10,10)

c2=quadl(inline('exp(-1^(4).*(1-exp(-(abs(x)/1).^(4))))'),-10,10)


x=-10:0.01:10;
y0=1/(sqrt(2*pi)*sqrt(0.5))*exp(-x.*x/(1));

% 
alpha=4;
beta=100;
kernel=beta^(alpha).*(1-exp(-(abs(x)/beta).^(alpha)));
y1=exp(-kernel);

alpha=4;
beta=1;
kernel=beta^(alpha).*(1-exp(-(abs(x)/beta).^(alpha)));
y2=exp(-kernel);


figure
hold on
plot(x,y0,'black','LineWidth',2,'linestyle','--')
plot(x,y1/c1,'red','LineWidth',0.5,'linestyle','-.','Marker','+','MarkerSize',4,'MarkerIndices',1:50:length(x))
plot(x,y2/c2,'m','LineWidth',2,'linestyle','--')
set(gca,'FontSize',20)
xlabel('e','interpreter','latex')
xlim([-5,5])
ylim([0,0.6])
title('Probability Density Function','interpreter','latex')
legend('$\mathcal{N}(0,0.5)$','$\alpha=4,\beta=100$','$\alpha=4,\beta=1$','interpreter','latex');




%%

c1=quadl(inline('exp(-100^(10).*(1-exp(-(abs(x)/100).^(10))))'),-10,10)
c2=quadl(inline('exp(-1^(10).*(1-exp(-(abs(x)/1).^(10))))'),-10,10)


x=-10:0.01:10;
y0=1/(sqrt(2*pi)*sqrt(0.5))*exp(-x.*x/(1));

% 
alpha=10;
beta=100;
kernel=beta^(alpha).*(1-exp(-(abs(x)/beta).^(alpha)));
y1=exp(-kernel);

alpha=10;
beta=1;
kernel=beta^(alpha).*(1-exp(-(abs(x)/beta).^(alpha)));
y2=exp(-kernel);


figure
hold on
plot(x,y0,'black','LineWidth',2,'linestyle','--')
plot(x,y1/c1,'red','LineWidth',0.5,'linestyle','-.','Marker','+','MarkerSize',4,'MarkerIndices',1:50:length(x))
plot(x,y2/c2,'m','LineWidth',2,'linestyle','--')
set(gca,'FontSize',20)
xlabel('e','interpreter','latex')
xlim([-5,5])
ylim([0,0.6])
title('Probability Density Function','interpreter','latex')
legend('$\mathcal{N}(0,0.5)$','$\alpha=10,\beta=100$','$\alpha=10,\beta=1$','interpreter','latex');





end