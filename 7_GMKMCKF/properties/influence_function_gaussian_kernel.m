function influence_function_gaussian_kernel()

clear all
%% 
x=-2.5:0.001:2.5;
ymse=abs(x).^(2);

alpha=2;beta=1;
G=exp(-0.5*(abs(x)/beta).^(alpha));
y1=2*beta^(alpha).*(1-G);

alpha=2;beta=2;
G=exp(-0.5*(abs(x)/beta).^(alpha));
y2=2*beta^(alpha).*(1-G);

alpha=2;beta=100;
G=exp(-0.5*(abs(x)/beta).^(alpha));
y3=2*beta^(alpha).*(1-G);



figure
hold on
plot(x,ymse,'Color','blue','linestyle','-','LineWidth',2.5)
plot(x,y1,'Color',[0.8500 0.3250 0.0980],'linestyle','-','LineWidth',2.5)
plot(x,y2,'Color','red','linestyle','--','LineWidth',2.5)
plot(x,y3,'+','Color','black','MarkerIndices',1:200:length(y3),'LineWidth',2)

lg=legend('$J_{MSE}$','$J_{MKCL},\sigma=1$','$J_{MKCL},\sigma=2$','$J_{MKCL},\sigma=100$','interpreter','latex');
set(lg,'fontSize',12);

set(gca,'FontSize',20)
xlabel('e','interpreter','latex')
ylabel('value','interpreter','latex')
xlim([-2.5,2.5])
ylim([0,6])
title('Objective function','interpreter','latex')
set(gcf,'Position',[100 100 700 600]);
box on



%% 
p=2;
ymse_i=p*abs(x).^(p-1).*sign(x);

alpha=2;beta=1;
G=exp(-0.5*(abs(x)/beta).^(alpha));
y1_i=2*x.*G;

alpha=2;beta=2;
G=exp(-0.5*(abs(x)/beta).^(alpha));
y2_i=2*x.*G;

alpha=2;beta=100;
G=exp(-0.5*(abs(x)/beta).^(alpha));
y3_i=2.*x.*G;




figure
hold on
plot(x,ymse_i,'Color','blue','linestyle','-','LineWidth',2.5)
plot(x,y1_i,'Color',[0.8500 0.3250 0.0980],'linestyle','-','LineWidth',2.5)
plot(x,y2_i,'Color','red','linestyle','--','LineWidth',2.5)
plot(x,y3_i,'+','Color','black','MarkerIndices',1:200:length(y3),'LineWidth',2)

lg=legend('$\nabla J_{MSE}$','$\nabla J_{MKCL},\sigma=1$','$\nabla J_{MKCL},\sigma=2$','$\nabla J_{MKCL},\sigma=100$','interpreter','latex');
set(lg,'fontSize',12);

set(gca,'FontSize',20)
xlabel('e','interpreter','latex')
ylabel('value','interpreter','latex')
xlim([-2.5,2.5])
ylim([-6,6])
title('Influence function','interpreter','latex')
set(gcf,'Position',[100 100 700 600]);
box on


end
