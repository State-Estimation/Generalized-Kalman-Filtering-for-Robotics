% function pdf_estimation_error()

%% practical application
x=zeros(1,20000000);
len=length(x);
for i=1:len
    indicator=randn(1,1);
    if(abs(indicator)>0.9)
        %x(i)=20*randn(1,1);
        x(i)=10*randn(1,1);
    else
        x(i)=0.1*randn(1,1);
    end
end
bins=20000;
h = histogram(x, bins, 'EdgeColor', 'auto','Normalization','pdf','BinLimits',[-4,4]);

array1 = h.BinEdges;
array2 = movmean(array1, 2, 'Endpoints', 'discard');


values=h.Values;
cdf('Normal',-0.9,0,1)

%% estimation with Gaussian
% sigma
% f(x)=1/(sqrt(2*pi)*sigma)*exp(-x.*x/(2*sigma*sigma));
Sigma=0.01:0.01:1;
lensig=length(Sigma);
Dsum=zeros(1,lensig);
for k=1:lensig
    sigma=Sigma(k);
    dsum=0;
    for i=1:bins
        fx=1/(sqrt(2*pi)*sigma)*exp(-array2(i).*array2(i)/(2*sigma*sigma));
        fa=h.Values(i);
        d=(fx-fa)^2;
        dsum=dsum+d;
    end
    Dsum(k)=dsum;
end

% min
[M I]=min(Dsum);
sigma=Sigma(I);

fx=1/(sqrt(2*pi)*sigma)*exp(-array2.*array2/(2*sigma*sigma));


sigma1=0.1;
fx1=1/(sqrt(2*pi)*sigma1)*exp(-array2.*array2/(2*sigma1*sigma1));

sigma2=sqrt(10.009);
fx2=1/(sqrt(2*pi)*sigma2)*exp(-array2.*array2/(2*sigma2*sigma2));


figure
h = histogram(x, bins, 'EdgeColor', 'auto','Normalization','pdf','BinLimits',[-4,4]);

%plot(array2,values,'black','LineWidth',2,'linestyle','-')
hold on
%plot(array2,fx,'Color',[0.8500 0.3250 0.0980],'LineWidth',2,'linestyle','--')
plot(array2,fx1,'Color','red','LineWidth',2,'linestyle','--')
plot(array2,fx2,'Color','black','LineWidth',2,'linestyle','--')

xlabel('$e_{t}$','interpreter','latex','interpreter','latex')
ylabel('PDF','interpreter','latex','interpreter','latex')
legend('$p(e_t)$','$p(e_t;R=0.01)$','$p(e_t;R=10.009)$','interpreter','latex');
box on
set(gcf,'Position',[100 100 700 600]);
xlim([-4,4])
set(gca,'FontSize',20)



%% estimation with Correntropy
% -40 40

Sigma=1:0.01:10;
lensig=length(Sigma);
Dsum=zeros(1,lensig);
for k=1:lensig
    sigma=Sigma(k);
    alpha=2;
    beta=sigma;
    x=-40:0.01:40;
    pdfk=@(alpha,beta)@(x)exp(-beta^(alpha).*(1-exp(-(abs(x)/beta).^(alpha))));
    constant=quadl(pdfk(alpha,beta),-40,40);
    dsum=0;
    for i=1:bins 
        kernel=beta^(alpha).*(1-exp(-(abs(array2(i))/beta).^(alpha)));
        fx=exp(-kernel)/constant;
        fa=h.Values(i);
        d=(fx-fa)^2;
        dsum=dsum+d;
    end
    Dsum(k)=dsum;
end
% min
[M I]=min(Dsum);
sigma=Sigma(I);

beta=sigma;
x=-40:0.01:40;
pdfk=@(alpha,beta)@(x)exp(-beta^(alpha).*(1-exp(-(abs(x)/beta).^(alpha))));
constant=quadl(pdfk(alpha,beta),-40,40);

kernel=beta^(alpha).*(1-exp(-(abs(array2)/beta).^(alpha)));
fx=exp(-kernel)/constant;

figure
plot(array2,values)
hold on
plot(array2,fx)
xlim([-40,40])
% end