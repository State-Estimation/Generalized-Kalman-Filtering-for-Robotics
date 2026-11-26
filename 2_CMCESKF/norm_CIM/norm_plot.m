function norm_plot()

x = -3:0.01:3;
y = -3:0.01:3;
[X,Y] = meshgrid(x,y);

len=length(X);

sigma1=1;
sigma2=100;
Z=zeros(len,len);
for i=1:len
    for j=1:len
        Z(i,j)= (2*sigma1^2)*(1-exp(-X(i,j)^2/(2*sigma1^2)))+(2*sigma2^2)*(1-exp(-Y(i,j)^2/(2*sigma2^2)));
        Z(i,j)=Z(i,j)^(0.5);
    end
end

contour(X,Y,Z,'ShowText','on','LineWidth',1.5)
axis('equal')
set(gca,'fontSize',14)
set(gcf,'position',[100 100 600 600])


end