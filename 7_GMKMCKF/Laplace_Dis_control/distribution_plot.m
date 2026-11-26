function distribution_plot()

x=-5:0.01:5;

sigma=1;
y1=1/(sqrt(2*pi)*sigma)*exp(-(x/sigma).^2);

b=1;
y2=1/(2*b)*exp(-abs(x)/b);

figure
hold on
plot(x,y1)
plot(x,y2)


% x \sim L(0,1)  0.1x \sim L(0,0.1) 
x=zeros(1,100000);
for i=1:100000
x(i)=0.1*mvlaprnd(1,0,1);
end
figure
histogram(x,'BinLimits',[-5,5],'BinWidth',0.005,'Normalization','pdf');
hold on
x=-5:0.01:5;
b=sqrt(2)/2*0.1;
y2=1/(sqrt(2)*b)*exp(-sqrt(2)*(abs(x)/(b)));
y2=1/(2*b)*exp(-(abs(x)/(b)));

sigma=0.1;
y3=1/(sqrt(2*pi)*sigma)*exp(-(x/sigma).^2);

plot(x,y2,'red',x,y3,'blue')




end