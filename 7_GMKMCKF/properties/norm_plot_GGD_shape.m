function norm_plot_GGD_shape()
%% This is one of a series funtion to plot the different shape parameters and bandwidths

clear all
%% %% %% %%

% 2D space, the \alpha=1, \beta_1=\beta_2=1

x = -2:0.01:2;
y = -2:0.01:2;
[X,Y] = meshgrid(x,y);

len=length(X);
alpha=1;
beta_1=100;
beta_2=100;

c_1=(beta_1)^(alpha);
c_2=(beta_2)^(alpha);


Z=zeros(len,len);
for i=1:len
    for j=1:len
        Z(i,j)= (c_1*(1-exp(-(abs(X(i,j)))^(alpha)/((beta_1)^(alpha))))+c_2*(1-exp(-(abs(Y(i,j)))^(alpha)/((beta_2)^(alpha)))));
        %Z(i,j)= sqrt(2*(101-(1*exp(-X(i,j)^2/2)+100*exp(-Y(i,j)^2/200))));
    end
end

list1=0.4:0.4:3;


figure
contour(X,Y,Z,'ShowText','on','LineWidth',1.2,'levellist',list1)
axis('equal')
xlabel('$x_1$','interpreter','latex')
ylabel('$x_2$','interpreter','latex')
set(gca,'fontsize',12)
% 2D space, the \alpha=1, \beta_1=\beta_2=1

x = -2:0.01:2;
y = -2:0.01:2;
[X,Y] = meshgrid(x,y);

len=length(X);
alpha=1;
beta_1=1;
beta_2=1;

c_1=(beta_1)^(alpha);
c_2=(beta_2)^(alpha);


Z=zeros(len,len);
for i=1:len
    for j=1:len
        Z(i,j)= (c_1*(1-exp(-(abs(X(i,j)))^(alpha)/((beta_1)^(alpha))))+c_2*(1-exp(-(abs(Y(i,j)))^(alpha)/((beta_2)^(alpha)))));
    end
end

list1=0.2:0.4:3;


figure
contour(X,Y,Z,'ShowText','on','LineWidth',1.2,'levellist',list1 )
axis('equal')
xlabel('$x_1$','interpreter','latex')
ylabel('$x_2$','interpreter','latex')
set(gca,'fontsize',12)


% 2D space, the \alpha=1, \beta_1=\beta_2=1

x = -2:0.01:2;
y = -2:0.01:2;
[X,Y] = meshgrid(x,y);

len=length(X);
alpha=1;
beta_1=1;
beta_2=100;

c_1=(beta_1)^(alpha);
c_2=(beta_2)^(alpha);


Z=zeros(len,len);
for i=1:len
    for j=1:len
        Z(i,j)= (c_1*(1-exp(-(abs(X(i,j)))^(alpha)/((beta_1)^(alpha))))+c_2*(1-exp(-(abs(Y(i,j)))^(alpha)/((beta_2)^(alpha)))));
        %Z(i,j)= sqrt(2*(101-(1*exp(-X(i,j)^2/2)+100*exp(-Y(i,j)^2/200))));
    end
end

list1=0.4:0.4:3;

figure
contour(X,Y,Z,'ShowText','on','LineWidth',1.2,'levellist',list1)
axis('equal')
xlabel('$x_1$','interpreter','latex')
ylabel('$x_2$','interpreter','latex')
set(gca,'fontsize',12)

%% %% %% %% 

% 2D space, the \alpha=2, \beta_1=\beta_2=1

x = -2:0.01:2;
y = -2:0.01:2;
[X,Y] = meshgrid(x,y);

len=length(X);
alpha=2;
beta_1=100;
beta_2=100;

c_1=(beta_1)^(alpha);
c_2=(beta_2)^(alpha);


Z=zeros(len,len);
for i=1:len
    for j=1:len
        Z(i,j)= sqrt(c_1*(1-exp(-(abs(X(i,j)))^(alpha)/((beta_1)^(alpha))))+c_2*(1-exp(-(abs(Y(i,j)))^(alpha)/((beta_2)^(alpha)))));
        %Z(i,j)= sqrt(2*(101-(1*exp(-X(i,j)^2/2)+100*exp(-Y(i,j)^2/200))));
    end
end

list1=0.5:0.5:3.5;
list2=2.6:2:10;
list=[list1,list2];

figure
contour(X,Y,Z,'ShowText','on','LineWidth',1.2,'levellist',list1)
axis('equal')
xlabel('$x_1$','interpreter','latex')
ylabel('$x_2$','interpreter','latex')
set(gca,'fontsize',12)

% 2D space, the \alpha=2, \beta_1=\beta_2=1

x = -2:0.01:2;
y = -2:0.01:2;
[X,Y] = meshgrid(x,y);

len=length(X);
alpha=2;
beta_1=1;
beta_2=1;

c_1=(beta_1)^(alpha);
c_2=(beta_2)^(alpha);


Z=zeros(len,len);
for i=1:len
    for j=1:len
        Z(i,j)= sqrt(c_1*(1-exp(-(abs(X(i,j)))^(alpha)/((beta_1)^(alpha))))+c_2*(1-exp(-(abs(Y(i,j)))^(alpha)/((beta_2)^(alpha)))));
        %Z(i,j)= sqrt(2*(101-(1*exp(-X(i,j)^2/2)+100*exp(-Y(i,j)^2/200))));
    end
end

list1=0.2:0.24:1.8;
list2=2.6:2:10;
list=[list1,list2];
figure
contour(X,Y,Z,'ShowText','on','LineWidth',1.2,'levellist',list1)
axis('equal')
xlabel('$x_1$','interpreter','latex')
ylabel('$x_2$','interpreter','latex')
set(gca,'fontsize',12)


% 2D space, the \alpha=2, \beta_1=\beta_2=100

x = -2:0.01:2;
y = -2:0.01:2;
[X,Y] = meshgrid(x,y);

len=length(X);
alpha=2;
beta_1=1;
beta_2=100;

c_1=(beta_1)^(alpha);
c_2=(beta_2)^(alpha);


Z=zeros(len,len);
for i=1:len
    for j=1:len
        Z(i,j)= sqrt(c_1*(1-exp(-(abs(X(i,j)))^(alpha)/((beta_1)^(alpha))))+c_2*(1-exp(-(abs(Y(i,j)))^(alpha)/((beta_2)^(alpha)))));
        %Z(i,j)= sqrt(2*(101-(1*exp(-X(i,j)^2/2)+100*exp(-Y(i,j)^2/200))));
    end
end
list1=0.5:0.4:3;
list2=2.6:2:10;
list=[list1,list2];

figure
contour(X,Y,Z,'ShowText','on','LineWidth',1.2,'levellist',list1)
axis('equal')
xlabel('$x_1$','interpreter','latex')
ylabel('$x_2$','interpreter','latex')
set(gca,'fontsize',12)

%% %% %% %%

% 2D space, the \alpha=4, \beta_1=\beta_2=1

x = -2:0.01:2;
y = -2:0.01:2;
[X,Y] = meshgrid(x,y);

len=length(X);
alpha=4;
beta_1=100;
beta_2=100;

c_1=(beta_1)^(alpha);
c_2=(beta_2)^(alpha);


Z=zeros(len,len);
for i=1:len
    for j=1:len
        Z(i,j)= (c_1*(1-exp(-(abs(X(i,j)))^(alpha)/((beta_1)^(alpha))))+c_2*(1-exp(-(abs(Y(i,j)))^(alpha)/((beta_2)^(alpha)))))^(0.25);
        %Z(i,j)= sqrt(2*(101-(1*exp(-X(i,j)^2/2)+100*exp(-Y(i,j)^2/200))));
    end
end

list1=0.2:0.4:2;
figure
contour(X,Y,Z,'ShowText','on','LineWidth',1.2,'levellist',list1)
axis('equal')
xlabel('$x_1$','interpreter','latex')
ylabel('$x_2$','interpreter','latex')
set(gca,'fontsize',12)

% 2D space, the \alpha=4, \beta_1=\beta_2=1

x = -2:0.01:2;
y = -2:0.01:2;
[X,Y] = meshgrid(x,y);

len=length(X);
alpha=4;
beta_1=1;
beta_2=1;

c_1=(beta_1)^(alpha);
c_2=(beta_2)^(alpha);


Z=zeros(len,len);
for i=1:len
    for j=1:len
        Z(i,j)= (c_1*(1-exp(-(abs(X(i,j)))^(alpha)/((beta_1)^(alpha))))+c_2*(1-exp(-(abs(Y(i,j)))^(alpha)/((beta_2)^(alpha)))))^(0.25);
        %Z(i,j)= sqrt(2*(101-(1*exp(-X(i,j)^2/2)+100*exp(-Y(i,j)^2/200))));
    end
end
list1=0.2:0.2:1;
list1=[list1,1.1];
figure
contour(X,Y,Z,'ShowText','on','LineWidth',1.2,'LevelList',list1)
axis('equal')
xlabel('$x_1$','interpreter','latex')
ylabel('$x_2$','interpreter','latex')
set(gca,'fontsize',12)


% 2D space, the \alpha=4, \beta_1=\beta_2=1

x = -2:0.01:2;
y = -2:0.01:2;
[X,Y] = meshgrid(x,y);

len=length(X);
alpha=4;
beta_1=1;
beta_2=100;

c_1=(beta_1)^(alpha);
c_2=(beta_2)^(alpha);


Z=zeros(len,len);
for i=1:len
    for j=1:len
        Z(i,j)= (c_1*(1-exp(-(abs(X(i,j)))^(alpha)/((beta_1)^(alpha))))+c_2*(1-exp(-(abs(Y(i,j)))^(alpha)/((beta_2)^(alpha)))))^(0.25);
        %Z(i,j)= sqrt(2*(101-(1*exp(-X(i,j)^2/2)+100*exp(-Y(i,j)^2/200))));
    end
end

list1=0.2:0.2:2;


figure
contour(X,Y,Z,'ShowText','on','LineWidth',1.2,'LevelList',list1)
%contour(X,Y,Z,'ShowText','on','LineWidth',2)
axis('equal')
xlabel('$x_1$','interpreter','latex')
ylabel('$x_2$','interpreter','latex')
set(gca,'fontsize',12)


end