X = randn(1000000, 2); 
figure; 
scatter(X(:, 1), X(:, 2), '.');

%% ||x||_p=(\sum_{i=1}^{n}(x^{p}))^{1/p}

p = 0.2; 
p_norms = sum(abs(X).^p, 2).^(1/p); 
% normalise each row by its p-norm 
Xn_02 = (bsxfun(@times, X, 1./p_norms));


p = 0.5; 
p_norms = sum(abs(X).^p, 2).^(1/p); 
% normalise each row by its p-norm 
Xn_05 = (bsxfun(@times, X, 1./p_norms));


% p = 0.8; 
% p_norms = sum(abs(X).^p, 2).^(1/p); 
% % normalise each row by its p-norm 
% Xn_08 = (bsxfun(@times, X, 1./p_norms));
% 
% hold on
% scatter(Xn_08(:, 1), Xn_08(:, 2), '.'); 


p = 1; 
p_norms = sum(abs(X).^p, 2).^(1/p); 
% normalise each row by its p-norm 
Xn_10 = (bsxfun(@times, X, 1./p_norms));



p = 2; 
p_norms = sum(abs(X).^p, 2).^(1/p); 
% normalise each row by its p-norm 
Xn_20 = (bsxfun(@times, X, 1./p_norms));

figure
hold on
scatter(Xn_02(:, 1), Xn_02(:, 2), 10,'.'); 
scatter(Xn_05(:, 1), Xn_05(:, 2), 10,'.'); 
scatter(Xn_10(:, 1), Xn_10(:, 2), 10,'.'); 
scatter(Xn_20(:, 1), Xn_20(:, 2), 10,'.'); 
axis([-1 1 -1 1])
axis('equal')
legend('$||x||_{0.2}$','$||x||_{0.5}$','$||x||_{1}$','$||x||_{2}$','interpreter','latex')
set(gca,'FontSize',20)
