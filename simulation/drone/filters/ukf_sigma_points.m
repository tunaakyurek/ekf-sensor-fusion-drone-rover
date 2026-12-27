function [X, Wm, Wc] = ukf_sigma_points(x, P)
% UKF_SIGMA_POINTS  Scaled sigma points (alpha = 0.3, beta = 2, kappa = 0).
n = numel(x);
alpha = 0.3; beta = 2;
c = alpha^2 * n;
S = chol(c * P, 'lower');
X = [x, x + S, x - S];
Wm = [1 - n/c; repmat(1/(2*c), 2*n, 1)];
Wc = Wm;
Wc(1) = Wc(1) + 1 - alpha^2 + beta;
end
