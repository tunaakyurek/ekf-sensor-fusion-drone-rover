function [x, P] = ukf_update(x, P, sensor, z, params)
% UKF_UPDATE  Fuse one measurement in the 9-state unscented Kalman filter.
[X, Wm, Wc] = ukf_sigma_points(x, P);
[y0, ~, R] = measurement_model(sensor, z, x, params);
Y = zeros(numel(y0), size(X, 2));      % innovation seen by each sigma point
for i = 1:size(X, 2)
    Y(:, i) = measurement_model(sensor, z, X(:, i), params);
end
y  = Y * Wm;
dY = -(Y - y);                         % h(x_i) minus its mean
dX = X - x;
Pyy = dY * diag(Wc) * dY' + R;
Pxy = dX * diag(Wc) * dY';
K = Pxy / Pyy;
x = x + K * y;
x(7:9) = wrap_to_pi(x(7:9));
P = P - K * Pyy * K';
P = (P + P') / 2;
end
