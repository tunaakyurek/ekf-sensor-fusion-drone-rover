function [x, P] = ukf_predict(x, P, imu, params)
% UKF_PREDICT  Propagate the 9-state unscented Kalman filter by one IMU sample.
%   Sigma points pass through the full nonlinear strapdown model. Attitude is
%   averaged on the circle so that heading can cross +/-180 degrees.
dt = params.Ts.IMU;
[X, Wm, Wc] = ukf_sigma_points(x, P);
for i = 1:size(X, 2)
    X(:, i) = X(:, i) + dt * imu_mechanization(X(:, i), imu, params);
end
d = X - x;                             % deviations from the prior mean
d(7:9, :) = wrap_to_pi(d(7:9, :));
shift = d * Wm;
x = x + shift;
x(7:9) = wrap_to_pi(x(7:9));
d = d - shift;
P = d * diag(Wc) * d' + params.Q * dt;
P = (P + P') / 2;
end
