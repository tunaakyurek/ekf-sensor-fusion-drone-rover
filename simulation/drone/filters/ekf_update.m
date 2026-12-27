function [x, P] = ekf_update(x, P, sensor, z, params)
% EKF_UPDATE  Fuse one measurement, using the Joseph-form covariance update.
%   Time does not advance here; prediction happens only in EKF_PREDICT.
[y, H, R] = measurement_model(sensor, z, x, params);
S = H * P * H' + R;
K = P * H' / S;
x = x + K * y;
x(7:9) = wrap_to_pi(x(7:9));
A = eye(numel(x)) - K * H;
P = A * P * A' + K * R * K';
P = (P + P') / 2;
end
