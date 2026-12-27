function [x, P] = eskf_update(x, P, sensor, z, params)
% ESKF_UPDATE  Estimate the error state, inject it into the nominal state, reset.
[y, H, R] = measurement_model(sensor, z, x, params);
E = euler_rate_matrix(x(7), x(8));     % body-frame error angles -> Euler angles
H(:, 7:9) = H(:, 7:9) * E;
S = H * P * H' + R;
K = P * H' / S;
dx = K * y;
x([1:6, 10:15]) = x([1:6, 10:15]) + dx([1:6, 10:15]);
x(7:9) = wrap_to_pi(x(7:9) + E * dx(7:9));
A = eye(15) - K * H;
P = A * P * A' + K * R * K';
P = (P + P') / 2;
end
