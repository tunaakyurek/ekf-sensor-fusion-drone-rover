function [x, P] = eskf_predict(x, P, imu, params)
% ESKF_PREDICT  Propagate the 15-state error-state Kalman filter.
%   Nominal state x = [p; v; att; accel bias; gyro bias].
%   Error state    = [dp; dv; dtheta (body frame); d accel bias; d gyro bias].
dt = params.Ts.IMU;
f  = imu(1:3) - x(10:12);
w  = imu(4:6) - x(13:15);
R  = rotation_matrix(x(7), x(8), x(9));

F = eye(15);
F(1:3, 4:6)   = dt * eye(3);
F(4:6, 7:9)   = -dt * R * skew(f);
F(4:6, 10:12) = -dt * R;
F(7:9, 7:9)   = eye(3) - dt * skew(w);
F(7:9, 13:15) = -dt * eye(3);

x(1:9) = x(1:9) + dt * imu_mechanization(x(1:9), [f; w], params);
x(7:9) = wrap_to_pi(x(7:9));
P = F * P * F' + blkdiag(params.Q, params.Q_bias) * dt;
P = (P + P') / 2;
end

function S = skew(v)
S = [0, -v(3), v(2); v(3), 0, -v(1); -v(2), v(1), 0];
end
