function [x, P] = ekf_predict(x, P, imu, params)
% EKF_PREDICT  Propagate the EKF by one IMU sample.
%   Works for the 9-state filter [p; v; att] and for the 15-state filter
%   [p; v; att; accel bias; gyro bias].
dt = params.Ts.IMU;
n  = numel(x);
if n == 15
    imu = imu - x(10:15);
end
F9 = imu_jacobian(x(1:9), imu, dt);
if n == 15
    F = eye(15);
    F(1:9, 1:9) = F9;
    F(4:6, 10:12) = -dt * rotation_matrix(x(7), x(8), x(9));
    F(7:9, 13:15) = -dt * euler_rate_matrix(x(7), x(8));
    Q = blkdiag(params.Q, params.Q_bias) * dt;
else
    F = F9;
    Q = params.Q * dt;
end
x(1:9) = x(1:9) + dt * imu_mechanization(x(1:9), imu, params);
x(7:9) = wrap_to_pi(x(7:9));
P = F * P * F' + Q;
P = (P + P') / 2;
end
