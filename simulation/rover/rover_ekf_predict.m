function [x, P] = rover_ekf_predict(x, P, accel, gyro, dt, q)
% ROVER_EKF_PREDICT  Propagate the 8-state planar EKF by one IMU sample.
%   x = [px; py; theta; vx; vy; accel bias x; accel bias y; gyro bias]
%   Position and velocity are in the world frame, accelerations in the body frame.
c = cos(x(3)); s = sin(x(3));
a = accel - x(6:7);
w = gyro - x(8);

F = eye(8);
F(1, 4) = dt;  F(2, 5) = dt;
F(3, 8) = -dt;
F(4, 3) = dt * (-a(1)*s - a(2)*c);
F(5, 3) = dt * ( a(1)*c - a(2)*s);
F(4:5, 6:7) = -dt * [c, -s; s, c];

% White-noise acceleration couples position and velocity
Q = zeros(8);
for i = 1:2
    Q(i, i)     = dt^3/3 * q.accel;
    Q(i, i+3)   = dt^2/2 * q.accel;
    Q(i+3, i)   = Q(i, i+3);
    Q(i+3, i+3) = dt * q.accel;
end
Q(3, 3) = dt * q.gyro;
Q(6, 6) = dt * q.accel_bias;
Q(7, 7) = dt * q.accel_bias;
Q(8, 8) = dt * q.gyro_bias;

x(1:2) = x(1:2) + dt * x(4:5);
x(4:5) = x(4:5) + dt * [c, -s; s, c] * a;
x(3)   = wrap_angle(x(3) + dt * w);
P = F * P * F' + Q;
P = (P + P') / 2;
end

function a = wrap_angle(a)
a = mod(a + pi, 2*pi) - pi;
end
