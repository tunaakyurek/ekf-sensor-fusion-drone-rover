function x_dot = imu_mechanization(x, imu, params)
% IMU_MECHANIZATION  Strapdown model used for prediction by every aerial filter.
%   x   = [position(3); velocity(3); attitude(3)], NED frame.
%   imu = [specific force(3) in m/s^2; body rates(3) in rad/s], body frame.
phi = x(7); theta = x(8); psi = x(9);
x_dot = [x(4:6);
         rotation_matrix(phi, theta, psi) * imu(1:3) + params.g;
         euler_rate_matrix(phi, theta) * imu(4:6)];
end
