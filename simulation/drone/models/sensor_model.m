function [sensors, bias] = sensor_model(x_prev, x, accel_ned, bias, params)
% SENSOR_MODEL  Simulate IMU, GPS, barometer and magnetometer readings.
%   x_prev, x : 12-state truth at the start and end of the IMU interval
%   accel_ned : mean true acceleration over that interval, NED (m/s^2)
%   bias      : struct with fields accel and gyro; pass [] to draw new biases
%   sensors   : struct with fields imu, gps, baro, mag. The IMU describes the
%               interval; the other sensors are sampled at its end.
if isempty(bias)
    bias.accel = params.IMU.accel_bias_sigma * randn(3, 1);
    bias.gyro  = params.IMU.gyro_bias_sigma  * randn(3, 1);
end
R = rotation_matrix(x_prev(7), x_prev(8), x_prev(9));
root_rate = 1 / sqrt(params.Ts.IMU);     % noise density -> per-sample sigma

specific_force = R' * (accel_ned - params.g);
accel = specific_force + bias.accel + params.IMU.accel_noise_density * root_rate * randn(3, 1);
gyro  = x_prev(10:12)  + bias.gyro  + params.IMU.gyro_noise_density  * root_rate * randn(3, 1);

sensors.imu  = [accel; gyro];
sensors.gps  = x(1:3) + [params.GPS.sigma_xy * randn(2, 1); params.GPS.sigma_z * randn];
sensors.baro = -x(3) + params.Baro.sigma_z * randn;          % altitude, positive up
sensors.mag  = wrap_to_pi(x(9) + params.Mag.sigma * randn);  % heading
end
