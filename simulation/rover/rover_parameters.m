function params = rover_parameters()
% ROVER_PARAMETERS  Settings for the planar rover simulation.
%   Sensor values describe a smartphone carried by a small ground robot.

%% Timing
params.dt      = 0.01;       % s, 100 Hz truth integration and prediction
params.Ts.gps  = 0.2;        % s, 5 Hz
params.Ts.mag  = 0.1;        % s, 10 Hz
params.Ts.wheel = 0.05;      % s, 20 Hz

%% Sensor noise (one standard deviation)
params.sigma.accel = 0.02;   % m/s^2
params.sigma.gyro  = 0.003;  % rad/s
params.sigma.gps   = 2.0;    % m, per axis
params.sigma.mag   = 0.05;   % rad
params.sigma.wheel = 0.05;   % m/s
params.wheel_slip  = 0.02;   % fraction of speed lost to slip

%% Sensor biases drawn at the start of a run (one standard deviation)
params.bias.accel = 0.05;    % m/s^2
params.bias.gyro  = 0.01;    % rad/s

%% Process noise (continuous-time power spectral densities)
params.q.accel      = 0.01;  % m^2/s^3
params.q.gyro       = 1e-4;  % rad^2/s
params.q.accel_bias = 1e-7;  % (m/s^2)^2/s
params.q.gyro_bias  = 1e-9;  % (rad/s)^2/s

%% Pseudo-measurement noise (one standard deviation)
params.sigma.nhc  = 0.10;    % m/s, lateral slip allowed by the NHC
params.sigma.zupt = 0.02;    % m/s
params.sigma.zaru = 0.004;   % rad/s

%% Stationarity detector: 0.5 s window on raw IMU samples
params.still.window     = 50;    % samples
params.still.accel_std  = 0.035; % m/s^2, vibration level
params.still.accel_mean = 0.20;  % m/s^2, rejects steady acceleration
params.still.gyro_abs   = 0.04;  % rad/s
end
