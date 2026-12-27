function params = drone_parameters(profile)
% DRONE_PARAMETERS  Vehicle, sensor and filter settings for the aerial model.
%   params = drone_parameters()          QAV250 racing frame (default)
%   params = drone_parameters('S500')    S500 V2 frame
if nargin < 1, profile = 'QAV250'; end

%% Timing
params.Ts.IMU  = 0.005;      % s, 200 Hz: truth integration and prediction
params.Ts.GPS  = 0.1;        % s, 10 Hz
params.Ts.Baro = 0.05;       % s, 20 Hz
params.Ts.Mag  = 0.05;       % s, 20 Hz

%% Environment (Espoo, Finland)
params.g = [0; 0; 9.819];    % m/s^2, NED: positive down

%% Airframe
switch upper(profile)
    case 'QAV250'
        params.mass = 0.5;                            % kg
        params.I    = diag([0.0023, 0.0023, 0.0040]); % kg*m^2
    case 'S500'
        params.mass = 1.2;
        params.I    = diag([0.0110, 0.0110, 0.0210]);
    otherwise
        error('Unknown airframe profile: %s', profile);
end
params.drag_coeff = 0.1;     % N/(m/s), linear drag

%% Sensors (Pixhawk 6C family IMU and M10 GNSS class)
params.IMU.accel_noise_density = 6.9e-4;     % (m/s^2)/sqrt(Hz)
params.IMU.gyro_noise_density  = 4.9e-5;     % (rad/s)/sqrt(Hz)
params.IMU.accel_bias_sigma    = 0.008;      % m/s^2
params.IMU.gyro_bias_sigma     = 8.7e-5;     % rad/s
params.GPS.sigma_xy = 0.8;                   % m
params.GPS.sigma_z  = 1.6;                   % m
params.Baro.sigma_z = 0.35;                  % m
params.Mag.sigma    = deg2rad(2.0);          % rad

%% Filter tuning
% Continuous-time process noise for [position; velocity; attitude]
params.Q = diag([1e-4 1e-4 1e-4, 1e-3 1e-3 1e-3, 1e-5 1e-5 1e-5]);
params.Q_bias = diag([1e-8 1e-8 1e-8, 1e-12 1e-12 1e-12]);   % [accel; gyro] bias
params.R_gps  = diag([params.GPS.sigma_xy^2, params.GPS.sigma_xy^2, params.GPS.sigma_z^2]);
params.R_baro = params.Baro.sigma_z^2;
params.R_mag  = params.Mag.sigma^2;

% Initial standard deviations
params.P0 = diag([1 1 1, 0.5 0.5 0.5, deg2rad([3 3 5])]).^2;
params.P0_bias = diag([0.02 0.02 0.02, 5e-4 5e-4 5e-4]).^2;
end
