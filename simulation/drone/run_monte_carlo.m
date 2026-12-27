function run_monte_carlo(scenario, seeds, out_file)
% RUN_MONTE_CARLO  Repeat the waypoint mission over several seeds, write a CSV.
%   scenario : 'nominal'     flight-controller-grade IMU, all four filters
%              'biased_imu'  uncalibrated consumer IMU, EKF-9 vs bias-aware filters
%   Example  : run_monte_carlo('nominal', 1:10, 'drone_nominal.csv')
if nargin < 1, scenario = 'nominal'; end
if nargin < 2, seeds = 1:10; end
if nargin < 3, out_file = ['drone_' scenario '.csv']; end
here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(here, 'models'), fullfile(here, 'filters'));

params  = drone_parameters();
filters = {'EKF-9', 'EKF-15', 'ESKF-15', 'UKF-9'};
if strcmp(scenario, 'biased_imu')
    params.IMU.accel_bias_sigma = 0.10;              % m/s^2
    params.IMU.gyro_bias_sigma  = deg2rad(0.30);     % rad/s
    params.P0_bias = diag([0.1 0.1 0.1, deg2rad([0.3 0.3 0.3])]).^2;
    filters = {'EKF-15', 'EKF-9', 'ESKF-15'};
end

fid = fopen(out_file, 'w');
fprintf(fid, 'scenario,seed,filter,waypoints_reached,gps_rmse_m,position_rmse_m,velocity_rmse_mps,tilt_rmse_deg,yaw_rmse_deg,inside_3sigma_pct,step_time_ms\n');
for seed = seeds(:)'
    log = simulate_mission(filters, seed, params);
    m   = error_metrics(log);
    for i = 1:numel(filters)
        fprintf(fid, '%s,%d,%s,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.3f\n', scenario, seed, ...
            filters{i}, sum(~isnan(log.wp_time)), m.gps, m.pos(i), m.vel(i), ...
            m.tilt(i), m.yaw(i), m.in_3sigma(i), 1e3 * log.cpu(i));
    end
    fprintf('%s, seed %d: position RMSE %s m, raw GPS %.2f m\n', ...
        scenario, seed, mat2str(m.pos, 3), m.gps);
end
fclose(fid);
end
