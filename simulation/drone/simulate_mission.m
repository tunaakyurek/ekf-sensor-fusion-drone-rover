function log = simulate_mission(filters, seed, params, duration)
% SIMULATE_MISSION  Fly a waypoint mission and run several filters side by side.
%   filters  : cell array drawn from {'EKF-9','EKF-15','ESKF-15','UKF-9'}.
%              The first one closes the control loop; the others only observe.
%   seed     : random seed, so that every run can be repeated
%   log      : time history of the truth, the GPS fixes and every estimate
if nargin < 3 || isempty(params),   params = drone_parameters(); end
if nargin < 4 || isempty(duration), duration = 240; end
rand('state', seed); randn('state', seed);

waypoints = [0 0 0; 100 0 -10; 100 100 -20; 0 100 -30; 0 0 -20; 0 0 -2]';
wp_radius = 3;                                       % m

dt = params.Ts.IMU;
N  = round(duration / dt);
every = struct('gps',  round(params.Ts.GPS  / dt), ...
               'baro', round(params.Ts.Baro / dt), ...
               'mag',  round(params.Ts.Mag  / dt));

% Truth starts on the ground; the filters start from a perturbed guess
x = zeros(12, 1);
nf = numel(filters);
est = cell(1, nf); P = cell(1, nf);
x0 = chol(params.P0, 'lower') * randn(9, 1);
for i = 1:nf
    if any(strcmp(filters{i}, {'EKF-15', 'ESKF-15'}))
        est{i} = [x0; zeros(6, 1)];
        P{i}   = blkdiag(params.P0, params.P0_bias);
    else
        est{i} = x0;
        P{i}   = params.P0;
    end
end

log.t = (0:N-1) * dt;
log.filters = filters;
log.waypoints = waypoints;
log.wp_time = nan(1, size(waypoints, 2));
log.truth = zeros(12, N);
log.gps = nan(3, N);
log.est = zeros(9, N, nf);
log.sigma = zeros(9, N, nf);
log.cpu = zeros(1, nf);

wp = 2; bias = []; ctl = []; omega = zeros(3, 1);
for k = 1:N
    % Control acts on the estimate of the first filter and on the gyro only
    [u, ctl] = waypoint_controller(est{1}(1:9), omega, waypoints(:, wp), ctl, params);
    if norm(est{1}(1:3) - waypoints(:, wp)) < wp_radius && isnan(log.wp_time(wp))
        log.wp_time(wp) = log.t(k);
        wp = min(wp + 1, size(waypoints, 2));
    end

    % Truth: fourth-order Runge-Kutta
    k1 = quadrotor_dynamics(x, u, params);
    k2 = quadrotor_dynamics(x + dt/2 * k1, u, params);
    k3 = quadrotor_dynamics(x + dt/2 * k2, u, params);
    k4 = quadrotor_dynamics(x + dt * k3, u, params);
    x_next = x + dt/6 * (k1 + 2*k2 + 2*k3 + k4);
    accel  = (x_next(4:6) - x(4:6)) / dt;
    [s, bias] = sensor_model(x, x_next, accel, bias, params);
    x = x_next;
    x(7:9) = wrap_to_pi(x(7:9));
    omega = s.imu(4:6);

    for i = 1:nf
        tic_id = tic;
        [est{i}, P{i}] = filter_step(filters{i}, est{i}, P{i}, s, k, every, params);
        log.cpu(i) = log.cpu(i) + toc(tic_id);
        log.est(:, k, i)   = est{i}(1:9);
        log.sigma(:, k, i) = sqrt(diag(P{i}(1:9, 1:9)));
    end
    if mod(k, every.gps) == 0, log.gps(:, k) = s.gps; end
    log.truth(:, k) = x;
end
log.cpu = log.cpu / N;
end

function [x, P] = filter_step(name, x, P, s, k, every, params)
switch name
    case {'EKF-9', 'EKF-15'}, predict = @ekf_predict;  update = @ekf_update;
    case 'ESKF-15',           predict = @eskf_predict; update = @eskf_update;
    case 'UKF-9',             predict = @ukf_predict;  update = @ukf_update;
    otherwise, error('Unknown filter: %s', name);
end
[x, P] = predict(x, P, s.imu, params);
if mod(k, every.gps)  == 0, [x, P] = update(x, P, 'gps',  s.gps,  params); end
if mod(k, every.baro) == 0, [x, P] = update(x, P, 'baro', s.baro, params); end
if mod(k, every.mag)  == 0, [x, P] = update(x, P, 'mag',  s.mag,  params); end
end
