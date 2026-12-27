function log = simulate_rover(configs, seed, params, duration)
% SIMULATE_ROVER  Drive repeated square laps and compare aiding configurations.
%   configs : cell array; each entry lists the updates one filter may use, e.g.
%             {{'gps','mag'}, {'gps','mag','nhc','zupt','zaru'}}
%   Every filter sees the same truth and the same sensor samples.
if nargin < 3 || isempty(params),   params = rover_parameters(); end
if nargin < 4 || isempty(duration), duration = 300; end
rand('state', seed); randn('state', seed);

dt = params.dt; N = round(duration / dt); s = params.sigma;
nc = numel(configs);
b_accel = params.bias.accel * randn(2, 1);
b_gyro  = params.bias.gyro * randn;

pos = [0; 0]; theta = 0; speed = 0;
x0 = [s.gps * randn(2, 1); s.mag * randn; zeros(5, 1)];
P0 = diag([s.gps, s.gps, s.mag, 0.05, 0.05, params.bias.accel, params.bias.accel, params.bias.gyro]).^2;
for i = 1:nc, x{i} = x0; P{i} = P0; end

log.t = (1:N) * dt;
log.truth = zeros(5, N);
log.gps = nan(2, N);
log.est = zeros(8, N, nc);
win = params.still.window;
buf = nan(3, win);

for k = 1:N
    [a_fwd, omega] = rover_path((k-1) * dt);
    % IMU: forward acceleration, centripetal acceleration and yaw rate
    accel = [a_fwd; speed * omega] + b_accel + s.accel * randn(2, 1);
    gyro  = omega + b_gyro + s.gyro * randn;

    % Truth: a unicycle that never slides sideways
    pos   = pos + dt * speed * [cos(theta); sin(theta)];
    theta = mod(theta + dt * omega + pi, 2*pi) - pi;
    speed = max(speed + dt * a_fwd, 0);

    gps   = pos + s.gps * randn(2, 1);
    mag   = mod(theta + s.mag * randn + pi, 2*pi) - pi;
    wheel = [speed * (1 - params.wheel_slip); 0] + s.wheel * randn(2, 1);

    % Stationarity detector works on raw samples, never on the truth
    buf(:, mod(k-1, win) + 1) = [accel; gyro];
    still = k > win ...
        && all(std(buf(1:2, :), 0, 2) < params.still.accel_std) ...
        && all(abs(mean(buf(1:2, :), 2)) < params.still.accel_mean) ...
        && max(abs(buf(3, :))) < params.still.gyro_abs;

    for i = 1:nc
        use = configs{i};
        [xi, Pi] = rover_ekf_predict(x{i}, P{i}, accel, gyro, dt, params.q);
        if mod(k, round(params.Ts.gps/dt)) == 0 && any(strcmp(use, 'gps'))
            [xi, Pi] = rover_ekf_update(xi, Pi, 'gps', gps, s.gps);
        end
        if mod(k, round(params.Ts.mag/dt)) == 0 && any(strcmp(use, 'mag'))
            [xi, Pi] = rover_ekf_update(xi, Pi, 'mag', mag, s.mag);
        end
        if mod(k, round(params.Ts.wheel/dt)) == 0 && any(strcmp(use, 'wheel'))
            [xi, Pi] = rover_ekf_update(xi, Pi, 'wheel', wheel, s.wheel);
        end
        if mod(k, 10) == 0                       % constraints at 10 Hz
            est_speed = norm(xi(4:5));
            if any(strcmp(use, 'nhc')) && est_speed > 0.3
                [xi, Pi] = rover_ekf_update(xi, Pi, 'nhc', 0, s.nhc);
            end
            if still && est_speed < 0.4
                if any(strcmp(use, 'zupt')), [xi, Pi] = rover_ekf_update(xi, Pi, 'zupt', 0, s.zupt); end
                if any(strcmp(use, 'zaru')), [xi, Pi] = rover_ekf_update(xi, Pi, 'zaru', gyro, s.zaru); end
            end
        end
        x{i} = xi; P{i} = Pi;
        log.est(:, k, i) = xi;
    end
    if mod(k, round(params.Ts.gps/dt)) == 0, log.gps(:, k) = gps; end
    log.truth(:, k) = [pos; theta; speed * cos(theta); speed * sin(theta)];
end
end
