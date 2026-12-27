function run_rover_ablation(seeds, out_file, traj_file)
% RUN_ROVER_ABLATION  Measure what each aiding source adds to the rover EKF.
%   Writes one row per seed and configuration. The optional third argument
%   stores the first run (truth, GPS and the last configuration) for plotting.
if nargin < 1, seeds = 1:10; end
if nargin < 2, out_file = 'rover_ablation.csv'; end
addpath(fileparts(mfilename('fullpath')));

names = {'GNSS', 'GNSS + heading', 'GNSS + heading + constraints', ...
         'GNSS + heading + constraints + wheel odometry'};
configs = {{'gps'}, {'gps','mag'}, {'gps','mag','nhc','zupt','zaru'}, ...
           {'gps','mag','nhc','zupt','zaru','wheel'}};

fid = fopen(out_file, 'w');
fprintf(fid, 'seed,configuration,gps_rmse_m,position_rmse_m,velocity_rmse_mps,heading_rmse_deg\n');
for seed = seeds(:)'
    log = simulate_rover(configs, seed);
    idx = log.t > 20;
    g = log.gps(:, idx) - log.truth(1:2, idx); g = g(:, ~isnan(g(1, :)));
    gps = sqrt(mean(sum(g.^2, 1)));
    for i = 1:numel(configs)
        e = log.est(1:5, idx, i) - log.truth(:, idx);
        e(3, :) = mod(e(3, :) + pi, 2*pi) - pi;
        r = [gps, sqrt(mean(sum(e(1:2, :).^2, 1))), sqrt(mean(sum(e(4:5, :).^2, 1))), ...
             rad2deg(sqrt(mean(e(3, :).^2)))];
        fprintf(fid, '%d,%s,%.4f,%.4f,%.4f,%.4f\n', seed, names{i}, r);
        fprintf('seed %d  %-46s position %.3f m, heading %.2f deg (raw GPS %.2f m)\n', ...
            seed, names{i}, r(2), r(4), r(1));
    end
    if nargin > 2 && seed == seeds(1)
        s = 10:10:numel(log.t);                   % includes every GPS fix
        M = [log.t(s)', log.truth(1:3, s)', log.gps(:, s)', log.est(1:3, s, end)'];
        traj = fopen(traj_file, 'w');
        fprintf(traj, 'time,true_x,true_y,true_heading,gps_x,gps_y,ekf_x,ekf_y,ekf_heading\n');
        fclose(traj);
        dlmwrite(traj_file, M, '-append', 'precision', '%.4f');
    end
end
fclose(fid);
end
