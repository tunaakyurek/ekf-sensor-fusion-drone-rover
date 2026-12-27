function export_mission(seed, out_file)
% EXPORT_MISSION  Fly one mission on the EKF-9 and store its time history.
%   Writes truth, latest GPS fix, estimate and predicted sigma every 0.1 s.
%   Example : export_mission(1, 'drone_mission_seed1.csv')
if nargin < 1, seed = 1; end
if nargin < 2, out_file = sprintf('drone_mission_seed%d.csv', seed); end
here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(here, 'models'), fullfile(here, 'filters'));

log = simulate_mission({'EKF-9'}, seed);
m   = error_metrics(log);
s   = find(~isnan(log.gps(1, :)));        % samples at which a GPS fix arrived
states = {'x','y','z','vx','vy','vz','roll','pitch','yaw'};
names  = [{'time'}, strcat('true_', states), {'gps_x','gps_y','gps_z'}, ...
          strcat('est_', states), strcat('sigma_', states)];

fid = fopen(out_file, 'w');
fprintf(fid, '%s\n', strjoin(names, ','));
fclose(fid);
M = [log.t(s)', log.truth(1:9, s)', log.gps(:, s)', log.est(:, s, 1)', log.sigma(:, s, 1)'];
dlmwrite(out_file, M, '-append', 'precision', '%.5f');
fprintf('seed %d: position RMSE %.3f m, raw GPS %.2f m\n', seed, m.pos(1), m.gps);
end
