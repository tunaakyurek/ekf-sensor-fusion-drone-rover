function m = error_metrics(log, t_start)
% ERROR_METRICS  Root-mean-square errors of every filter after convergence.
%   RMSE values are 3-D norms. Samples before t_start (default 10 s) are left out.
if nargin < 2, t_start = 10; end
idx = log.t >= t_start;
g = log.gps(:, idx) - log.truth(1:3, idx);
g = g(:, ~isnan(g(1, :)));
m.gps = sqrt(mean(sum(g.^2, 1)));
for i = 1:numel(log.filters)
    e = log.est(:, idx, i) - log.truth(1:9, idx);
    e(7:9, :) = wrap_to_pi(e(7:9, :));
    m.pos(i)  = sqrt(mean(sum(e(1:3, :).^2, 1)));
    m.vel(i)  = sqrt(mean(sum(e(4:6, :).^2, 1)));
    m.tilt(i) = rad2deg(sqrt(mean(sum(e(7:8, :).^2, 1))));
    m.yaw(i)  = rad2deg(sqrt(mean(e(9, :).^2)));
    m.in_3sigma(i) = 100 * mean(mean(abs(e(1:3, :)) <= 3 * log.sigma(1:3, idx, i)));
end
end
