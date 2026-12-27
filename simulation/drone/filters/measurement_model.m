function [y, H, R] = measurement_model(sensor, z, x, params)
% MEASUREMENT_MODEL  Innovation, Jacobian and noise for one sensor reading.
%   sensor : 'gps' (NED position), 'baro' (altitude) or 'mag' (heading)
%   x      : state whose first nine entries are position, velocity, attitude
n = numel(x);
switch sensor
    case 'gps'
        H = [eye(3), zeros(3, n-3)];
        y = z - x(1:3);
        R = params.R_gps;
    case 'baro'
        H = [0, 0, -1, zeros(1, n-3)];
        y = z + x(3);
        R = params.R_baro;
    case 'mag'
        H = [zeros(1, 8), 1, zeros(1, n-9)];
        y = wrap_to_pi(z - x(9));
        R = params.R_mag;
    otherwise
        error('Unknown sensor: %s', sensor);
end
end
