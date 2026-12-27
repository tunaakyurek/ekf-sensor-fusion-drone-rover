function [x, P] = rover_ekf_update(x, P, type, z, sigma)
% ROVER_EKF_UPDATE  Fuse a measurement or a motion constraint (Joseph form).
%   'gps'   world position [m]             'mag'   heading [rad]
%   'wheel' body-frame velocity [m/s]      'nhc'   zero lateral body velocity
%   'zupt'  zero velocity                  'zaru'  zero yaw rate; z is the raw gyro
c = cos(x(3)); s = sin(x(3));
v = x(4:5);
switch type
    case 'gps'
        H = [eye(2), zeros(2, 6)];
        y = z - x(1:2);
    case 'mag'
        H = [0 0 1 0 0 0 0 0];
        y = mod(z - x(3) + pi, 2*pi) - pi;
    case 'wheel'
        H = zeros(2, 8);
        H(:, 4:5) = [c, s; -s, c];
        H(:, 3)   = [-s, c; -c, -s] * v;
        y = z - [c, s; -s, c] * v;
    case 'nhc'
        H = zeros(1, 8);
        H(4:5) = [-s, c];
        H(3)   = -c * v(1) - s * v(2);
        y = -[-s, c] * v;
    case 'zupt'
        H = [zeros(2, 3), eye(2), zeros(2, 3)];
        y = -v;
    case 'zaru'                       % at rest the gyro reads its own bias
        H = [zeros(1, 7), 1];
        y = z - x(8);
    otherwise
        error('Unknown update: %s', type);
end
R = sigma^2 * eye(numel(y));
S = H * P * H' + R;
K = P * H' / S;
x = x + K * y;
x(3) = mod(x(3) + pi, 2*pi) - pi;
A = eye(8) - K * H;
P = A * P * A' + K * R * K';
P = (P + P') / 2;
end
