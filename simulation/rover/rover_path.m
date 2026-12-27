function [accel, omega] = rover_path(t)
% ROVER_PATH  Commanded forward acceleration and yaw rate at time t.
%   One 60 s cycle: 5 s pause, then four 13.75 s legs. Each leg accelerates to
%   1 m/s, cruises, brakes to rest and turns 90 degrees on the spot.
tau = mod(t, 60) - 5;
accel = 0; omega = 0;
if tau < 0, return, end
leg = mod(tau, 13.75);
if leg < 2
    accel = 0.5;
elseif leg >= 8 && leg < 10
    accel = -0.5;
elseif leg >= 11 && leg < 13
    omega = pi / 4;
end
end
