function [u, ctl] = waypoint_controller(x_est, omega, wp, ctl, params)
% WAYPOINT_CONTROLLER  Cascaded position, velocity and attitude control.
%   x_est : estimated [position; velocity; attitude]
%   omega : measured body rates (rad/s)
%   wp    : target waypoint in NED (m)
%   ctl   : controller memory (low-pass filtered velocity); pass [] at start
%   u     : [thrust (N); torques (Nm)]
if isempty(ctl)
    ctl.vel = x_est(4:6);
end
pos = x_est(1:3); att = x_est(7:9);
g = params.g(3);

ctl.vel = 0.95 * ctl.vel + 0.05 * x_est(4:6);
vel = ctl.vel;
err = wp - pos;

% Slow down inside a 15 m approach zone
approach  = min(max(norm(err) / 15, 0.3), 1);
v_max_xy  = max(1.0, 3.0 * approach);

% Position loop -> horizontal acceleration command
v_des = max(min(0.4 * err(1:2), v_max_xy), -v_max_xy);
a_xy  = max(min(0.9 * (v_des - vel(1:2)), 1.5), -1.5);
a_z   = max(min(0.5 * err(3) - 1.5 * vel(3), 1.5), -1.5);

% Thrust, compensated for tilt
tilt   = max(cos(att(1)) * cos(att(2)), 0.7);
thrust = params.mass * (g - a_z) / tilt;
thrust = max(min(thrust, 1.8 * params.mass * g), 0.4 * params.mass * g);

% Desired attitude: tilt towards the commanded acceleration, face the waypoint
c = cos(att(3)); s = sin(att(3));
max_tilt  = deg2rad(12);
pitch_des = max(min(-( c * a_xy(1) + s * a_xy(2)) / g, max_tilt), -max_tilt);
roll_des  = max(min( (-s * a_xy(1) + c * a_xy(2)) / g, max_tilt), -max_tilt);
if norm(err(1:2)) > 3
    yaw_des = atan2(err(2), err(1));
else
    yaw_des = att(3);
end

% Attitude PD loop
att_err = [roll_des - att(1); pitch_des - att(2); wrap_to_pi(yaw_des - att(3))];
att_err = max(min(att_err, 0.5), -0.5);
tau = diag(params.I) .* (12 * att_err - 6 * omega);
tau = max(min(tau, 0.05), -0.05);
u = [thrust; tau];
end
