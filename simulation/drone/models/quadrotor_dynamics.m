function x_dot = quadrotor_dynamics(x, u, params)
% QUADROTOR_DYNAMICS  12-state rigid-body truth model of a multirotor.
%   x = [position(3); velocity(3); attitude(3); body rates(3)], NED frame,
%       attitude as [roll; pitch; yaw] in rad.
%   u = [thrust (N); roll, pitch, yaw torque (Nm)]. Thrust acts along -z body.
vel   = x(4:6);
att   = x(7:9);
omega = x(10:12);

R     = rotation_matrix(att(1), att(2), att(3));
accel = params.g + (R * [0; 0; -u(1)] - params.drag_coeff * vel) / params.mass;

% Euler's rigid-body equation: I*omega_dot = tau - omega x (I*omega)
h = params.I * omega;
gyroscopic = [omega(2)*h(3) - omega(3)*h(2);
              omega(3)*h(1) - omega(1)*h(3);
              omega(1)*h(2) - omega(2)*h(1)];
omega_dot = params.I \ (u(2:4) - gyroscopic);

x_dot = [vel; accel; euler_rate_matrix(att(1), att(2)) * omega; omega_dot];
end
