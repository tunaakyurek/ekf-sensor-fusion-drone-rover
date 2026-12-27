function F = imu_jacobian(x, imu, dt)
% IMU_JACOBIAN  Discrete state-transition Jacobian of the strapdown model.
%   F = I + dt * df/dx, evaluated at the state x and the IMU sample imu.
phi = x(7); theta = x(8); psi = x(9);
f = imu(1:3); w = imu(4:6);
cph = cos(phi);   sph = sin(phi);
cth = cos(theta); sth = sin(theta);
cps = cos(psi);   sps = sin(psi);
if abs(cth) < 1e-6
    cth = 1e-6 * sign(cth + (cth == 0));
end
tth = sth / cth; sec = 1 / cth;

% Partial derivatives of R(phi, theta, psi)
dR_dphi   = [0, cps*sth*cph + sps*sph, -cps*sth*sph + sps*cph;
             0, sps*sth*cph - cps*sph, -sps*sth*sph - cps*cph;
             0, cth*cph,               -cth*sph];
dR_dtheta = [-cps*sth, cps*cth*sph, cps*cth*cph;
             -sps*sth, sps*cth*sph, sps*cth*cph;
             -cth,     -sth*sph,    -sth*cph];
dR_dpsi   = [-sps*cth, -sps*sth*sph - cps*cph, -sps*sth*cph + cps*sph;
              cps*cth,  cps*sth*sph - sps*cph,  cps*sth*cph + sps*sph;
              0,        0,                      0];

% Partial derivatives of the Euler-rate matrix
dE_dphi   = [0, cph*tth, -sph*tth; 0, -sph, -cph; 0, cph*sec, -sph*sec];
dE_dtheta = [0, sph*sec^2, cph*sec^2; 0, 0, 0; 0, sph*tth*sec, cph*tth*sec];

F = eye(9);
F(1:3, 4:6) = dt * eye(3);
F(4:6, 7:9) = dt * [dR_dphi*f, dR_dtheta*f, dR_dpsi*f];
F(7:9, 7:8) = F(7:9, 7:8) + dt * [dE_dphi*w, dE_dtheta*w];
end
