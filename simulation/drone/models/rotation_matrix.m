function R = rotation_matrix(phi, theta, psi)
% ROTATION_MATRIX  Body-to-NED rotation for ZYX (yaw-pitch-roll) Euler angles.
cph = cos(phi);   sph = sin(phi);
cth = cos(theta); sth = sin(theta);
cps = cos(psi);   sps = sin(psi);
R = [cps*cth, cps*sth*sph - sps*cph, cps*sth*cph + sps*sph;
     sps*cth, sps*sth*sph + cps*cph, sps*sth*cph - cps*sph;
     -sth,    cth*sph,               cth*cph];
end
