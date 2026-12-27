function E = euler_rate_matrix(phi, theta)
% EULER_RATE_MATRIX  Map body rates [p; q; r] to ZYX Euler-angle rates.
cth = cos(theta);
if abs(cth) < 1e-6
    cth = 1e-6 * sign(cth + (cth == 0));   % guard against gimbal lock
end
tth = sin(theta) / cth;
E = [1, sin(phi)*tth, cos(phi)*tth;
     0, cos(phi),     -sin(phi);
     0, sin(phi)/cth, cos(phi)/cth];
end
