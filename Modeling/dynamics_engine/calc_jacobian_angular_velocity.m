function J = calc_jacobian_angular_velocity(eular)
phi = eular(2);
beta = eular(3);

a = 0;
b = -cos(phi) * sin(beta);
c = -sin(phi);
d = 0;
e = -sin(phi) * sin(beta);
f = cos(phi);
g = 0;
h = 1 - cos(beta);
i = 0;

J = [a, b, c;
    d, e, f;
    g, h, i];

% Debugging
if any(isnan(J(:))) || any(isinf(J(:)))
    error('NaN or Inf detected in J_angular_velocity!');
end
end