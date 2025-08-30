function J = calc_jacobian_velocity(eular)
rho = eular(1);
phi = eular(2);
beta = eular(3);

if beta == 0
    % warning('Division by zero in Jacobian calculation, setting beta = 1e-6');
    beta = 1e-6; % Small epsilon to avoid NaN
end

if rho == 0
    % warning('Division by zero in Jacobian calculation, setting rho = 1e-6');
    rho = 1e-6; % Small epsilon to avoid NaN
end

a = ((1 - cos(beta)) * cos(phi)) / beta;
b = ((-1 + cos(beta)) * sin(phi)) / rho;
c = (cos(phi) * (-1 + cos(beta) + beta * sin(beta))) / (rho * beta);
d = ((1 - cos(beta)) * sin(phi)) / beta;
e = ((1 - cos(beta)) * cos(phi)) / rho;
f = (sin(phi) * (-1 + cos(beta) + beta * sin(beta))) / (rho * beta);
g = sin(beta) / beta;
h = 0;
i = (-sin(beta) + beta * cos(beta)) / (rho * beta);

J = [a, b, c;
    d, e, f;
    g, h, i];

% Debugging
if any(isnan(J(:))) || any(isinf(J(:)))
    error('NaN or Inf detected in J_velocity!');
end
end