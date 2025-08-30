function [rho, phi, beta] = calc_euler_notation(L)
global r;

if length(L) ~= 3
    error('Input L must be a vector of 3 elements: [L1, L2, L3]');
end

L1 = L(1);
L2 = L(2);
L3 = L(3);

L_avg = (L1 + L2 + L3) / 3;

% Compute beta
expr = L1*L1 + L2*L2 + L3*L3 - L1*L2 - L2*L3 - L1*L3;
if expr < 0
    warning('Negative value in sqrt(), setting beta = 0');
    beta = 0;
else
    beta = 2 * sqrt(expr) / (3 * r);
end

% Compute phi
phi = -atan2(3 * (L2 - L3), sqrt(3) * (L2 + L3 - 2 * L1));

% Compute rho
if L_avg == 0
    warning('Division by zero in rho calculation, setting rho = 0');
    rho = 0;
else
    rho = beta / L_avg;
end

% Check if any of these values are NaN
if any(isnan([rho, phi, beta])) || any(isinf([rho, phi, beta]))
    error('NaN or Inf detected in rho, phi, or beta!');
end
end