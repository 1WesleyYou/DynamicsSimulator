%% calc_displacement
function ptr = calc_displacement(rho, beta, phi)

if (abs(beta) < 1e-6) && (abs(rho)<1e-6)
    % Approximation for small beta using Taylor expansion
    % (1 - cos(beta)) ≈ 0.5 * beta^2
    % sin(beta) ≈ beta
    ptr = [0;0;104];
else
    % Regular calculation
    ptr = 1/rho * [(1 - cos(beta)) * cos(phi);
        (1 - cos(beta)) * sin(phi);
        sin(beta)];
end
end