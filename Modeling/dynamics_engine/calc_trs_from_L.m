function trs = calc_trs_from_L(L)
[rho, phi, beta] = calc_euler_notation(L);
ptr = calc_displacement(rho, beta, phi);
rot = compute_rotation_matrix(phi,beta);
trs = [rot, ptr;0, 0, 0, 1];
end