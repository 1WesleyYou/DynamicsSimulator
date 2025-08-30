function [J_L2Q, J_Q2v, J_Q2w] = calc_jacobian_L2Task(L)
[rho,phi,beta] = calc_euler_notation(L);
J_L2Q = calc_jacobian_LQ([rho, phi, beta]);
J_Q2v = calc_jacobian_velocity([rho,phi,beta]);
J_Q2w = calc_jacobian_angular_velocity([rho,phi,beta]);
end