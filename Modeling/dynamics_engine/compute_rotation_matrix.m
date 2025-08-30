function R = compute_rotation_matrix(phi, beta)
a = cos(beta) * cos(phi)^2 + sin(phi)^2;
b = (-1 + cos(beta)) * cos(phi) * sin(phi);
c = cos(phi) * sin(beta);
d = sin(beta) * sin(phi);
e = cos(beta);
f = cos(beta) * sin(phi)^2 + cos(phi)^2;

R = [ a, b, c;
    b, f, d;
    -c, -d, e];
end