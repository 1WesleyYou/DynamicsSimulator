function J = calc_jacobian_LQ(eular)
global r;
beta = eular(3);
phi = eular(2);
a = 1;
b = r*beta*sin(phi);
c = -r*cos(phi);
d = 1;
e = r*beta*sin(phi-2*pi/3);
f = -r*cos(2*pi/3-phi);
g = 1;
h = r*beta*sin(phi-4*pi/3);
i = -r*cos(4*pi/3-phi);

J = [a,b,c;
    d,e,f;
    g,h,i];
end