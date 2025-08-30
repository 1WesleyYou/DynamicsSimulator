function draw_circle(start_pos, start_ang, center, beta,color)
% draw the initial circle
beta_vec = linspace(0,beta,1000);
radi = start_pos - center;
r = norm(radi);
ini_x = r * cos(beta_vec);
ini_y = r * sin(beta_vec);
ini_z = zeros(1,1000);

normal = cross(radi, start_ang);
normal = transpose(normal / norm(normal));
new_x = transpose(radi / norm(radi));
new_y = cross(normal, new_x);
Rot = [new_x, new_y, normal];

ini_cir = [ini_x; ini_y; ini_z];
new_cir = Rot * ini_cir;
new1 = center(1) + new_cir(1,:);
new2 = center(2) + new_cir(2,:);
new3 = center(3) + new_cir(3,:);

plot3(new1, new2, new3, color, 'LineWidth', 2.5);
plot3([center(1), new1(1000)], [center(2), new2(1000)], [center(3), new3(1000)], 'g--', 'LineWidth',1);
plot3([center(1), new1(1)], [center(2), new2(1)], [center(3), new3(1)], 'g--', 'LineWidth',1);
end