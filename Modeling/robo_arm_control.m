global r;
r = 20*sqrt(3);
global v1;
v1 = [r; 0 ;0 ;1];
v2 = [-r/2; r/2*sqrt(3); 0; 1];
v3 = [-r/2; -r/2*sqrt(3); 0; 1];

global vs;
vs = [v1, v2,v3];

global init_dir_ptr;
init_dir_ptr = [0; 0; 1];

global rigid_len_1;
rigid_len_1 = 49;

global rigid_len_2;
rigid_len_2 = 21.5;

main();

function init()
figure;
axis([-250 250 -150 150 0 300]);
hold on;
xlabel('X');
ylabel('Y');
zlabel('Z');
view(3);
grid on;
base_square_x = [.5 .5 -.5 -.5];
base_square_y = [.5 -.5 -.5 .5];
fill(base_square_x, base_square_y, 'y');
end



function test_orthogonality(trs)
global r;
v = [r; 0 ;0 ;0];
disp(trs);

a = trs*v;
b = a(1:3,:);
c = [0;0;1;0];
d = trs*c;
e = d(1:3,:);
disp(b);
disp(e);
b'*e
end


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

function R = compute_rotation_matrix(phi, beta)
% 计算矩阵元素
a = cos(beta) * cos(phi)^2 + sin(phi)^2;
b = (-1 + cos(beta)) * cos(phi) * sin(phi);
c = cos(phi) * sin(beta);
d = sin(beta) * sin(phi);
e = cos(beta);
f = cos(beta) * sin(phi)^2 + cos(phi)^2;

% 构造旋转矩阵
R = [ a,   b,  c;
    b,   f,  d;
    -c,   -d,  e];
end

function ptr = calc_displacement(rho, beta, phi)

% Calculate displacement
if (abs(beta) < 1e-6) && (abs(rho)<1e-6)
    % Approximation for small beta using Taylor expansion
    % (1 - cos(beta)) ≈ 0.5 * beta^2
    % sin(beta) ≈ beta
    ptr = [0;0;100];
else
    % Regular calculation
    ptr = 1/rho * [(1 - cos(beta)) * cos(phi);
        (1 - cos(beta)) * sin(phi);
        sin(beta)];
end
end

function trs = calc_trs_from_L(L)
[rho, phi, beta] = calc_euler_notation(L);
ptr = calc_displacement(rho, beta, phi);
rot = compute_rotation_matrix(phi,beta);
trs = [rot, ptr;0, 0, 0, 1];
end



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

function J = calc_jacobian_velocity(eular)
rho = eular(1);
phi = eular(2);
beta = eular(3);

if beta == 0
    warning('Division by zero in Jacobian calculation, setting beta = 1e-6');
    beta = 1e-6; % Small epsilon to avoid NaN
end

if rho == 0
    warning('Division by zero in Jacobian calculation, setting rho = 1e-6');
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

function [J_L2Q, J_Q2v, J_Q2w] = calc_jacobian_L2Task(L)
[rho,phi,beta] = calc_euler_notation(L);
J_L2Q = calc_jacobian_LQ([rho, phi, beta]);
J_Q2v = calc_jacobian_velocity([rho,phi,beta]);
J_Q2w = calc_jacobian_angular_velocity([rho,phi,beta]);
end

function v = normalized(vini)
ipt = vini(4:6) * 89;
ipt2 = vini(1:3);
v = [ipt2;ipt];
end

function delta_L = calc_delta_L_partial_optimal(J, e, K_p, lambda, L)
% 增加容差检查
if norm(e) < 1e-6
    delta_L = zeros(6, 1);
    return;
end


% 定义目标函数
fun = @(delta_L) norm(normalized(J * delta_L - K_p * e))^2 + lambda^2 * norm(delta_L)^2;

% 初始猜测
delta0 = zeros(6, 1);

% 约束条件（下界与上界）
lb = 50 * ones(6,1) - L;
ub = 100 * ones(6,1) - L;

% 优化选项，采用SQP算法
options = optimoptions('fmincon', 'Display', 'off', 'Algorithm', 'sqp');

% 优化求解
delta_L = transpose(fmincon(fun, delta0, [], [], [], [], lb, ub, [], options));
end

function [tri_x, tri_y, tri_z] = get_triangle(trs)
len_base = 60 / sqrt(3);
tri_x = [len_base -len_base /2  -len_base / 2];
tri_y = [0 30 -30];
tri_z = [0 0 0];
M = [tri_x; tri_y; tri_z; 1 1 1];
M1 = trs * M;
tri_x = M1(1,:);
tri_y = M1(2,:);
tri_z = M1(3,:);
end

function draw_panel(trs)
[tri_x, tri_y, tri_z] = get_triangle(trs);
fill3(tri_x, tri_y, tri_z, 'y');
end

function center1 = find_center(start, ends, st_dir, beta)
d = ends - start;
d_len = norm(d);
norms = cross(d, st_dir);
rad = cross (st_dir, norms);
rad = rad / norm(norms) * (d_len / 2 / sin(beta /2));
center1 = rad + start;
% fill3([start(1) ends(1) center1(1)], [start(2) ends(2) center1(2)], [start(3) ends(3) center1(3)], 'y');
end

function draw_rigid(base, ptr)
plot3([base(1), ptr(1)], [base(2), ptr(2)], [base(3), ptr(3)], ...
    'b-', 'LineWidth',2);
end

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

plot3(new1, new2, new3, color, 'LineWidth',2);
plot3([center(1), new1(1000)], [center(2), new2(1000)], [center(3), new3(1000)], 'g--', 'LineWidth',1);
plot3([center(1), new1(1)], [center(2), new2(1)], [center(3), new3(1)], 'g--', 'LineWidth',1);
end

function draw_arm_sec(st, ends, st_dir, color)
displace = ends - st;

% Check if the displacement vector and start direction are parallel
if norm(cross(displace, st_dir)) < 1e-10
    % If they are parallel, draw a straight line
    line([st(1), ends(1)], [st(2), ends(2)], [st(3), ends(3)], 'Color', color);
else
    % Otherwise, proceed with the original logic
    beta = 2 * acos((displace * st_dir) / norm(displace));
    center = find_center(st, ends, st_dir, beta);
    draw_circle(st, st_dir, center, beta, color);
end
end

function draw_section(trs_st, trs_end)
global vs;
init_dir = [0;0;1;0];
init_pos = [0;0;0;1];
st_dir = (trs_st * init_dir);
st_dir = st_dir(1:3);
st_pos = (trs_st * init_pos);
st_pos = st_pos(1:3);
end_pos = (trs_end * init_pos);
end_pos = end_pos(1:3);

% draw center
draw_arm_sec(transpose(st_pos), transpose(end_pos),st_dir,'r');
% draw 3 origamis
t0 = trs_st * vs;
t1 = trs_end * vs;
draw_arm_sec(transpose(t0(1:3,1)), transpose(t1(1:3,1)), st_dir, 'g');
draw_arm_sec(transpose(t0(1:3,2)), transpose(t1(1:3,2)), st_dir, 'g');
draw_arm_sec(transpose(t0(1:3,3)), transpose(t1(1:3,3)), st_dir, 'g');
draw_panel(trs_st);
draw_panel(trs_end);
end

function draw_everything(trs1_end, trs2_end)
global rigid_len_1;
global rigid_len_2;

dir1 = trs1_end * [0;0;1;0];
dir2 = trs2_end * [0;0;1;0];

trs1 = trs1_end + [zeros(4,3), rigid_len_1 * dir1];
trs2 = trs2_end + [zeros(4,3), rigid_len_2 * dir2];

ptr1 = trs1 * [0;0;0;1];
ptr2 = trs2 * [0;0;0;1];
ptr1 = ptr1(1:3);
ptr2 = ptr2(1:3);

base1 = trs1_end(1:3, 4);
base2 = trs2_end(1:3, 4);

draw_rigid(ptr1, base1);
draw_rigid(ptr2, base2);

draw_panel(trs2);  % draw end effector

draw_section(eye(4), trs1_end);  % original version
draw_section(trs1, trs2_end);
end

function [J_new, trs1, trs2] = iteration(L1_new,L2_new)
global rigid_len_1;

% new section 1
trs1 = calc_trs_from_L(L1_new);
dir1 = trs1 * [0;0;1;0];
trs1_rigid = trs1 + [zeros(4,3), rigid_len_1 * dir1];

% new section 2
trs2_single = calc_trs_from_L(L2_new);
trs2 = trs1_rigid * trs2_single;

r1 = trs1(1:3,1:3);
p2 = trs2_single(1:3,4);

[J11_new, J_v1_new, J_w1_new] = calc_jacobian_L2Task(L1_new);
[J22_new, J_v2_new, J_w2_new] = calc_jacobian_L2Task(L2_new);

r1p2 = r1*p2;
asymm = [0 -r1p2(3) r1p2(2); r1p2(3) 0 -r1p2(1); -r1p2(2) r1p2(1) 0];

J_vw12 = [J_v1_new - asymm * J_w1_new, r1 * J_v2_new; J_w1_new, r1 * J_w2_new];

if any(isnan(J11_new(:))) || any(isinf(J11_new(:)))
    error('NaN or Inf detected in J11_new!');
end
if any(isnan(J22_new(:))) || any(isinf(J22_new(:)))
    error('NaN or Inf detected in J22_new!');
end

%J_LQ_new = [J11_new,zeros(3,3);J11_new,J22_new];
J_LQ_new = [J11_new,zeros(3,3);zeros(3,3),J22_new];
J_vw_new = [J_v1_new,J_v2_new;J_w1_new,J_w2_new];

if any(isnan(J_LQ_new(:))) || any(isinf(J_LQ_new(:)))
    error('NaN or Inf detected in J_LQ_new!');
end
if any(isnan(J_vw_new(:))) || any(isinf(J_vw_new(:)))
    error('NaN or Inf detected in J_vw_new!');
end

J_new = J_vw12 * pinv(J_LQ_new);
end



function main()
init();

% constants
% target_e = [-36.019280600913890;-6.627890049990840;1.544676263953121e+02;-0.758985994901620;-0.327326917312905;0.562847535968338];
target = [150;0;159;1;0;0];
number_of_iteration = 100;
K_p = 1;
lambda = 4.65;

delta_L = [0,0,0,0,0,0];
L1 = [90,80,60];
L2 = [50,70,80];

pos_err = [];
ang_err = [];

[J_new, trs1, trs2] = iteration(L1, L2);

L1_new = L1;
L2_new = L2;

base2_new = trs2 * [0;0;0;1];
dir2_new = trs2 * [0;0;1;0];
current = [base2_new(1:3);dir2_new(1:3)];

err = target - current;

for i = 1 : number_of_iteration
    pause(0.02);
    cla;
    draw_panel(eye(4));
    draw_everything(trs1, trs2);

    delta_L = calc_delta_L_partial_optimal(J_new, err, K_p, lambda, transpose([L1_new, L2_new]));
    % delta_L = (J_new'*J_new + lambda^2 * eye(size(J_new,2))) \ (J_new' * (K_p * err));

    L1_new = L1_new + delta_L(1:3);
    L2_new = L2_new + delta_L(4:6);
    base2_new = trs2 * [0;0;0;1];
    dir2_new = trs2 * [0;0;1;0];
    current = [base2_new(1:3);dir2_new(1:3)];
    err = target - current;

    pos_err(end+1) = norm(err(1:3));
    ang_err(end+1) = norm(err(4:6));

    [J_new, trs1, trs2] = iteration(L1_new,L2_new);
end

disp('Target orientation:');
disp(target);
disp('Final orientation:');
disp(current);

time = 1:number_of_iteration;
figure;
subplot(1,2,1);
plot(time, pos_err);
subplot(1,2,2);
plot(time, ang_err);
end