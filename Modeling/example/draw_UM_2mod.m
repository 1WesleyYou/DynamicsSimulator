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

global rigid_len_0;
rigid_len_0 = 38;

global rigid_len_1;
rigid_len_1 = 47;

global rigid_len_2;
rigid_len_2 = 29;

addpath(genpath('../dynamics_engine'));
addpath(genpath('../render_engine'));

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

J_LQ_new = [J11_new,zeros(3,3); zeros(3,3),J22_new];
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
global rigid_len_2;

init();  % 初始化图形窗口

% u_data = readmatrix('U_one_stroke_r30.txt');  % 读取目标 U 字母路径点
u_data = [20, 0; 0, 20];
results = zeros(6, 30);  % 用于保存每个末端位姿
trajectory = [];  % 保存末端轨迹点
L1 = [104,104,104];
L2 = [104,104,104];

for i = 1:length(u_data)
    target_e = [u_data(i,1); u_data(i,2); 270; 0; 0; 1];

    % 控制参数
    number_of_iteration = 100;
    K_p = 1.15;
    lambda = 4.2;

    delta_L = zeros(1,6);
    [J_new, trs1, trs2] = iteration(L1, L2);
    L1_new = L1;
    L2_new = L2;

    base2_new = trs2 * [0;0;0;1];
    dir2_new = trs2 * [0;0;1;0];
    now_e = [base2_new(1:3); dir2_new(1:3)];
    e = target_e - now_e;

    for j = 1:number_of_iteration
        pause(0.001);
        cla;
        draw_panel(eye(4));
        draw_arm2mod(trs1, trs2);

        delta_L = calc_delta_L_partial_optimal2(J_new, e, K_p, lambda, transpose([L1_new, L2_new]));

        L1_new = L1_new + delta_L(1:3);
        L2_new = L2_new + delta_L(4:6);

        base2_new = trs2 * [0;0;0;1];
        dir2_new = trs2 * [0;0;1;0];
        now_e = [base2_new(1:3); dir2_new(1:3)];
        e = target_e - now_e;

        if norm(e(1:3)) < 0.5
            break;
        end

        [J_new, trs1, trs2] = iteration(L1_new, L2_new);
    end

    % 计算 rigid2 顶端点（用于轨迹）
    dir2_unit = trs2 * [0; 0; 1; 0];
    dir2_unit = dir2_unit(1:3);
    end_point = base2_new(1:3) + rigid_len_2 * dir2_unit;

    % 留下蓝色点
    plot3(end_point(1), end_point(2), end_point(3), 'bo', 'MarkerSize', 4, 'MarkerFaceColor', 'b');

    % 添加到轨迹中
    trajectory = [trajectory, end_point];


    % 保存位姿
    results(:, i) = now_e;

    % 更新初始长度
    L1 = L1_new;
    L2 = L2_new;
end

% 保存为 TXT 文件
writematrix(results', 'U_results_from_test1.txt', 'Delimiter', 'tab');

% 绘制轨迹连线
plot3(trajectory(1,:), trajectory(2,:), trajectory(3,:), 'r-', 'LineWidth', 2);
end
