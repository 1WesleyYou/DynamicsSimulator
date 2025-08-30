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
rigid_len_1 = 34;

global rigid_len_2;
rigid_len_2 = 34;

global rigid_len_3;
rigid_len_3 = 42;

addpath(genpath('../dynamics_engine'));
addpath(genpath('../render_engine'));

main();

function init()
figure;
axis([-250 250 -150 150 0 500]);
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

function delta_L = calc_delta_L_partial_optimal3(J, e, K_p, lambda, L)
% 增加容差检查
if norm(e) < 1e-6
    delta_L = zeros(9, 1);
    return;
end

% 定义目标函数
fun = @(delta_L) norm(normalized(J * delta_L - K_p * e))^2 + lambda^2 * norm(delta_L)^2;

% 初始猜测
delta0 = zeros(9, 1);

% 约束条件（下界与上界）
lb = 54 * ones(9,1) - L;
ub = 104 * ones(9,1) - L;

% 优化选项，采用SQP算法
options = optimoptions('fmincon', 'Display', 'off', 'Algorithm', 'sqp');

% 优化求解
delta_L = transpose(fmincon(fun, delta0, [], [], [], [], lb, ub, [], options));
end

function v = normalized(vini)
ipt = vini(4:6) * 89;
ipt2 = vini(1:3);
v = [ipt2;ipt];
end

function draw_everything3(trs1_end, trs2_end, trs3_end)
global rigid_len_0;
global rigid_len_1;
global rigid_len_2;
global rigid_len_3;

dir0 = eye(4) * [0; 0; 1; 0];  % 初始方向是 z 轴
trs0 = eye(4) + [zeros(4,3), rigid_len_0 * dir0];  % rigid0 的末端变换
ptr0 = trs0 * [0;0;0;1];
ptr0 = ptr0(1:3);
base0 = [0;0;0];
draw_rigid(ptr0, base0);

dir1 = trs1_end * [0; 0; 1; 0];
dir2 = trs2_end * [0; 0; 1; 0];
dir3 = trs3_end * [0; 0; 1; 0];

trs1 = trs1_end + [zeros(4,3), rigid_len_1 * dir1];
trs2 = trs2_end + [zeros(4,3), rigid_len_2 * dir2];
trs3 = trs3_end + [zeros(4,3), rigid_len_3 * dir3];

ptr1 = trs1 * [0;0;0;1];
ptr2 = trs2 * [0;0;0;1];
ptr3 = trs3 * [0;0;0;1];
ptr1 = ptr1(1:3);
ptr2 = ptr2(1:3);
ptr3 = ptr3(1:3);

base1 = trs1_end(1:3, 4);
base2 = trs2_end(1:3, 4);
base3 = trs3_end(1:3, 4);

draw_rigid(ptr1, base1);
draw_rigid(ptr2, base2);
draw_rigid(ptr3, base3);

draw_panel(trs3);

draw_section(trs0, trs1_end);  % 原 rigid0 → section1
draw_section(trs1, trs2_end);  % section2
draw_section(trs2, trs3_end);
end

function [J_new, trs1, trs2, trs3] = iteration(L1_new,L2_new,L3_new)
global rigid_len_1;
global rigid_len_2;

% new section 1
trs1 = calc_trs_from_L(L1_new);
dir1 = trs1 * [0;0;1;0];
% trs1_rigid is the matrix that contains both the soft&rigid part of the 1st module
trs1_rigid = trs1 + [zeros(4,3), rigid_len_1 * dir1];

% new section 2
% trs2_single is the single module transformation matrix for the 2nd module
trs2_single = calc_trs_from_L(L2_new);
% trs2 is the combined matrix for first 2 modules
trs2 = trs1_rigid * trs2_single;
dir2 = trs2 * [0;0;1;0];
% trs2_rigid is total matrix that contains both soft&rigid part of the first 2 modules
trs2_rigid = trs2 + [zeros(4,3), rigid_len_2 * dir2];

% new section 3
trs3_single = calc_trs_from_L(L3_new);
trs3 = trs2_rigid * trs3_single;

r1 = trs1(1:3,1:3);
p2 = trs2_single(1:3,4);
r2 = trs2(1:3,1:3);  % r2 is total rotation of first 2 modules
p3 = trs3_single(1:3,4);

[J_LQ_11, J_v1_new, J_w1_new] = calc_jacobian_L2Task(L1_new);
[J_LQ_22, J_v2_new, J_w2_new] = calc_jacobian_L2Task(L2_new);
[J_LQ_33, J_v3_new, J_w3_new] = calc_jacobian_L2Task(L3_new);

r1p2 = r1*p2;
r2p3 = r2*p3;
asymm2 = [0 -r1p2(3) r1p2(2); r1p2(3) 0 -r1p2(1); -r1p2(2) r1p2(1) 0];
asymm3 = [0 -r2p3(3) r2p3(2); r2p3(3) 0 -r2p3(1); -r2p3(2) r2p3(1) 0];
J_v_2 = [J_v1_new - asymm2 * J_w1_new, r1 * J_v2_new];
J_w_2 = [J_w1_new, r1 * J_w2_new];
frame_rot_speed3 = asymm3 * J_w_2;
frame_trans_speed3 = [J_v_2 - frame_rot_speed3];

J_vw2 = [J_v_2; J_w_2];
J_vw3 = [frame_trans_speed3, r2 * J_v3_new; J_w_2, r2 * J_w3_new];

if any(isnan(J_LQ_11(:))) || any(isinf(J_LQ_11(:)))
    error('NaN or Inf detected in J11_new!');
end
if any(isnan(J_LQ_22(:))) || any(isinf(J_LQ_22(:)))
    error('NaN or Inf detected in J22_new!');
end
if any(isnan(J_LQ_33(:))) || any(isinf(J_LQ_33(:)))
    error('NaN or Inf detected in J22_new!');
end

J_LQ_new2 = [J_LQ_11,zeros(3,3); zeros(3,3),J_LQ_22];
J_LQ_new3 = [J_LQ_11, zeros(3,3), zeros(3,3);
    zeros(3,3), J_LQ_22, zeros(3,3);
    zeros(3,3), zeros(3,3), J_LQ_33];

% J_vw_new2 = [J_v1_new,J_v2_new;J_w1_new,J_w2_new];

if any(isnan(J_LQ_new2(:))) || any(isinf(J_LQ_new2(:)))
    error('NaN or Inf detected in J_LQ_new!');
end
% if any(isnan(J_vw_new2(:))) || any(isinf(J_vw_new2(:)))
%     error('NaN or Inf detected in J_vw_new!');
% end

J_new = J_vw3 * pinv(J_LQ_new3);
end


function main()
global rigid_len_2;

init();  % 初始化图形窗口

% u_data = [readmatrix('paths/H3.csv'); readmatrix('paths/D3.csv')];  % 读取目标 U 字母路径点
u_data = [readmatrix('paths/R3.csv')];  % 读取目标 U 字母路径点
% u_data = [20, 0; 0, 20];
results = zeros(6, 30);  % 用于保存每个末端位姿
trajectory = [];  % 保存末端轨迹点
L1 = [104,104,104];
L2 = [104,104,104];
L3 = [104,104,104];

for i = 1:length(u_data)
    target_e = [u_data(i,1); u_data(i,2); 360; 0; 0; 1];

    % 控制参数
    number_of_iteration = 100;
    K_p = 1.15;
    lambda = 4.2;

    % delta_L = zeros(1,9);
    [J_new, trs1, trs2, trs3] = iteration(L1, L2, L3);
    L1_new = L1;
    L2_new = L2;
    L3_new = L3;

    base3_new = trs3 * [0;0;0;1];
    dir3_new = trs3 * [0;0;1;0];
    now_e = [base3_new(1:3); dir3_new(1:3)];
    err = target_e - now_e;

    for j = 1:number_of_iteration
        % pause(0.001);
        cla;
        % draw_panel(eye(4));
        % draw_everything3(trs1, trs2, trs3);

        delta_L = calc_delta_L_partial_optimal3(J_new, err, K_p, lambda, transpose([L1_new, L2_new, L3_new]));

        L1_new = L1_new + delta_L(1:3);
        L2_new = L2_new + delta_L(4:6);
        L3_new = L3_new + delta_L(7:9);

        base3_new = trs3 * [0;0;0;1];
        dir3_new = trs3 * [0;0;1;0];
        now_e = [base3_new(1:3); dir3_new(1:3)];
        err = target_e - now_e;

        if norm(err(1:3)) < 0.5
            break;
        end

        [J_new, trs1, trs2, trs3] = iteration(L1_new, L2_new, L3_new);
    end

    % 计算 rigid2 顶端点（用于轨迹）
    dir2_unit = trs2 * [0; 0; 1; 0];
    dir2_unit = dir2_unit(1:3);
    end_point = base3_new(1:3) + rigid_len_2 * dir2_unit;

    % 留下蓝色点
    % plot3(end_point(1), end_point(2), end_point(3), 'bo', 'MarkerSize', 4, 'MarkerFaceColor', 'b');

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
% plot3(trajectory(1,:), trajectory(2,:), trajectory(3,:), 'r-', 'LineWidth', 2);
scatter3(trajectory(1,:), trajectory(2,:), trajectory(3,:), 22, 'r.');
end
