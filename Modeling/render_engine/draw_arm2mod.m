function draw_arm2mod(trs1_end, trs2_end)
global rigid_len_0;
global rigid_len_1;
global rigid_len_2;

%% === 画 rigid0 (最底部)
dir0 = eye(4) * [0; 0; 1; 0];  % 初始方向是 z 轴
trs0 = eye(4) + [zeros(4,3), rigid_len_0 * dir0];  % rigid0 的末端变换
ptr0 = trs0 * [0;0;0;1];
ptr0 = ptr0(1:3);
base0 = [0;0;0];
draw_rigid(ptr0, base0);

%% === rigid1 和 rigid2
dir1 = trs1_end * [0; 0; 1; 0];
dir2 = trs2_end * [0; 0; 1; 0];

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

%% === end effector
draw_panel(trs2);

%% === 画各段柔性结构
draw_section(trs0, trs1_end);  % 原 rigid0 → section1
draw_section(trs1, trs2_end);  % section2
end