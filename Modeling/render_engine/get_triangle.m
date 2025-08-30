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