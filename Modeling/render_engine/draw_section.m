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
draw_arm_sec(transpose(t0(1:3,1)), transpose(t1(1:3,1)), st_dir, 'r');
draw_arm_sec(transpose(t0(1:3,2)), transpose(t1(1:3,2)), st_dir, 'r');
draw_arm_sec(transpose(t0(1:3,3)), transpose(t1(1:3,3)), st_dir, 'r');
draw_panel(trs_st);
draw_panel(trs_end);
end
