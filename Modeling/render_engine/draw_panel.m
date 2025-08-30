function draw_panel(trs)
[tri_x, tri_y, tri_z] = get_triangle(trs);
fill3(tri_x, tri_y, tri_z, 'y');
end