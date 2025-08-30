function draw_arm_sec(st, ends, st_dir, color)
displace = ends - st;

% Check if the displacement vector and start direction are parallel
if norm(cross(displace, st_dir)) < 1e-10
    % If they are parallel, draw a straight line
    line([st(1), ends(1)], [st(2), ends(2)], [st(3), ends(3)], 'Color', color, 'LineWidth', 2.5);
else
    % Otherwise, proceed with the original logic
    beta = 2 * acos((displace * st_dir) / norm(displace));
    center = find_center(st, ends, st_dir, beta);
    draw_circle(st, st_dir, center, beta, color);
end
end