function center1 = find_center(start, ends, st_dir, beta)
d = ends - start;
d_len = norm(d);
norms = cross(d, st_dir);
rad = cross (st_dir, norms);
rad = rad / norm(norms) * (d_len / 2 / sin(beta /2));
center1 = rad + start;
% fill3([start(1) ends(1) center1(1)], [start(2) ends(2) center1(2)], [start(3) ends(3) center1(3)], 'y');
end