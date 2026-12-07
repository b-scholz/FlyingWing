// =====================================================================
//  Lightening holes in the rib webs
// =====================================================================

// ---------------------------------------------------------------------
//  Lightening holes
// ---------------------------------------------------------------------
HA = hole_len*ribgrid/sqrt(2)/2;                     // half length along the rib
function chan_x(c, z) = lerp(c[0], c[1], (z - c[2])/(c[3] - c[2]));
function cable_x(z) = xle(z) + chord(z)*servo_chord_pos/100;
function hole_list(s0, s1_, origin, channels, cell, hinged, cable = false, ztop = undef) =
  let(h = ribgrid/2, ex = HA/sqrt(2), zt = is_undef(ztop) ? s1_ : ztop,
      n0 = floor((min(xle(s0), xle(s1_)) - 10 - origin[0])/h),
      n1 = ceil((max(xte(s0), xte(s1_)) + 10 - origin[0])/h),
      p0 = floor((s0 - origin[1])/h) - 1, p1 = ceil((s1_ - origin[1])/h) + 1)
  !holes ? [] :
  [for (n = [n0:n1], p = [p0:p1])
    let(x = origin[0] + (n + 0.5)*h, z = origin[1] + (p + 0.5)*h,
        zc = min(max(z, 0), S),
        f = (x - xle(zc))/chord(zc)*100, t = (f > 3 && f < 97 && z > 0 && z < S) ? thick(f, zc) : 0,
        b = min(hole_height*t/2, 0.8*HA),
        cor = cable && servo_cable && abs(x - cable_x(zc)) <= ribgrid/2 + 0.1,
        okz = cor ? (z > s0 + ex + 2 && z < zt - ex - 2)
                  : (z > s0 + SL_H + ex + 2 && z < s1_ - ex - 6),
        okc = len([for (c = channels)
                     if ((c[5] == "tube" && z <= c[10] + ex + 2 && abs(x - chan_x(c, z)) < c[8] + slit_w + line_width + ex + 2) ||
                         (c[5] == "webs" && abs(x - chan_x(c, z)) < c[4] + ex + 2)) 1]) == 0,
        okh = !hinged || x + ex < hinge_x_mm(zc) - FACE_EXT - 2*(2*line_width + slit_w) - 3,
        L1  = is_undef(cell) ? 1e9 : abs(x - cell[0]) + abs(z - cell[1]),
        win = cable && servo_cable && abs(L1 - ribgrid/2) < 1 && z < cell[1],
        oks = L1 > ribgrid/2 + 1 || win,
        okd = !nose_box || x - ex > nose_x_mm(zc) + 2)
    if (okz && okc && okh && oks && okd && t >= hole_min_t)
      [x, to3d([f, fc(f, zc)], zc)[1], z, HA, b, abs(n + p) % 2 == 0 ? 1 : -1]];
module hole_shape(H) {
  a = H[3]; b = H[4]; d = H[5]/sqrt(2);
  multmatrix([[1/sqrt(2), 0, 1/sqrt(2), H[0]], [0, 1, 0, H[1]], [d, 0, -d, H[2]]])
    linear_extrude(height = 3, center = true)
      polygon([[a, 0], [a - b, b], [-(a - b), b], [-a, 0], [-(a - b), -b], [a - b, -b]]);
}
function hole_area(H) = 4*H[3]*H[4] - 2*H[4]*H[4];

