// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Lightening holes in the rib webs
// =====================================================================

// ---------------------------------------------------------------------
//  Lightening holes
// ---------------------------------------------------------------------
HA = hole_len*ribgrid/sqrt(2)/2;                     // half length along the rib
function chan_x(c, z) = lerp(c[0], c[1], (z - c[2])/(c[3] - c[2]));
function cable_x(z) = xle(z) + chord(z)*servo_chord_pos/100;
// Candidates: one per rib segment (the grid's half cells), with the room it leaves - the largest half extent e (in x and
// in s alike: the hole lies at 45 deg) that keeps every margin: the part's ends (a joint's sleeve / neck), the spar tubes, the
// webs of a hinge face, the hinge zone, the nose box. [x, y, s, local thickness, e, rib family, cable corridor, e without
// the tubes, the tubes' [room, end s]] (tools/fem_holes.py)
// (cable corridor: within ribgrid/2 of the servo lead's chord line, every rib has a hole for the plug, also short of the
// sleeve; the servo cell: no holes inside it, a window in its walls below its centre for the lead)
function hole_cands(s0, s1_, origin, channels, cell, hinged, cable = false, ztop = undef) =
  let(h = ribgrid/2, ex = HA/sqrt(2), zt = is_undef(ztop) ? s1_ : ztop,
      n0 = floor((min(xle(s0), xle(s1_)) - 10 - origin[0])/h),
      n1 = ceil((max(xte(s0), xte(s1_)) + 10 - origin[0])/h),
      p0 = floor((s0 - origin[1])/h) - 1, p1 = ceil((s1_ - origin[1])/h) + 1)
  [for (n = [n0:n1], p = [p0:p1])
    let(x = origin[0] + (n + 0.5)*h, z = origin[1] + (p + 0.5)*h,
        zc = min(max(z, 0), S),
        f = (x - xle(zc))/chord(zc)*100, t = (f > 3 && f < 97 && z > 0 && z < S) ? thick(f, zc) : 0,
        cor = cable && servo_cable && abs(x - cable_x(zc)) <= ribgrid/2 + 0.1,
        L1  = is_undef(cell) ? 1e9 : abs(x - cell[0]) + abs(z - cell[1]),
        win = cable && servo_cable && abs(L1 - ribgrid/2) < 1 && z < cell[1],
        tb = [for (c = channels) if (c[5] == "tube") [abs(x - chan_x(c, z)) - (c[8] + slit_w + line_width + 2), c[10]]],
        e0 = min(concat(cor ? [z - s0 - 2, zt - 2 - z] : [z - s0 - SL_H - 2, s1_ - 6 - z],
              [for (c = channels) if (c[5] == "webs") abs(x - chan_x(c, z)) - c[4] - 2],
              hinged ? [hinge_x_mm(zc) - FACE_EXT - 2*(2*line_width + slit_w) - 3 - x] : [],
              nose_box ? [x - nose_x_mm(zc) - 2] : [])),
        e = min(concat([e0], [for (q = tb) if (z <= q[1] + ex + 2) q[0]])))   // (a tube's end: its margin to ex + 2 past it)
    if (t > 0 && (L1 > ribgrid/2 + 1 || win))
      [x, to3d([f, fc(f, zc)], zc)[1], z, t, e, abs(n + p) % 2 == 0 ? 1 : -1, cor, e0, tb]];
// Holes: full length (HA) where the candidate has the room; else (hole_shrink < 1) shortened to the room, down to hole_shrink
// of the full length (not in the cable corridor: the plug needs the full hole); none in thin parts (hole_min_t). The height
// hole_height x the local depth, at most 0.8 x the length and leaving hole_rim of web to each skin (no hole below 2 lines tall).
// [x, y, s, half length a along the rib, half height b, rib family]
function hole_b(t, a) = min(hole_height*t/2, 0.8*a, t/2 - hole_rim);
function hole_list(s0, s1_, origin, channels, cell, hinged, cable = false, ztop = undef) =
  !holes ? [] : let(ex = HA/sqrt(2))
  [for (q = hole_cands(s0, s1_, origin, channels, cell, hinged, cable, ztop))
    let(a = min(ex, q[4])*sqrt(2), b = hole_b(q[3], a))
    if (q[3] >= hole_min_t && b >= line_width && (q[4] > ex || (!q[6] && hole_shrink < 1 && q[4] >= hole_shrink*ex)))
      [q[0], q[1], q[2], a, b, q[5]]];
module hole_shape(H) {
  a = H[3]; b = H[4]; d = H[5]/sqrt(2);
  multmatrix([[1/sqrt(2), 0, 1/sqrt(2), H[0]], [0, 1, 0, H[1]], [d, 0, -d, H[2]]])
    linear_extrude(height = 3, center = true)
      polygon([[a, 0], [a - b, b], [-(a - b), b], [-a, 0], [-(a - b), -b], [a - b, -b]]);
}
function hole_area(H) = 4*H[3]*H[4] - 2*H[4]*H[4];

