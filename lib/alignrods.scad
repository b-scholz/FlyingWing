// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Alignment rods: two rod channels (left and right) across each fuselage joint
// =====================================================================
//  Uses: fuselage (f_ring, cav_ring, cav_a, b_mid), body (BR_B, the joint inset LG_I), tailcone (cone_ring, cone_cav).
// ---------------------------------------------------------------------
//  align_rod = [d, L]: a d rod (carbon or steel) pushed into channels in the side walls across both joints, body_nose |
//  body_tail at body_split and body_tail | body_end at tail_x, up to L into each part (less where the wall gets too thin
//  for the straight channel or a spar tube crosses it), so the three parts go together exactly in line (the joints' ledges centre them only to
//  their glue gap). Each channel runs along X - vertical in the nose-up vase prints of all three parts - at mid height,
//  close beside the cavity: a hole d + align_clear wide, 1.0 mm (2 fused lines) from the cavity's line and >= 1.0 mm
//  under the skins. In vase mode the wall between the cavity and the skin is only its outline: a closed hole in it would
//  not be printed, so a slit_w slit joins the hole to the cavity (the vase line runs in along it, round the hole and back:
//  a one-line tube, its two lines along the slit butt-joined) and the rib slits keep a bridge clear of hole and slit.
//  The channels' ends need no roof (the wall's inside is hollow anyway). Glue the rods into one part, the others slide on.
// ---------------------------------------------------------------------
AR_ON = align_rod[0] > 0 && align_rod[1] > 0;
AR_R  = (align_rod[0] + align_clear)/2;
// upper / lower z of a ring (f_ring / cav_ring / cone_ring order: closed polygon in (y, z)) at y, and its half width at z
function ring_ud(R, y) = let(n = len(R), zs = [for (i = [0:n - 1]) let(a = R[i], b = R[(i + 1) % n])
    if ((a[0] - y)*(b[0] - y) <= 0 && abs(b[0] - a[0]) > 1e-9) a[1] + (b[1] - a[1])*(y - a[0])/(b[0] - a[0])])
  len(zs) ? [max(zs), min(zs)] : [0, 0];
function ring_w(R, z) = let(n = len(R), ys = [for (i = [0:n - 1]) let(a = R[i], b = R[(i + 1) % n])
    if ((a[1] - z)*(b[1] - z) <= 0 && abs(b[1] - a[1]) > 1e-9) a[0] + (b[0] - a[0])*(z - a[1])/(b[1] - a[1])])
  len(ys) ? max(ys) : 0;
// joint j: its X, and the outer / cavity ring of the part at X (j = 1, X > tail_x: the tail cone)
// (2: body_nose | body_mid)
AR_XJ = concat([body_split, tail_x], BM_ON ? [BM_X] : []);
AR_J  = [0:len(AR_XJ) - 1];
function ar_out(j, X) = j == 1 && X > tail_x ? cone_ring(X) : f_ring(X);
function ar_cav(j, X) = j == 1 && X > tail_x ? cone_cav(X) : cav_ring(min(max(X, CAV_X0), tail_x));
// the cavity's half width at X, z: at the tail joint limited by the flat sides over / in the cone's ledge (bt_cav_limit,
// cn_cav_limit: LH_Y + ledge_clear in body_tail, LH_Y - LG_T in body_end, both widening at 45 deg away from the joint)
function ar_lim(j, X) = j != 1 ? 999 : X <= tail_x ? let(x0 = tail_x - ledge_len - 0.5) LH_Y + ledge_clear + max(0, x0 - X)
                                                   : LH_Y - LG_T + max(0, X - tail_x - 2);
function ar_cw(j, X, z) = min(ring_w(ar_cav(j, X), z), ar_lim(j, X));
// channel position (y > 0, z): beside the cavity's widest point at the joint (the larger of both parts' cavities there)
function ar_y0(j, z) = max(ar_cw(j, AR_XJ[j] - 0.25, z), ar_cw(j, AR_XJ[j] + 0.25, z)) + 1.0 + AR_R;
function ar_z0(j) = b_mid(AR_XJ[j], cav_a(AR_XJ[j]));
function ar_y(j) = ar_y0(j, b_mid(AR_XJ[j], ar_y0(j, ar_z0(j))));
function ar_z(j) = b_mid(AR_XJ[j], ar_y(j));
// fits at X: 1.0 mm to the skins over the tube's line, 0.8 mm (+ the hole) to the cavity's line at mid height
function ar_fits(j, X) = let(y = ar_y(j), z = ar_z(j), o1 = ring_ud(ar_out(j, X), y + AR_R + body_lw),
                             o0 = ring_ud(ar_out(j, X), y), w = ar_cw(j, X, z))
  min(o1[0], o0[0]) - z >= AR_R + 1.0 && z - max(o1[1], o0[1]) >= AR_R + 1.0 && (ar_boss_on(j) || y - AR_R - w >= 0.8) && ar_ch_gap(X, y, z) >= AR_R + 1.5;
// from the channel's axis at X to the nearest bore across the fuselage (spar tubes, pushrods, leads): a deep hole would run into it
function ar_ch_gap(X, y, z) = min([99, for (c = CHANNELS) let(t = (y - c[0][1])/(c[1][1] - c[0][1])) if (t >= 0) let(p = ch_pt(c, t), a = abs(X - p[0]), b = abs(z - p[2])) (a > b ? (a + b)/sqrt(2) : norm([a, b])) - c[2]]);   // (V-shaped fore and aft)
// At the tail joint body_tail's cavity widens forward of the cone's ledge and the cone's cavity aft of its base (45 deg): a
// straight channel beside the narrow joint would come out into them a few mm from it. There the wall is kept round the
// channel: a boss (AR_R + 1.0: 2 fused lines round the hole, the cavity's line wrapping round it, vertical in the prints) is
// taken out of both cavities over the channel's length; its print-lower end (body_end: the aft end) recedes at 45 deg
// (no layer starts over the cavity). body_tail's end, its print-upper one, runs out outboard as well (45 deg, steeper
// where a fuselage servo's bay is close): a cavity that reaches past the boss (the servo's pod) opens layer by layer, not in one.
function ar_boss_on(j) = j == 1;
AR_RB = AR_R + 1.0;
// (round inboard of the axis, everything outboard of it: a flat-topped band out to the side would leave a thin tongue of the
// widening cavity along its top that pinches off into a closed void)
// (a flat of the 24-gon inboard, not a corner: with the corner OpenSCAD's WebAssembly build lost a sliver of the boss)
module ar_boss_xs(y, z, xa, xb) hull() for (x = [xa, xb]) {
  translate([x, y, z]) rotate([0, 90, 0]) rotate(7.5) cylinder(r = AR_RB/cos(7.5), h = 0.01, $fn = 24);
  translate([x, y, z - 30]) cube([0.01, 30, 60]);
}
module ar_bosses(j, xa, xb, chamfer) if (AR_ON && ar_on(j) && ar_boss_on(j)) let(y = ar_y(j), z = ar_z(j), P = 12)
  for (sg = [-1, 1]) mirror([0, sg < 0 ? 1 : 0, 0]) {
    ar_boss_xs(y, z, xa, xb);
    if (chamfer) hull() { ar_boss_xs(y, z, xb, xb + 0.01); ar_boss_xs(y + P, z, xb + P, xb + P + 0.01); }
    else let(L = FS ? max(1, min(P, xa - fs2a([FS_X1, 0, 0])[0])) : P)
      hull() { ar_boss_xs(y, z, xa, xa + 0.01); ar_boss_xs(y + P, z, xa - L, xa - L + 0.01); }
  }
// body_tail's boss runs out over 12 mm (ar_bosses): how much of the cavity is still outboard of its end, for a channel that ends at X. More than
// 16 mm would open in one layer, as an overhang: the channel stays shorter
function ar_open(X) = ar_cw(1, X - 12, ar_z(1)) - ar_y(1) + AR_RB;
// (the tail cone's joint: at most 20 mm each way, deeper ones come out of the bosses' run-outs)
// length into each side (s = -1: forward, into the part ahead of the joint; +1: aft), in 0.5 mm steps up to align_rod[1]; ahead of the tail cone's joint it
// ends 6.5 mm behind the fuselage servos' bay: room for the lead-in of its boss
function ar_len(j, s) = let(n = floor(min(align_rod[1], j == 1 ? 20 : 999)/0.5), xs = FS && j == 1 && s < 0 ? fs2a([FS_X1, 0, 0])[0] + 6.5 : -1e9,
                      bad = [for (i = [1:n]) let(X = AR_XJ[j] + s*(i*0.5 - 0.25)) if (X < xs || !ar_fits(j, X) || (!FS && j == 1 && s < 0 && ar_open(X) > 16)) i])
  len(bad) ? (bad[0] - 1)*0.5 : n*0.5;
AR_L = [for (j = AR_J) [ar_len(j, -1), ar_len(j, 1)]];
// (beside a fuselage servo's bay at least 6 mm: the boss of a shorter one starts over the cavity; none there, the cone's ledge aligns the joint)
function ar_on(j) = AR_ON && AR_L[j][0] >= (FS && j == 1 ? 6 : 5) && AR_L[j][1] >= 5;
// a pin thicker than the usual 1 mm that leaves a joint without holes (a 1 mm one does without them where a small fuselage has no room)
AR_THIN = AR_ON && align_rod[0] > 1 && min([for (j = AR_J) ar_on(j) || (FS && j == 1) ? 1 : 0]) == 0;
// the holes and their slits to the cavity (both sides), and (z: the rib slits' zone) grown by BR_B
module ar_channel(j, g = 0) let(y = ar_y(j), z = ar_z(j), xa = AR_XJ[j] - AR_L[j][0], xb = AR_XJ[j] + AR_L[j][1], r = AR_R + g,
                                yc = min(cav_a(AR_XJ[j]) - LG_I, j == 1 ? LH_Y - LG_T : 999) - 1)   // (inside the joint's inset cavities)
  for (sg = [-1, 1]) mirror([0, sg < 0 ? 1 : 0, 0]) {
    translate([xa, y, z]) rotate([0, 90, 0]) cylinder(r = r, h = xb - xa, $fn = g > 0 ? 16 : 20);
    translate([xa, yc, z - max(slit_w, 2*g)/2]) cube([xb - xa, y - yc, max(slit_w, 2*g)]);
    // body_tail prints nose up: the aft end of its holes (as body_mid) at the joint ahead is their floor. It starts at the cavity and grows outward at 45 deg
    // (in one layer the hole's line would hang over the hollow wall)
    if (!ar_boss_on(j)) let(w = max(slit_w, 2*g), yi = min(ar_cw(j, xb, z), ar_cw(j, xb + 3, z)) - 0.5) hull() {
      translate([xb - 0.02, y, z]) rotate([0, 90, 0]) cylinder(r = r, h = 0.02, $fn = g > 0 ? 16 : 20);
      translate([xb - 0.02, yc, z - w/2]) cube([0.02, 0.02, w]);
      translate([xb + max(0, y + AR_R - yi) + g, min(yc, yi - 1), z - w/2]) cube([0.02, max(0.02, yi - yc), w]);
    }
  }
// body_end prints tip down: the channel's aft end is the floor of its void, and aft of the joint the cone's cavity narrows
// away from the straight slit. There the slit reaches in to 1 mm inside the cavity's line at every X, and its aft end
// recedes from full depth (out past the hole, at xb) at 1 mm per mm relative to the cavity's line to nothing at it (the
// hole clipped to the slit's reach): the lines going round slit and hole grow out of the cavity's line, no layer starts
// in the wall. (g: grown, the rib slits' zone)
function ar_end_xs(j) = let(y = ar_y(j), z = ar_z(j), xb = AR_XJ[j] + AR_L[j][1], T = max(0, y + AR_R - ar_cw(j, xb, z)) + 0.5)
  concat([for (X = [AR_XJ[j]:0.5:xb]) X], [for (k = [1:ceil(T/0.5)]) min(xb + T, xb + k*0.5)]);
function ar_end_out(j, X) = let(y = ar_y(j), z = ar_z(j), xb = AR_XJ[j] + AR_L[j][1], w = ar_cw(j, X, z))
  X <= xb ? y + AR_R + 0.5 : min(y + AR_R + 0.5, w + max(0, y + AR_R + 0.5 - ar_cw(j, xb, z) - (X - xb)));
module ar_end_slice(j, X, g) let(y = ar_y(j), z = ar_z(j), r = AR_R + g, t = max(slit_w, 2*g), o = ar_end_out(j, X) + g,
                                 i = min(ar_cw(j, X, z), ar_cw(j, AR_XJ[j] + 0.25, z)) - 1)
  translate([X, 0, 0]) rotate([90, 0, 90]) linear_extrude(height = 0.01) {   // (2D: y, z)
    // (the zone is a plain box as tall as the grown hole: from box and circle together OpenSCAD's WebAssembly build lost the hull of a slice)
    if (g > 0) translate([i, z - r]) square([max(0.01, o - i), 2*r]);
    else translate([i, z - t/2]) square([max(0.01, o - i), t]);
    if (g == 0 && o > y - r + 0.01) intersection() { translate([y, z]) circle(r = r, $fn = 20);
                                           translate([y - r - 1, z - r - 1]) square([o - (y - r - 1), 2*r + 2]); }
  }
module ar_end(j, g = 0) if (AR_ON && ar_on(j) && ar_boss_on(j)) let(xs = ar_end_xs(j))
  for (sg = [-1, 1]) mirror([0, sg < 0 ? 1 : 0, 0]) for (k = [0:len(xs) - 2]) hull() { ar_end_slice(j, xs[k], g); ar_end_slice(j, xs[k + 1], g); }
module ar_voids(xa, xb) if (AR_ON) for (j = AR_J) if (ar_on(j)) intersection() {
  ar_channel(j);
  translate([xa, -500, -500]) cube([xb - xa, 1000, 1000]);
}
// the rods themselves (assembly / exploded views): joint j, both sides, align_rod[0] in diameter, 1 mm shorter than the channels
// (0.5 mm short at both ends); exploded view: dx along X, dy outward, drawn at least dmin thick (a 1 mm rod is a hairline there)
module ar_rods(j, dx = 0, dy = 0, dmin = 0) if (AR_ON && ar_on(j)) let(y = ar_y(j) + dy, z = ar_z(j), xa = AR_XJ[j] - AR_L[j][0] + 0.5, xb = AR_XJ[j] + AR_L[j][1] - 0.5)
  for (sg = [-1, 1]) translate([xa + dx, sg*y, z]) rotate([0, 90, 0]) cylinder(d = max(align_rod[0], dmin), h = xb - xa, $fn = 12);
