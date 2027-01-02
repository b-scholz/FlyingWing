// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Fuselage shape and cavity: NACA 5-digit sections blended into the wing root, the electronics
//  cavity, the keel cut, the joint ledge (body_nose | body_tail). The fuselage overview is below; its
//  other files: hatch.scad (access hatch), body.scad (rib grid, wall bores, the two parts body_nose /
//  body_tail), tailcone.scad (body_end, motor mount, fin).
//
//  The fuselage: two upright vase parts (body_nose, body_tail) around an electronics cavity, the wing's
//  rib grid inside the wall, a screwed joint ledge, spar channels; the tail cone (body_end) on the base
//  with the motor mount, the fin glued into it.
// =====================================================================
//  Access: one long stepped slot through the top wall (hatch_x), closed by two flush hatches; the spar
//  and servo-lead channels are bores through the side walls, each closed at the flush root face by
//  a 2-line cap that protrudes outside it (cut off by hand): see "Root-face hole covers".
//
//  Print frame of both parts: X vertical, nose up (body_nose stands on its aft
//  joint face, body_tail on its base, the motor firewall face). Every layer is
//  a (Y, Z) section and must stay ONE vase loop:
//    * keel cut: a slit_w slit on the centre line from the top surface into the
//      cavity (the cavity becomes part of the outside),
//    * cavity wall: ONE vase line (the cavity side of the perimeter),
//    * rib grid: the wing's diagonal grid (s -+ X = k ribgrid, s = |Y| - bw)
//      cut as vertical slits from the upper skin down to a bridge band at mid
//      height and from the lower skin up to it (side bays); around the cavity
//      from the skin to a bridge short of the cavity line, so the web lines fuse
//      with it (ribbed sandwich: skin, webs, cavity line); the slits also stop a
//      bridge short of the spar and cable channels,
//    * rib starts in mid-print grow from the skins at rib_taper_angle.
//  Body half frame: z = |Y| (0 = centre line, bw = wing root face).

// ---------------------------------------------------------------------
//  Sections: body_sections = [[Y, profile rows [x %, upper %, lower %], chord,
//  X of the LE], ...] from the centre line out; the wing root (Y = bw: root
//  airfoil, chord, LE, chord line at wing_z) is the last section. LE, virtual TE
//  and the profile coordinates are blended by monotone cubics (Fritsch-Carlson)
//  in Y: no overshoot, C1. LE slope at the centre line body_nose_slope (pointed
//  nose in plan), at the root face body_root_slope; TE slopes 0. Every section
//  is cut at the motor firewall plane X = tail_x (= root TE): the centre sections
//  end in a blunt base there, the outer ones in their sharp TE.
// ---------------------------------------------------------------------
BX = XS;                                                   // % chord sampling of every section
function bs_node(e) = [e[0], e[3], e[3] + e[2],
  [for (x = BX) lookup(x, [for (r = e[1]) [r[0], r[1]]]) + te_thickness/2*x/e[2]],
  [for (x = BX) lookup(x, [for (r = e[1]) [r[0], r[2]]]) - te_thickness/2*x/e[2]]];
// nose_ext: the centre section's LE moves that far forward, the others in proportion to how far they reach ahead of the wing
// root's LE (X = 0); the TEs stay, so the part behind the wing root's LE keeps its plan form. Hatch front and camera go along.
NX_K = nose_ext == 0 ? 0 : nose_ext/-body_sections[0][3];
assert(nose_ext == 0 || body_sections[0][3] < 0, "nose_ext needs a nose ahead of the wing root (body_sections[0][3] < 0)");
BODY_SECS = [for (e = body_sections) let(d = NX_K*max(0, -e[3])) [e[0], e[1], e[2] + d, e[3] - d]];
HATCH_XF  = hatch_x[0] - nose_ext;                         // hatch slot front
CAM_X     = cam_x - nose_ext;                              // camera case front
BN   = concat([for (e = BODY_SECS) bs_node(e)], [[bw, xle(0), xte(0), [for (x = BX) yu(x, 0)], [for (x = BX) yl(x, 0)]]]);
BN_Y = [for (n = BN) n[0]];
assert(BN_Y[0] == 0, "body_sections must start at the centre line (Y = 0)");
// Fritsch-Carlson slopes (end slopes given) and the cubic Hermite through the nodes
function pc_slopes(Y, V, m0, mn) = let(n = len(Y) - 1, d = [for (k = [0:n - 1]) (V[k + 1] - V[k])/(Y[k + 1] - Y[k])])
  [for (k = [0:n]) k == 0 ? m0 : k == n ? mn : d[k - 1]*d[k] <= 0 ? 0 : 2/(1/d[k - 1] + 1/d[k])];
function pc_at(Y, V, M, y) = let(n = len(Y) - 1, yy = min(max(y, Y[0]), Y[n]),
    i = max(0, min(n - 1, len([for (q = Y) if (q <= yy) 1]) - 1)), h = Y[i + 1] - Y[i], t = (yy - Y[i])/h)
  V[i]*(2*t*t*t - 3*t*t + 1) + h*M[i]*(t*t*t - 2*t*t + t) + V[i + 1]*(3*t*t - 2*t*t*t) + h*M[i + 1]*(t*t*t - t*t);
function pc_vslopes(k) = let(S = [for (j = [0:N]) pc_slopes(BN_Y, [for (n = BN) n[k][j]], 0, 0)])
  [for (i = [0:len(BN) - 1]) [for (j = [0:N]) S[j][i]]];
BN_ML = pc_slopes(BN_Y, [for (n = BN) n[1]], body_nose_slope, body_root_slope);
BN_MT = pc_slopes(BN_Y, [for (n = BN) n[2]], 0, 0);
BN_MU = pc_vslopes(3);
BN_MO = pc_vslopes(4);
// table of blended sections every bw/BT_N: [Y, X LE, X virtual TE, upper [[x %, y %]], lower]
BT_N = 40;
BT = [for (j = [0:BT_N]) let(y = bw*j/BT_N,
        u = pc_at(BN_Y, [for (n = BN) n[3]], BN_MU, y), l = pc_at(BN_Y, [for (n = BN) n[4]], BN_MO, y))
      [y, pc_at(BN_Y, [for (n = BN) n[1]], BN_ML, y), pc_at(BN_Y, [for (n = BN) n[2]], BN_MT, y),
       [for (i = [0:N]) [BX[i], max(u[i], l[i])]], [for (i = [0:N]) [BX[i], l[i]]]]];
function bt_q(y) = let(u = min(abs(y), bw)/bw*BT_N, j = min(BT_N - 1, floor(u))) [j, u - j];
function bt_v(y, k) = let(q = bt_q(y)) lerp(BT[q[0]][k], BT[q[0] + 1][k], q[1]);
function b_xle(y) = bt_v(y, 1);
function b_xtv(y) = bt_v(y, 2);                            // virtual TE (uncut section)
function b_xte(y) = min(b_xtv(y), tail_x);
function b_c(y)   = b_xte(y) - b_xle(y);                   // effective chord (cut at the base)
function b_c4(y)  = b_xle(y) + 0.25*b_c(y);
function b_sz(X, j, up) = let(e = BT[j], c = e[2] - e[1], f = 100*clamp01((X - e[1])/c)) wing_z + c*lookup(f, up ? e[3] : e[4])/100;
function b_srf(X, y, up) = let(q = bt_q(y)) lerp(b_sz(X, q[0], up), b_sz(X, q[0] + 1, up), q[1]);
// (fuselage servos: raised round the servo bays, lib/fservo.scad: fs_pod_*)
function b_up(X, y)  = FS ? max(b_srf(X, y, true), fs_pod_up(X, abs(y))) : b_srf(X, y, true);
function b_lo(X, y)  = FS ? min(b_srf(X, y, false), fs_pod_lo(X, abs(y))) : b_srf(X, y, false);
function b_mid(X, y) = (b_up(X, y) + b_lo(X, y))/2;
// section camber (% of the virtual chord) at x % and its slope, thickness ratio, at Y
function b_fc(y, x) = let(q = bt_q(y), f = function(j) (lookup(x, BT[j][3]) + lookup(x, BT[j][4]))/2) lerp(f(q[0]), f(q[0] + 1), q[1]);
function b_tr(y) = let(q = bt_q(y), f = function(j) max([for (i = [0:N]) BT[j][3][i][1] - BT[j][4][i][1]])/100) lerp(f(q[0]), f(q[0] + 1), q[1]);
X_NOSE = BT[0][1];
// thin-airfoil zero-lift angle (deg, from the X axis) and cm_c/4 of the cut section at Y; the body
// strips take the root polar's values plus the difference to the root section (lib/estimate.scad)
function b_tat(y) = let(ft = 100*clamp01((tail_x - b_xle(y))/(b_xtv(y) - b_xle(y))), M = 40,
    sl = function(x) (b_fc(y, min(100, x + 0.5)) - b_fc(y, max(0, x - 0.5)))/(min(100, x + 0.5) - max(0, x - 0.5)),
    q = [for (k = [0:M - 1]) let(th = 180*(k + 0.5)/M) [sl(ft*(1 - cos(th))/2), th]])
  [-sumv([for (p = q) p[0]*(cos(p[1]) - 1)])/M*180/PI, sumv([for (p = q) p[0]*(cos(2*p[1]) - cos(p[1]))])/M*PI/2];
// planform half width at X (the LE forward of the root LE, the root face aft of it)
function b_ye(X) = X <= X_NOSE ? 0 : X >= xle(0) ? bw : bisect(function(y) X - b_xle(y), 0, bw, false, 18);

// outer (Y, Z) section at X, counter-clockwise (upper +Y -> -Y, lower back)
OM = 60;
function f_ring(X) =
  let(ye = b_ye(X)*(X >= xle(0) ? 1 : 0.999), ys = [for (j = [0:OM]) ye*cos(180*j/OM)],
      u = [for (y = ys) b_up(X, y)], l = [for (y = ys) b_lo(X, y)])
  concat([for (j = [0:OM]) [ys[j], max(u[j], (u[j] + l[j])/2 + 1e-4)]], [for (j = [OM:-1:0]) [ys[j], min(l[j], (u[j] + l[j])/2 - 1e-4)]]);
module f_loft(xs) loft([for (X = xs) [for (p = f_ring(X)) [X, p[0], p[1]]]]);
// X stations from xa to xb: a global lattice (multiples of X_STEP) + the breakpoints bps (sorted) + the ends.
// Every loft of a part uses the same lattice, so the linear interpolation between stations is the same for
// the outer skin, the cavity and the slit zones (thin walls stay exact near the curved nose).
X_STEP = 2;
function x_merge(a, b, i = 0, j = 0) = i >= len(a) ? [for (k = [j:1:len(b) - 1]) b[k]] : j >= len(b) ? [for (k = [i:1:len(a) - 1]) a[k]]
  : a[i] <= b[j] ? concat([a[i]], x_merge(a, b, i + 1, j)) : concat([b[j]], x_merge(a, b, i, j + 1));
function x_seq(xa, xb, step = 0, bps = []) =
  let(L = [for (k = [floor(xa/X_STEP) + 1:1:ceil(xb/X_STEP) - 1]) if (k*X_STEP > xa + 0.05 && k*X_STEP < xb - 0.05) k*X_STEP],
      S = qsort(bps),
      B = [for (i = [0:1:len(S) - 1]) let(b = S[i]) if (b > xa + 0.05 && b < xb - 0.05 && (i == 0 || b - S[i - 1] > 0.05)
                                                    && len([for (l = L) if (abs(l - b) < 0.05) 1]) == 0) b],
      M = x_merge(L, B))
  concat([xa], M, [xb]);
// thick-walled loft helper: rings R(X) over xs, in the aircraft frame
module ring_loft(xs, R, tri = false) loft([for (X = xs) [for (p = R(X)) [X, p[0], p[1]]]], tri);

// ---------------------------------------------------------------------
//  Electronics cavity: the fuselage section eroded by body_wall (exact offset in
//  every (Y, Z) layer), i.e. a constant wall all round - top, floor and sides - that
//  follows the outer contour; the cavity widens as far as the fuselage allows, closes
//  forward where the nose gets thinner than 2 walls and runs to the base (open there:
//  the motor mount's plug fits into it). The wall is a ribbed sandwich: the outer skin,
//  the rib webs (rib grid below) and a single cavity line, the webs fused to it across
//  a bridge. A keel cut on the centre line from the top into the cavity keeps every
//  layer one vase loop.
//  Hatch: a stepped slot through the top wall from the battery bay to just ahead of the fin's pocket,
//  hatch_w wide (narrowed to the cavity at its front), closed by two flush hatches (below).
//  Joint: body_tail carries a ledge (2 lines, ledge_len) that continues its cavity wall
//  above its joint face into body_nose's cavity with ledge_clear all round; under the
//  joint face its cavity is inset by ledge_clear + 2 lines (45 deg back to nominal).
// ---------------------------------------------------------------------
BR_B  = 2*body_lw + 0.2;                                   // bridge: the two lines of a web fuse across it (+ 0.2: at a slit's slanted
                                                           // end the line keeps clear of its mitred tip, a narrower bridge would part)
LG_T  = 2*body_lw;                                         // ledge wall
LG_I  = ledge_clear + LG_T;                                // inset of body_tail's cavity at the joint
TN    = tan(rib_taper_angle);
E_A   = [for (a = [0:15:180]) [cos(a), sin(a)]];          // directions for the in-layer erosion
// (body_mid_len > 0: a section body_mid between body_nose and body_tail, for a nose longer than the printer is high: its joint to
// body_nose at BM_X like the one at body_split, the ledge on the part behind it)
BM_ON = body_mid_len > 0;
BM_X  = body_split - max(0, body_mid_len);                 // aft end of body_nose
BJ    = BM_ON ? [body_split, BM_X] : [body_split];         // the joints with a screwed ledge
function jt_ins(X, j) = X < j ? 0 : X <= j + 2 ? LG_I : max(0, LG_I - (X - j - 2));
function cav_ins(X) = BM_ON && X < body_split ? jt_ins(X, BM_X) : jt_ins(X, body_split);
// the fuselage parts by their tail argument: false body_nose, "mid" body_mid, true body_tail: X of the print bed (nose up), front end
function bp_bed(t) = t == "mid" ? body_split : t ? tail_x : BM_X;
// section at X eroded by e: upper / lower surface at y, half width
function sec_up_in(X, y, e, ye) = min([for (q = E_A) let(yt = y - e*q[0]) if (abs(yt) <= ye) b_up(X, yt) - e*q[1]]);
function sec_lo_in(X, y, e, ye) = max([for (q = E_A) let(yt = y - e*q[0]) if (abs(yt) <= ye) b_lo(X, yt) + e*q[1]]);
function sec_a_in(X, e) = let(ye = b_ye(X), th = function(y) sec_up_in(X, y, e, ye) - sec_lo_in(X, y, e, ye) - 0.05, am = ye - e)
  am <= 0.05 || th(0) <= 0 ? 0.05 : th(am) > 0 ? am : bisect(th, 0, am, false, 16);
// cavity section at X grown by d (inset i: joint): the fuselage section eroded by body_wall - d + i
function cav_ring(X, d = 0, i = 0) = let(e = body_wall - d + i, ye = b_ye(X), a = sec_a_in(X, e), M = 36,
    ys = [for (j = [0:M]) a*cos(180*j/M)],
    t = [for (y = ys) sec_up_in(X, y, e, ye)], b = [for (y = ys) sec_lo_in(X, y, e, ye)])
  concat([for (j = [0:M]) [ys[j], max(t[j], (t[j] + b[j])/2 + 0.02)]], [for (j = [M:-1:0]) [ys[j], min(b[j], (t[j] + b[j])/2 - 0.02)]]);
function cav_a(X) = sec_a_in(X, body_wall);  // cavity half width
// cavity floor and ceiling at aircraft (X, y) (the right half, y >= 0)
function cav_floor(X, y) = sec_lo_in(X, y, body_wall, b_ye(X));
function cav_ceil(X, y)  = sec_up_in(X, y, body_wall, b_ye(X));
// front of the cavity: where it is 4 mm high on the centre line and 6 mm wide (the webs ahead start over
// at most 2-3 mm)
CAV_X0 = bisect(function(X) min(b_up(X, 0) - b_lo(X, 0) - 2*body_wall - 4, b_ye(X) - body_wall - 3), X_NOSE, xle(0), true, 20);
// locating V-grooves round body_tail's cavity (the joiner's ridges seat in them): trapezoid profile in X, 45 deg flanks
GR_X  = [for (i = [0, 1]) spar_axis_pt(i, 0)[0] - joiner_groove_off];
function gr_p(X) = joiner_groove_h <= 0 ? 0 : max([for (g = GR_X) min(joiner_groove_h, max(0, joiner_groove_h + joiner_groove_tip/2 - abs(X - g)))]);
GR_BP = joiner_groove_h <= 0 ? [] : [for (g = GR_X, o = [-1, 1], w = [joiner_groove_tip/2, joiner_groove_tip/2 + joiner_groove_h]) g + o*w];
CAV_BP = qsort(concat(GR_BP, [for (j = BJ) each [j, j + 2, j + 2 + LG_I]], [HATCH_XF, hatch_x[1], for (k = [1:6]) CAV_X0 + k*k*0.4]));
function cav_i(X, tail) = tail == "mid" ? jt_ins(X, BM_X) : tail ? cav_ins(X) : 0;
module cav_loft(xa, xb, d = 0, tail = true)
  ring_loft(x_seq(xa, xb, 3, CAV_BP), function(X) let(Xc = min(max(X, CAV_X0), tail_x)) cav_ring(Xc, d + (tail ? gr_p(X) : 0), cav_i(X, tail)));
// height of the cavity at X, Y (2 walls less than the fuselage)
function cav_h(X, y) = b_up(X, y) - b_lo(X, y) - 2*body_wall;
// centre-line mid height of the cavity (keel cut reference)
function cav_mid(X) = let(Xc = min(max(X, CAV_X0), tail_x)) b_mid(Xc, 0);
// keel cut: centre-line slit from the cavity's mid height up through the top wall (the two lines along it butt-join).
// Staggered (keel_stagger > 0, a part's print frame given: bed = its X on the bed, printed nose up, z = bed - X): the slit
// sits at Y = +keel_stagger on even layers and -keel_stagger on odd ones (util.scad: stair_rings), so a layer's butt joint
// lies on the solid top wall of the layers above and below it (brickwork) instead of one seam stacked through every layer.
// None over the fin's root slot (fin_slot: the tab, glued in, bridges it; a slit beside it would leave slivers of its wall).
function keel_a(X) = FIN_ON && X > FIN_XE - 3 && X < FIN_XTE + 3 ? 0 : keel_stagger;
// (it starts below the fin's pocket where that hangs lower than the cavity's mid height: z0, or the pocket's shell less 0.5)
// (at that depth over the whole shell, FG_X0 - BR_B .. CONE_X1 + 1: stations at both ends, or the loft's slope back to z0 leaves the shell's last
// layers closed)
function fg_kz(X, z0) = FIN_ON && X > FIN_XE - 4.5 && X < FIN_XTE + 3 ? min(z0, fg_s(min(max(X, FIN_XE), FIN_XTE)) - 0.5) : z0;
function keel_ring(X, y) = let(z = fg_kz(X, cav_mid(X))) [[y + slit_w/2, z], [y + slit_w/2, 200], [y - slit_w/2, 200], [y - slit_w/2, z]];
function fg_kb() = FIN_ON ? [FIN_XE - 4.4, FIN_XE, FIN_XF, FIN_XR, FIN_XTE, FIN_XTE + 1.5] : [];
module keel(xa, xb, bed = undef) let(cs = x_seq(xa, xb, 0, fg_kb()))
  if (keel_stagger <= 0 || is_undef(bed)) ring_loft(cs, function(X) keel_ring(X, 0));
  else let(P = [for (X = cs) [for (p = keel_ring(X, keel_a(X))) [X, p[0], p[1]]]],
           M = [for (X = cs) [for (p = keel_ring(X, -keel_a(X))) [X, p[0], p[1]]]])
    loft(stair_rings(cs, P, M, bed, -1));
// ledge screws (M2 x 12 self-tapping through body_nose's top and floor walls into the ledge)
// (the slot crosses the joint: the top screws sit beside it, the floor screws under the battery bay)
LG_SCREWS = [for (j = BJ) each concat([for (y = [-hatch_w/2 - 8, hatch_w/2 + 8]) [j - ledge_len/2, y, true]],
                                      [for (y = [-12, 12]) [j - ledge_len/2, y, false]])];

// tail joint (body_tail | body_end): the tail cone's ledge is hat-shaped. The cavity is a lens with sharp V-tips at its
// sides, which a printed line cannot follow (body_tail's cavity tips fill up, the ledge's stay pointed: it would bind),
// so the ledge stops at vertical side walls at |Y| LH_Y, where the cavity is still ledge_hat_h high
LH_Y = bisect(function(y) cav_h(tail_x, y) - ledge_hat_h, 0, cav_a(tail_x), false, 20);
module y_slab(xa, xb, w) translate([xa, -w, -500]) cube([xb - xa, 2*w, 1000]);

// the wall's rib grid in plan: the wing's diagonal grid continued across the fuselage (slit_w wide, both sides)
module br_grid(xa, xb)
  both_sides() translate([0, 0, -200]) linear_extrude(height = 400) intersection() {
    translate([xa, 0]) square([xb - xa, bw + 5]);
    let(K = ceil((abs(xa) + abs(xb) + 2*bw)/ribgrid) + 2)
      for (k = [-K:K], sg = [-1, 1]) translate([0, bw + k*ribgrid]) rotate(sg*45) translate([-1000, -slit_w/2]) square([2000, slit_w]);
  }
