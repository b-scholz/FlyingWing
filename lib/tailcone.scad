// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Tail cone (body_end), motor mount and fin
// =====================================================================
//  Uses: fuselage (sections, cavity, ledge), body (the rib grid's slit width and band: br_*).
// =====================================================================
// ---------------------------------------------------------------------
//  Tail cone (body_end, vase like body_nose / body_tail): fairs the blunt fuselage base (|Y| <= BASE_Y,
//  where it is >= 3 mm thick; outside it the base is a thin TE strip) into a round end of cone_d on the
//  thrust line at CONE_X1 = tail_x + cone_len, where the motor mount is glued on. Every ring is a cubic
//  Hermite blend in X from the base section (with the fuselage's own slope there: no step, no kink) to
//  the circle (zero slope: it runs out tangent to the motor can). Like the fuselage: a ribbed wall around
//  a cavity (blended the same way from body_tail's cavity at the base to a circle cone_wall inside the
//  end; the motor wires run through it), a keel cut, a ledge into body_tail's cavity (like body_tail's
//  into body_nose) and the blind fin groove in the top wall. Printed standing on its round end (the cone
//  widens upward at <= 45 deg), joint face and ledge up.
// ---------------------------------------------------------------------
THR_Z   = b_mid(tail_x, 0);                                 // thrust line: centre of the base
BASE_Y  = bisect(function(y) b_up(tail_x, y) - b_lo(tail_x, y) - 3, 0, bw, false, 18);
CONE_X1 = tail_x + cone_len;
// motor = false (glider): instead of the motor mount the cone runs on into a closed tail tip: a parabolic closure
// r = cone_d/2 (1 - u^2) over tail_tip_len (tangent to the cone's round end, no step or kink), part of body_end; its
// cavity closes over the first 60 %. The tip is blunted: it ends in a flat face of tail_tip_d, the print base (body_end
// prints standing on it, joint face up), joined to the parabola by a circular arc of radius tail_tip_round that is
// tangent to the parabola and steepens to 45 deg at the base edge: a smooth corner, and no layer overhangs more than
// 45 deg (a fully rounded edge would start at 90 deg on the bed).
TIP_L   = motor ? 0 : tail_tip_len;
TT_RF   = tail_tip_d/2;                                     // flat end (print base) radius
function tt_r(u) = cone_d/2*(1 - u*u);                      // parabola radius at u = (X - CONE_X1)/TIP_L
function tt_s(u) = -cone_d*u/TIP_L;                         // its slope dr/dX
// arc radius that is tangent to the parabola at u and reaches the slope -1 at r = TT_RF
function tt_rho(u) = let(s = tt_s(u)) (tt_r(u) - TT_RF)/(1/sqrt(1 + s*s) - 1/sqrt(2));
assert(motor || (tail_tip_d > 0 && tail_tip_d < cone_d - 2), "tail_tip_d must lie between 0 and cone_d - 2");
TT_U    = motor ? 1 : bisect(function(u) tt_rho(u) - tail_tip_round, 1e-3, sqrt(1 - TT_RF/(cone_d/2)) - 1e-4, false, 30);
assert(motor || abs(tt_s(TT_U)) < 1, "glider tail tip: the parabola is steeper than 45 deg where the arc starts (longer tail_tip_len)");
TT_XP   = CONE_X1 + TT_U*TIP_L;                             // arc start (tangent to the parabola)
TT_C    = let(s = tt_s(TT_U), k = 1/sqrt(1 + s*s)) [TT_XP + tail_tip_round*s*k, tt_r(TT_U) - tail_tip_round*k];   // arc centre [X, r]
CONE_X2 = motor ? CONE_X1 : TT_C[0] + tail_tip_round/sqrt(2);   // the flat end face (print base)
// The cavity runs on to the flat end as a vent of tail_vent_d (body_end prints standing on that end: a cavity closed
// above it would start in mid-air, its wall line printed over nothing). It follows the outer tip cone_wall inside, then
// narrows to the vent at 0.9 mm per mm of height (<= 45 deg, like every wall of a vase part): rc = min(tip_r - cone_wall,
// vent/2 + 0.9 (CONE_X2 - X)). The keel slit runs down with it, so every layer stays one loop.
TV_R    = tail_vent_d/2;
assert(motor || (tail_vent_d >= 2*body_lw + 1 && TV_R < TT_RF - cone_wall/2), "tail_vent_d: at least 2 body_lw + 1 and well inside tail_tip_d");
function tip_cav_r(X) = min(tip_r(X) - cone_wall, TV_R + 0.9*max(0, CONE_X2 - X));
// tail tip radius at X (glider)
function tip_r(X) = X <= TT_XP ? tt_r(clamp01((X - CONE_X1)/TIP_L))
  : TT_C[1] + sqrt(max(0, tail_tip_round*tail_tip_round - pow(min(X, CONE_X2) - TT_C[0], 2)));
CN_M    = 36;                                               // points per side (as cav_ring)
CN_RC   = cone_d/2 - cone_wall;                             // cavity radius at the end
function cn_t(X) = clamp01((X - tail_x)/cone_len);
function cn_h(t) = [2*t*t*t - 3*t*t + 1, t*t*t - 2*t*t + t, 3*t*t - 2*t*t*t];   // Hermite h00, h10, h01
// circle point i in the ring order of f_ring / cav_ring (upper +y -> -y, lower -y -> +y)
function cn_ang(i) = i <= CN_M ? 180*(i + 0.5)/(CN_M + 1) : 180 + 180*(i - CN_M - 0.5)/(CN_M + 1);
function cn_circle(r) = [for (i = [0:2*CN_M + 1]) [r*cos(cn_ang(i)), THR_Z + r*sin(cn_ang(i))]];
function cn_base(X) = let(ys = [for (j = [0:CN_M]) BASE_Y*cos(180*j/CN_M)])
  concat([for (y = ys) [y, b_up(X, y)]], [for (j = [CN_M:-1:0]) [ys[j], b_lo(X, ys[j])]]);
CN_R0 = cn_base(tail_x);
CN_D0 = (cn_base(tail_x) - cn_base(tail_x - 2))/2;          // fuselage slope at the base (per mm X)
function cone_ring(X) = let(h = cn_h(cn_t(X))) h[0]*CN_R0 + h[1]*cone_len*CN_D0 + h[2]*cn_circle(cone_d/2);
// cavity grown by d; inset under the joint face like body_tail's at body_split (the ledge stands on its line)
function cn_ins(X) = X <= tail_x + 2 ? LG_I : max(0, LG_I - (X - tail_x - 2));
function cone_cav(X, d = 0) = let(h = cn_h(cn_t(X)), e = d - cn_ins(X), A = cav_ring(tail_x, e), B = cav_ring(tail_x - 2, e))
  h[0]*A + h[1]*cone_len*(A - B)/2 + h[2]*cn_circle(CN_RC + e);
// mid height of the cone's section at X, y (between its upper and lower surface; clamped to its width)
function cn_mid(X, y) = let(r = cone_ring(min(max(X, tail_x), CONE_X1)), n = len(r)/2,
    up = [for (k = [n - 1:-1:0]) [r[k][0], r[k][1]]], lo = [for (k = [n:len(r) - 1]) [r[k][0], r[k][1]]])
  (lookup(y, up) + lookup(y, lo))/2;
// band for the side bays' ribs: the fuselage's mid band at the base, blended to the thrust line
// (as wide as the cone's section there: the Hermite blend bulges past the straight lerp of base and circle, and a slit
// beyond the band would cut a side tip off as its own loop)
function cn_band(X) = let(g = cn_h(cn_t(X))[2], W = max(lerp(BASE_Y + 2, cone_d/2 + 2, g),
                                                        max([for (p = cone_ring(min(max(X, tail_x), CONE_X1))) abs(p[0])]) + 2), ys = [for (j = [0:CN_M]) W*cos(180*j/CN_M)],
    m = [for (y = ys) cn_mid(X, y)])
  concat([for (j = [0:CN_M]) [ys[j], m[j] + BR_B/2]], [for (j = [CN_M:-1:0]) [ys[j], m[j] - BR_B/2]]);
function cn_top(X) = max([for (p = cone_ring(X)) p[1]]);
CN_BP = concat([tail_x + 2, tail_x + 2 + LG_I, for (k = [1:8]) tail_x + cone_len*k*k/64],
               motor ? [] : concat([for (k = [1:12]) let(X = CONE_X1 + TIP_L*k/12) if (X < TT_XP - 0.2) X],
                                   [for (k = [0:10]) lerp(TT_XP, CONE_X2, 1 - pow(1 - k/10, 2))],
                                   [for (k = [1:24]) lerp(CONE_X1, CONE_X2, k/25)]));      // (the cavity's kink to the 45 deg vent cone)
function tip_u(X) = clamp01((X - CONE_X1)/TIP_L);
// outer ring and cavity incl. the glider's tail tip
function cone_ring_x(X) = X <= CONE_X1 ? cone_ring(X) : cn_circle(tip_r(X));
function cone_cav_x(X, d = 0) = X <= CONE_X1 ? cone_cav(X, d) : cn_circle(max(0.05, tip_cav_r(X) + d));
CN_XC = motor ? CONE_X1 + 1 : CONE_X2 + 1;                             // end of the cavity loft (open: motor / vent)
// (staggered as the keel: lib/fuselage.scad, body_end's print frame)
function cn_keel_ring(y) = [[y + slit_w/2, THR_Z], [y + slit_w/2, 200], [y - slit_w/2, 200], [y - slit_w/2, THR_Z]];
module cn_keel() let(cs = x_seq(tail_x - 1, CN_XC))
  if (keel_stagger <= 0) ring_loft(cs, function(X) cn_keel_ring(0));
  else loft(stair_rings(cs, [for (X = cs) [for (p = cn_keel_ring(keel_a(X))) [X, p[0], p[1]]]],
                            [for (X = cs) [for (p = cn_keel_ring(-keel_a(X))) [X, p[0], p[1]]]], CONE_X2, -1));
module cn_slits() difference() {
  br_grid(tail_x, CONE_X1 + 1);
  ring_loft(x_seq(tail_x - 1, CONE_X1 + 1, 0, CN_BP), function(X) cn_band(X));
  ring_loft(x_seq(tail_x - 1, CONE_X1 + 1, 0, CN_BP), function(X) cone_cav(X, CZ_D));
  if (fin) fin_groove_zone(tail_x - 1, CONE_X1 + 1);
  ar_zone(tail_x, CONE_X1 + 1);
  ar_end(1, BR_B);
}
// ledge (the connector into body_tail): the cone's cavity line continued ledge_len into body_tail's cavity, hat-shaped
// (flat sides at |Y| LH_Y, lib/fuselage.scad)
module cn_ledge() let(xa = tail_x - ledge_len, xb = tail_x) difference() {
  intersection() { cav_loft(xa, xb + 0.01, -ledge_clear, false); y_slab(xa - 1, xb + 1, LH_Y); }
  intersection() { cav_loft(xa - 1, xb + 1, -LG_I, false); y_slab(xa - 2, xb + 2, LH_Y - LG_T); }
  keel(xa - 1, xb + 1, CONE_X2);
}
// the cone's cavity under the ledge: the same flat sides at the base (the ledge's side walls stand on its line, not
// on air), widening back to the full cavity at 45 deg from 2 mm behind the base (as the joint inset cn_ins)
module cn_cav_limit() let(x0 = tail_x + 2, w = LH_Y - LG_T, D = cav_a(tail_x) + 5) union() {
  y_slab(tail_x - 5, x0 + 0.01, w);
  hull() { y_slab(x0, x0 + 0.01, w); y_slab(x0 + D, x0 + D + 0.01, w + D); }
  translate([x0 + D, -500, -500]) cube([1000, 1000, 1000]);
}
module body_end() union() {
  difference() {
    union() { ring_loft(x_seq(tail_x, CONE_X2, 0, CN_BP), function(X) cone_ring_x(X)); fin_saddle(tail_x, CONE_X2); }
    difference() { intersection() { ring_loft(x_seq(tail_x - 1, CN_XC, 0, CN_BP), function(X) cone_cav_x(X)); cn_cav_limit(); }
                   ar_bosses(1, tail_x - 1, tail_x + AR_L[1][1], true); }
    cn_keel();
    ar_voids(tail_x, CONE_X2 + 1);                       // (not into the ledge)
    ar_end(1);                                           // (its aft end, the print floor)
    if (fin) fin_slot();
    if (body_ribs) cn_slits();
  }
  cn_ledge();
}

// ---------------------------------------------------------------------
//  Motor mount (normal print, PETG): firewall disc mount_t thick on the cone's round end, plug
//  mount_sleeve long into its end cavity (glued), motor bolt holes for heat-set inserts. Local frame [Y, Z - THR_Z, X - (CONE_X1 - mount_sleeve)].
// ---------------------------------------------------------------------
MOUNT_M = [[0, 0, 1, CONE_X1 - mount_sleeve], [1, 0, 0, 0], [0, 1, 0, THR_Z], [0, 0, 0, 1]];
module motor_mount_ac() multmatrix(MOUNT_M) motor_mount_local();
module motor_mount_local() difference() {
  union() {
    translate([0, 0, mount_sleeve]) cylinder(h = mount_t, d = cone_d, $fn = 72);
    difference() {
      cylinder(h = mount_sleeve + 0.01, r = CN_RC - mount_clear, $fn = 72);
      translate([0, 0, -1]) cylinder(h = mount_sleeve + 2, r = CN_RC - mount_clear - mount_wall, $fn = 72);
    }
  }
  translate([0, 0, mount_sleeve - 1]) {
    cylinder(h = mount_t + 2, d = motor_shaft_d);
    for (a = [45, 135, 225, 315]) let(r = motor_bolts[(a/90 - 0.5) % 2]/2) rotate(a) translate([r, 0]) cylinder(h = mount_t + 2, d = motor_bolt_d);
    translate([0, -(motor_shaft_d/2 + 2.5)]) cylinder(h = mount_t + 2, d = 4);    // motor wires
  }
}
MOUNT_MASS = !motor ? 0 : (PI*pow(cone_d/2, 2)*mount_t + 2*PI*(CN_RC - mount_clear)*mount_wall*mount_sleeve)*1.27/1000;

// ---------------------------------------------------------------------
//  Fin (fin = true): a separate vase part like a wing section: NACA 00xx, swept LE, TE straight at the
//  cone's end (in front of the motor mount), diagonal ribs (fin_ribgrid) from both skins to a mid band,
//  the tip closed over FIN_CP (fin_cap, or as much as the tip's thickness needs to close at 45 deg). Its root section continues down as a tab to a flat (plane) bottom that
//  sits on the flat floor of a blind groove in the fuselage's top wall (body_tail and the cone: a long fin root
//  crosses the joint). The groove is closed below (its floor and the cavity line fuse, 2 lines; only the keel slit runs
//  through), so the fin drops in from above, bottoms out on the floor and is held upright and in line by the groove's
//  walls, fin_groove_d deep over the whole root. The floor is the plane Z = fg_z(X), BR_B above the cavity at the
//  closest, its slope chosen so that the skin dips as little as possible below the groove's top edge; where it does
//  (the wall is thin and the skin curves), two cheeks beside the fin (the saddle, 45 deg to the skin) make up the depth.
//  The groove starts behind the access hatch (FIN_XF); a fin root that is longer is cut off at 45 deg from there forward, so
//  the hatch comes out under it. The fin prints standing on its bottom plane (the 45 deg edge without support).
// ---------------------------------------------------------------------
FIN_XTE = CONE_X1;
FIN_XLE = FIN_XTE - fin_chord[0];
FIN_XF  = max(FIN_XLE, HT_X1 + HT_E + 2);                    // front end of the groove's floor
// skin and cavity top on the centre line (body_tail ahead of tail_x, the cone behind it)
function fin_top(X) = X < tail_x ? b_up(X, 0) : cn_top(X);
function fin_cav(X) = X < tail_x ? cav_ceil(X, 0) + gr_p(X) : max([for (p = cone_cav(X)) p[1]]);
// groove floor plane: [X, skin top, cavity top] along the root, then the slope b (grid) that maximises the
// smallest depth below the skin with the floor at least BR_B above the cavity (its lowest allowed height for that slope)
FG_S = [for (k = [0:30]) let(X = lerp(FIN_XF, FIN_XTE, k/30)) [X, fin_top(X), fin_cav(X)]];
function fg_a(b) = max([for (q = FG_S) q[2] + BR_B - b*(q[0] - FIN_XF)]);
function fg_dmin(b) = min([for (q = FG_S) q[1] - fg_a(b) - b*(q[0] - FIN_XF)]);
FG_BS = [for (k = [-60:60]) k*0.005];
FG_B  = let(d = [for (b = FG_BS) fg_dmin(b)], m = max(d)) [for (i = [0:len(d) - 1]) if (d[i] == m) FG_BS[i]][0];
FG_A  = fg_a(FG_B);
function fg_z(X) = FG_A + FG_B*(X - FIN_XF);
FG_SK = [fg_dmin(FG_B), max([for (q = FG_S) q[1] - fg_z(q[0])])];   // the skin above the floor, min / max
FG_D  = [max(fin_groove_d, FG_SK[0]), max(fin_groove_d, FG_SK[1])]; // groove depth min / max (skin or saddle)
FG_H  = max(0, fin_groove_d - FG_SK[0]);                            // height of the saddle's cheeks over the skin
// the fin's bottom edge: the floor, ahead of FIN_XF up at 45 deg from it
FG_K  = 1.02 + abs(FG_B);
function fg_zb(X) = fg_z(X) + max(0, FIN_XF - X)*FG_K;
FIN_ZB  = min(fg_z(FIN_XF), fg_z(FIN_XTE));                 // lowest point of the fin's bottom
FIN_Z0  = max(fg_z(FIN_XF), fg_z(FIN_XTE)) + fin_groove_d;  // root reference: the groove's top edge (the root section runs down from it)
FIN_DX  = fin_h*tan(fin_sweep);
FIN_CP  = max(fin_cap, fin_t*fin_chord[1]);
function fin_c(z)  = lerp(fin_chord[0], fin_chord[1], clamp01(z/fin_h));
function fin_xl(z) = FIN_XLE + FIN_DX*clamp01(z/fin_h);
function fin_k(z)  = let(u = clamp01((z - (fin_h - FIN_CP))/FIN_CP)) 0.04 + 0.96*(1 - u*u);   // closing tip
// (less the corner cut off ahead of the hatch's end: a triangle between the LE, the root reference and the 45 deg edge)
FIN_CUT = let(L = FIN_XF - (FIN_Z0 - fg_z(FIN_XF))/FG_K - FIN_XLE) L <= 0 ? 0 : L*L/(tan(fin_sweep) + 1/FG_K)/2;
FIN_S   = fin ? (fin_chord[0] + fin_chord[1])/2*fin_h - FIN_CUT : 0;   // exposed area (mm2)
FIN_MAC = 2/3*(pow(fin_chord[0], 2) + fin_chord[0]*fin_chord[1] + pow(fin_chord[1], 2))/(fin_chord[0] + fin_chord[1]);
FIN_ZM  = fin_h/3*(fin_chord[0] + 2*fin_chord[1])/(fin_chord[0] + fin_chord[1]);
FIN_XAC = fin_xl(FIN_ZM) + FIN_MAC/4;
FIN_ZAC = FIN_Z0 + FIN_ZM;
FIN_AR  = 1.3*fin_h*fin_h/max(1, FIN_S);                            // effective: the fuselage end-plates the root
FIN_A   = 2*PI*FIN_AR/(2 + sqrt(FIN_AR*FIN_AR + 4));
// (the space above the bottom edge, as a prism across Y)
module fin_bottom_cut() rotate([90, 0, 0]) translate([0, 0, -500]) linear_extrude(height = 1000)
  polygon([[FIN_XF - 300, fg_zb(FIN_XF - 300)], [FIN_XF, FG_A], [FIN_XF + 500, fg_z(FIN_XF + 500)], [FIN_XF + 500, 1000], [FIN_XF - 300, 1000]]);
function fin_y(x) = 5*fin_t*(0.2969*sqrt(x) - 0.1260*x - 0.3516*x*x + 0.2843*x*x*x - 0.1036*x*x*x*x);
FIN_U = [for (i = [0:24]) (1 - cos(180*i/24))/2];
// section at height z above FIN_Z0 (z < 0: the root section, the tab), placed at height zz
function fin_ring(z, zz) = let(c = fin_c(z), x0 = fin_xl(z), k = fin_k(z))
  concat([for (u = FIN_U) [x0 + c*u, -k*max(fin_y(u)*c, 0.45), zz]], [for (i = [23:-1:1]) [x0 + c*FIN_U[i], k*max(fin_y(FIN_U[i])*c, 0.45), zz]]);
FIN_ZS = concat([FIN_ZB - FIN_Z0 - 1], [for (k = [0:12]) (fin_h - FIN_CP)*k/12], [for (k = [1:6]) fin_h - FIN_CP + FIN_CP*k/6]);
module fin_slits() difference() {
  rotate([90, 0, 0]) linear_extrude(height = 100, center = true) intersection() {
    translate([FIN_XLE - 5, FIN_ZB - FIN_Z0 - 1]) square([FIN_XTE - FIN_XLE + FIN_DX + 10, fin_h - FIN_CP - 1 - (FIN_ZB - FIN_Z0) + 1]);
    diag_lines(FIN_XLE - 5, FIN_XTE + FIN_DX + 5, FIN_ZB - FIN_Z0 - 1, fin_h, [FIN_XLE, 0], fin_ribgrid);
  }
  translate([-1000, -bridge_h/2, -1000]) cube([2000, bridge_h, 2000]);
}
module fin_ac() if (fin) intersection() {
  translate([0, 0, FIN_Z0]) difference() {
    loft([for (z = FIN_ZS) fin_ring(z, z)]);
    fin_slits();
  }
  fin_bottom_cut();
}
// blind groove in the top wall down to the floor plane: the fin's root section + fin_clear, closing
// within 0.5 mm ahead of the LE (a short bridge over the narrow nose); ahead of FIN_XF it runs out with the fin's 45 deg edge
function fin_hw(X) = X < FIN_XLE ? 0 : max(0.45, fin_y(clamp01((X - FIN_XLE)/fin_chord[0]))*fin_chord[0]);
function fin_sw(X) = X >= FIN_XLE ? fin_hw(X) + fin_clear : max(0.05, 0.45 + fin_clear - (FIN_XLE - X));
FG_W = max([for (u = FIN_U) if (FIN_XLE + fin_chord[0]*u >= FIN_XF - 1) fin_sw(FIN_XLE + fin_chord[0]*u)]);   // widest groove half width
FIN_BP = [for (u = FIN_U) FIN_XLE + fin_chord[0]*u];
module fin_slot() ring_loft(x_seq(max(FIN_XLE - 1, FIN_XF - 12), CONE_X1 + 1, 0, concat(FIN_BP, [FIN_XF, tail_x])),
  function(X) let(w = fin_sw(X), z = X < FIN_XLE ? fg_z(X) : fg_zb(X)) [[w, z], [w, 200], [-w, 200], [-w, z]]);
// saddle: two cheeks FG_CH thick (two fused lines) beside the groove up to fin_groove_d above its floor, 45 deg down to the
// skin outside, at the ends too (both parts print nose up)
FG_CH = 2*body_lw + 0.1;
function fg_zs(X) = fg_z(X) + fin_groove_d - max(0, FIN_XF - 1.5 - X) - max(0, X - FIN_XTE);
module fin_saddle(xa, xb) if (fin && FG_H > 0) let(x0 = max(xa, FIN_XF - 1.5 - 8), x1 = min(xb, FIN_XTE + (motor ? 0 : 8)))
  ring_loft(x_seq(x0, x1, 0, concat(FIN_BP, [FIN_XF - 1.5, FIN_XF, FIN_XTE])),
    function(X) let(w = fin_sw(max(X, FIN_XF)) + FG_CH, zl = fin_top(min(X, CONE_X1)) - 2.5, zs = max(fg_zs(X), zl + 0.1))
      [[w, zs], [-w, zs], [-w - (zs - zl), zl], [w + (zs - zl), zl]]);
// rib-free zone beside the groove: no rib slits within |Y| <= FG_W + CZ_D through the whole top wall (down
// into the cavity), so the webs end a bridge short of the groove's walls and fuse
// with them, and no slit is left closed off under the groove (it would print as a separate loop). The
// floor is tied to the cavity line by the keel web. Ahead of the groove (print-upward) the zone narrows at
// rib_taper_angle, so the webs come back from the sides.
FG_ZW = FG_W + max(CZ_D, FG_H > 0 ? FG_CH + 0.5 : 0);
FG_L = FG_ZW/TN;
function fg_zc(X) = X < tail_x ? cav_mid(X) : THR_Z;
module fin_groove_zone(xa, xb) let(x0 = max(xa, FIN_XF - FG_L), x1 = min(xb, CONE_X1 + 1)) if (x1 > x0)
  ring_loft(x_seq(x0, x1, 0, [FIN_XF]),
    function(X) let(w = max(0.05, FG_ZW - max(0, FIN_XF - X)*TN)) [[w, fg_zc(X)], [w, 200], [-w, 200], [-w, fg_zc(X)]]);
// vase fin: shell (1 line) + rib webs (2 lines, web area = section area x 2 sqrt2 / fin_ribgrid), rho_wing
FIN_M = fin ? sumv([for (k = [0:len(FIN_ZS) - 2]) let(z = (FIN_ZS[k] + FIN_ZS[k + 1])/2, r = [for (p = fin_ring(z, 0)) [p[0], p[1]]])
                 (perim(r)*line_width + area2d(r)*2*sqrt(2)/fin_ribgrid*2*line_width)*(FIN_ZS[k + 1] - FIN_ZS[k])])*rho_wing/1000 : 0;
// tail cone (vase): shell + cavity line (1 line each) + rib webs + the ledge: [mass g, X of the centroid, wetted area mm2]
CONE_EST = let(n = 16, dx = (CONE_X2 - tail_x)/n,
               m = [for (j = [0:n - 1]) let(X = tail_x + (j + 0.5)*dx, o = cone_ring_x(X), c = X < CN_XC ? cone_cav_x(X) : [[0, 0], [0, 0], [0, 0]])
                      [X, (perim(o)*body_lw + perim(c)*body_lw + (area2d(o) - area2d(c))*2*sqrt(2)/ribgrid*2*body_lw)*dx*rho_body/1000, perim(o)*dx]],
               lg = perim(cav_ring(tail_x))*ledge_len*LG_T*rho_body/1000, ms = sumv([for (e = m) e[1]]) + lg)
  [ms, (sumv([for (e = m) e[1]*e[0]]) + lg*(tail_x - ledge_len/2))/ms, sumv([for (e = m) e[2]])];
