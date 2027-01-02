// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Rib grid of the fuselage parts (body_nose, body_mid, body_tail, body_end): slits that open into the cavity, the outer skin stays smooth
// =====================================================================
//  Uses: fuselage (sections, cavity), hatch and dropbay (outlines), body (bores), tailcone (cone sections, fin pocket), alignrods, fservo_mount.
// ---------------------------------------------------------------------
//  Rib grid (body_ribs): the outer skin stays smooth, every slit opens into the cavity and ends a bridge (BR_B) short of the skin,
//  its web fused to the skin from inside.
//    top and floor wall   vertical slits along the wing's diagonal grid (br_ribs), from the cavity's ceiling up, from its floor down.
//                         Beside everything a rib has to keep clear of (rb_gap: the cavity's side, the hatch and drop slots and their pockets,
//                         the bores, the fin's pocket, the servos' bay and sockets) a slit is RB_K mm high per mm of distance: the print rises,
//                         the slit wanders off sideways, its web grows out of the cavity's line bit by bit.
//    side walls           (outboard of the cavity no diagonal slit would open into it) one level web (br_sheet) from the cavity's side to a
//                         bridge short of the root face, at the height of the bores and the alignment pins where there are any (it runs on into
//                         their connecting slits), at mid height elsewhere. It stands on the print bed: nothing of it starts in the air.
//    nose tip             (ahead of the cavity) none: nothing there opens into the cavity, and the skin closes at a slope.
// ---------------------------------------------------------------------
RB_K = 1/WALL_K;                                             // height per mm of distance (lib/planform.scad: a rib's web at a wall)
// the cavity's half width for the ribs (t: the part's tail argument): with body_tail's limits (the tail joint's ledge, seats, pin bosses)
// (A: the cavity's own half width, rb_as: computed once every few mm; RB_AY: the pin bosses' inboard side)
RB_P  = [for (j = AR_J) AR_ON && ar_on(j)];
RB_AY = RB_P[1] ? ar_y(1) - AR_RB : 999;
function rb_as(xa, xb, t) = [for (X = x_seq(xa, xb, 0, CAV_BP)) [X, sec_a_in(min(X, tail_x), body_wall + cav_i(X, t))]];
function rb_a(X, t, A) = let(a = lookup(X, A)) t != true ? a :
  min(a, fs_seat_y(X), LH_Y + ledge_clear + max(0, tail_x - ledge_len - 0.5 - X), RB_AY + max(0, tail_x - AR_L[1][0] - X));
// half width of the hatch slot with its seat, magnet pockets and screw sockets (top) / the drop bay's (floor) at X; 45 deg edges fore and
// aft, negative beyond the ends: |y| less it is the distance
function rb_dia(X, ms, y, r) = [for (m = ms) y + r*sqrt(2) - abs(X - m)];
function rb_hatch(X) = max(concat([X < HT_XO ? X - HT_XO : X > HT_X1 + HT_E ? HT_X1 + HT_E - X : ht_wo(X)],
                                  rb_dia(X, HT_MAGS, HM_Y, HM_R + 1.5), 
                                  rb_dia(X, HT_SCR, HM_Y, max(HM_R, HSC_RB) + 1.5),
                                  rb_dia(X, [for (k = [0:1:len(HT_SCR) - 1]) HT_SCR[k] + HSC_BOSS[k]], HM_Y, max(HM_R, HSC_RB) + 1.5)));   // (their bosses' ramps)
function rb_drop(X) = !DR_ON ? -999 : max(concat([X < DR_XO ? X - DR_XO : X > DR_X1 + DR_E ? DR_X1 + DR_E - X : dr_wo(X)],
                                                 rb_dia(X, DR_MAGS, DM_Y, HM_R + 1.5)));
// the bores near the cavity's side: distance along X from their widest outline (tunnel or flange pocket, with its lead and a bridge)
RB_CR = [for (k = RF_K) (jt_on(k) ? jt_r(k) : rf_on(k) ? rf_R(k) : rc_r(k))*sqrt(2) + BR_B + max(rf_lead(k), rf_ext(k))];
function rb_bore(X, y) = min([for (k = RF_K) max(abs(X - rc_pt(k, max(y, RC_Y0))[0]) - RB_CR[k], RC_Y0 - 3 - y)]);
// the servos' bay in plan: [X range, |Y| from]
RB_FS = !FS ? [] : let(q = [for (x = [FS_X0 - FS_BH, FS_X1], y = [FS_BY0, 0]) fs2a([x, y, 0])])
  [min([for (p = q) p[0]]) - FS_PS - BR_B, max([for (p = q) p[0]]) + FS_PS + BR_B, min([for (p = q) p[1]]) - BR_B];
// the least distance (mm; a: rb_a) from X, y >= 0 to what the ribs of the top wall (up) or the floor keep clear of
function rb_gap(X, y, up, a) = min(a - y, rb_bore(X, y), FS ? max(RB_FS[0] - X, X - RB_FS[1], RB_FS[2] - y) : 99,
  up ? y - rb_hatch(X) : y - rb_drop(X),
  up && FIN_ON ? max(y - FG_ZW, FIN_XE - 2 - BR_B - X) : 99,
  ST_ON && up == ST_UP ? min([for (p = ST_PTS) max(abs(X - p[0]), abs(y - p[1])) - (ST_RB + 1.5)*sqrt(2)]) : 99);
// how far a slit reaches into a cavity h high (its outline is a polygon: on a pod's steep sides its chords stand off the exact curve)
function rb_dip(h) = min(3, 0.35*h);
// [X, y, z at the cavity's side (rb_dip inside it), z at the skin's], undef: no slit
// (and at the cavity's sharp edge it grows with the cavity's height there)
function rb_pt(X, y, up, t, a) = let(g0 = y > a ? 0 : RB_K*rb_gap(X, y, up, a)) X < CAV_X0 + 0.5 || g0 < 0.25 ? undef :
  let(ye = b_ye(X), e = body_wall + cav_i(X, t), cu = sec_up_in(X, y, e, ye), cl = sec_lo_in(X, y, e, ye), g = min(g0, 2*(cu - cl - 1))) g < 0.25 ? undef :
    up ? let(z = min(cu + g, sec_up_in(X, y, BR_B, ye))) z - cu < 0.25 ? undef : [X, y, cu - rb_dip(cu - cl), z]
       : let(z = max(cl - g, sec_lo_in(X, y, BR_B + (abs(X - CG_TGT) < cg_mark + 1.5 ? cg_mark : 0), ye))) cl - z < 0.25 ? undef : [X, y, cl + rb_dip(cu - cl), z];
// the stretches of a list without undef in it (at least two points long)
function rb_runs(P) = let(n = len(P), on = function(i) i >= 0 && i < n && !is_undef(P[i]),
    A = [for (i = [0:1:n - 1]) if (on(i) && !on(i - 1)) i], B = [for (i = [0:1:n - 1]) if (on(i) && !on(i + 1)) i])
  [for (j = [0:1:len(A) - 1]) if (B[j] > A[j]) [for (i = [A[j]:B[j]]) P[i]]];
RB_W = slit_w/sqrt(2);                                       // a slit's half width along y (at 45 deg)
module rb_slit(R) loft([for (q = R) let(a = min(q[2], q[3]), b = max(q[2], q[3])) [[q[0], q[1] + RB_W, a], [q[0], q[1] + RB_W, b], [q[0], q[1] - RB_W, b], [q[0], q[1] - RB_W, a]]]);
// the grid's lines y = c + sg X (lib/fuselage.scad br_grid), in steps of 1 mm
module br_ribs(xa, xb, t) let(x0 = max(xa, CAV_X0), A = xb > x0 + 1 ? rb_as(x0, xb, t) : [], K = ceil((abs(xa) + abs(xb) + 2*bw)/ribgrid) + 2)
  both_sides() for (k = [-K:K], sg = [-1, 1]) let(c = bw + k*ribgrid, e = [-c*sg, (bw - body_wall - c)*sg], a = max(x0, min(e)), b = min(xb, max(e))) if (len(A) && b - a > 1)
    let(n = ceil(b - a), xs = [for (i = [0:n]) lerp(a, b, i/n)]) for (up = [true, false])
      for (R = rb_runs([for (X = xs) let(Xc = min(X, tail_x)) rb_pt(Xc, max(0, c + sg*X), up, t, rb_a(Xc, t, A))])) rb_slit([for (q = R) q]);

// ---- the side walls' web. Its height at X, y: on the axis plane of a bore over that bore's slit and ramp (rc_slits), at an alignment pin's
// over its hole, else the section's mid height; straight from one to the next
SW_D = 12;
SW_C = [for (k = RF_K) let(R = rc_ramp(k)) [rc_xf(k) - 0.6 - rf_ext(k), R[len(R) - 1][0] + 0.1, k]];
SW_P = !AR_ON ? [] : [for (j = AR_J) if (RB_P[j]) let(a = AR_XJ[j] - AR_L[j][0] - 0.1, b = j == 1 ? tail_x + 1 : AR_XJ[j] + AR_L[j][1] + 8,
                         a1 = max(concat([a], [for (c = SW_C) if (c[1] + 4 > a && c[0] < b) c[1] + 4]))) if (b > a1) [a1, b, -1 - j]];
SW_A = concat(SW_C, SW_P);
SW_Z = [for (j = AR_J) RB_P[j] ? ar_z(j) : 0];
// (past a pin's hole on to the section's mid height within 8 mm: its skins may close in there)
SW_Y = [for (j = AR_J) RB_P[j] ? ar_y(j) + AR_R + 1 : 0];
function sw_pin(j, y, m) = lerp(SW_Z[j], m, clamp01((y - SW_Y[j])/8));
function sw_az(q, y, m) = q[2] >= 0 ? rc_pt(q[2], y)[2] : sw_pin(-1 - q[2], y, m);
function sw_z(X, y) = let(on = [for (q = SW_A) if (X >= q[0] && X <= q[1]) q]) let(m = b_mid(X, min(y, b_ye(X) - 0.05))) len(on) ? sw_az(on[0], y, m) :
  let(xp = max(concat([-1e6], [for (q = SW_A) if (q[1] < X) q[1]])), xn = min(concat([1e6], [for (q = SW_A) if (q[0] > X) q[0]])),
      zp = xp < -1e5 ? m : sw_az([for (q = SW_A) if (q[1] == xp) q][0], y, m), zn = xn > 1e5 ? m : sw_az([for (q = SW_A) if (q[0] == xn) q][0], y, m))
  xn - xp < 2*SW_D ? lerp(zp, zn, (X - xp)/(xn - xp)) : X - xp < SW_D ? lerp(zp, m, (X - xp)/SW_D) : xn - X < SW_D ? lerp(zn, m, (xn - X)/SW_D) : m;
// its ends at X: inside the cavity, and a bridge inside the skin with 1.6 mm of wall above and below; undef: no room
function sw_y(X, t, A) = let(z = sw_z(X, rb_a(X, t, A)), yi = (t == true ? min(fs_cw(X, z), RB_AY + max(0, tail_x - AR_L[1][0] - X)) : ring_w(cav_ring(X, 0, cav_i(X, t)), z)) - 1.5, ym = sec_a_in(X, BR_B),
    n = max(1, ceil(ym - yi)), bad = [for (i = [0:n]) let(y = lerp(yi, ym, i/n), zy = sw_z(X, y)) if (min(b_up(X, y) - zy, zy - b_lo(X, y)) < 1.6) y],
    yo = len(bad) ? bad[0] - 1 : ym) yi < 1 || yo - yi < 2 ? undef : [yi, yo];
// the web of a run of stations [.., .., inner end, outer end] (X ascending): all parts print nose up, so from aft to fore its outer end moves
// out by at most 1.2 mm per mm; where it does not start on the bed (xb: the bed's X) it starts at the cavity's side
function sw_grow(R, xb) = let(n = len(R) - 1, e = R[n][0]) [for (i = [0:n])
  [R[i][0], R[i][1], R[i][2], max(R[i][2] + 1.6, min(concat([for (j = [i:n]) R[j][3] + 1.2*(R[j][0] - R[i][0])], e > xb - 0.1 ? [] : [R[n][2] + 1.8 + 1.2*(e - R[i][0])])))]];
SW_BP = [for (q = SW_A) each [q[0], q[1], q[0] - SW_D, q[1] + SW_D]];
module br_sheet(xa, xb, t) let(x0 = max(xa, CAV_X0)) if (xb > x0 + 1) let(A = rb_as(x0, xb, t)) both_sides()
  for (R = rb_runs([for (X = x_seq(x0, xb, 0, concat(CAV_BP, SW_BP))) let(Xc = min(X, tail_x), q = sw_y(Xc, t, A)) is_undef(q) ? undef : [X, Xc, q[0], q[1]]]))
    loft([for (q = sw_grow(R, bp_bed(t))) let(ys = [for (i = [0:12]) lerp(q[2], q[3], i/12)], z = [for (y = ys) sw_z(q[1], y)])
      concat([for (i = [0:12]) [q[0], ys[i], z[i] - slit_w/2]], [for (i = [12:-1:0]) [q[0], ys[i], z[i] + slit_w/2]])], true);                            // (both faces split alike: a slit this thin would pinch off)
module br_slits(xa, xb, tail) if (body_ribs) {
  br_ribs(xa, xb, tail);
  br_sheet(xa, xb, tail);
}


// ---------------------------------------------------------------------
//  The tail cone: the same, from its own sections (tailcone.scad). Table over X (1.5 mm): [X, skin above, below, cavity above, below (lookup
//  tables over y), the cavity's half width for the ribs]
// ---------------------------------------------------------------------
function cr_up(r) = let(n = len(r)/2) [for (k = [n - 1:-1:0]) [r[k][0], r[k][1]]];
function cr_lo(r) = let(n = len(r)/2) [for (k = [n:2*n - 1]) [r[k][0], r[k][1]]];
function cr_row(X) = let(r = cone_ring(X), c = cone_cav(X)) [X, cr_up(r), cr_lo(r), cr_up(c), cr_lo(c),
  min(c[0][0], LH_Y - LG_T + max(0, X - tail_x - 2), RB_AY + max(0, X - tail_x - AR_L[1][1]))];
function cr_tab() = let(n = ceil((CONE_X1 - tail_x)/1.5)) [for (i = [0:n]) cr_row(lerp(tail_x + 0.02, CONE_X1 - 0.02, i/n))];
// the skin BR_B inside (normal to it)
function cr_in(tab, y, sg) = let(ye = tab[len(tab) - 1][0], v = [for (q = E_A) let(yt = y - BR_B*q[0]) if (abs(yt) <= ye) sg*lookup(yt, tab) - BR_B*q[1]]) sg*min(v);
function cr_pt(t, y, up) = let(g = RB_K*min(t[5] - y, up && FIN_ON ? y - FG_ZW : 99, motor ? 99 : CONE_X1 - t[0])) g < 0.25 ? undef :
  let(sg = up ? 1 : -1, c = lookup(y, t[up ? 3 : 4]), z = sg*min(sg*c + g, sg*cr_in(t[up ? 1 : 2], y, sg))) sg*(z - c) < 0.25 ? undef : [t[0], y, c - sg*0.6, z];
// (the table's end rows carried on past the part's ends)
function cr_ends(R) = let(a = R[0], b = R[len(R) - 1]) concat(a[0] < tail_x + 0.1 ? [[tail_x - 1, a[1], a[2], a[3]]] : [], R, b[0] > CONE_X1 - 0.1 ? [[CONE_X1 + 1, b[1], b[2], b[3]]] : []);
module cr_ribs(T) let(K = ceil((abs(tail_x) + abs(CONE_X1) + 2*bw)/ribgrid) + 2)
  both_sides() for (k = [-K:K], sg = [-1, 1], up = [true, false]) let(c = bw + k*ribgrid)
    for (R = rb_runs([for (t = T) let(y = c + sg*t[0]) y < 0 || y > bw ? undef : cr_pt(t, y, up)])) rb_slit(cr_ends(R));
// the side walls' web: at the alignment pin's height over its hole, then at the section's mid height
CR_XP = RB_P[1] ? let(x = ar_end_xs(1)) x[len(x) - 1] + 0.1 : -1e6;
function cr_z(t, y) = let(m = (lookup(y, t[1]) + lookup(y, t[2]))/2) CR_XP < 0 ? m : lerp(sw_pin(1, y, m), m, clamp01((t[0] - CR_XP)/SW_D));
function cr_y(t) = let(z = cr_z(t, t[5]), yi = min(ring_w(concat([for (k = [len(t[3]) - 1:-1:0]) t[3][k]], t[4]), z), LH_Y - LG_T + max(0, t[0] - tail_x - 2)) - 1.5,
    ym = min(t[1][len(t[1]) - 1][0] - BR_B, motor ? 1e6 : yi + 1 + CONE_X1 - t[0]), n = max(1, ceil(ym - yi)),
    bad = [for (i = [0:n]) let(y = lerp(yi, ym, i/n), zy = cr_z(t, y)) if (min(lookup(y, t[1]) - zy, zy - lookup(y, t[2])) < 1.6) y],
    yo = len(bad) ? bad[0] - 1 : ym) yi < 1 || yo - yi < 2 ? undef : [yi, yo];
module cr_sheet(T) both_sides() for (R0 = rb_runs([for (t = T) let(q = cr_y(t)) is_undef(q) ? undef : [t[0], t, q[0], q[1]]])) let(R = sw_grow(R0, motor ? CONE_X1 : 1e6))
  let(ring = function(X, q) let(ys = [for (i = [0:12]) lerp(q[2], q[3], i/12)], z = [for (y = ys) cr_z(q[1], y)])
        concat([for (i = [0:12]) [X, ys[i], z[i] - slit_w/2]], [for (i = [12:-1:0]) [X, ys[i], z[i] + slit_w/2]]), a = R[0], b = R[len(R) - 1])
    loft(concat(a[0] < tail_x + 0.1 ? [ring(tail_x - 1, a)] : [], [for (q = R) ring(q[0], q)], b[0] > CONE_X1 - 0.1 ? [ring(CONE_X1 + 1, b)] : []), true);
module cn_slits() let(T = cr_tab()) { cr_ribs(T); cr_sheet(T); }
