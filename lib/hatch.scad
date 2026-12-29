// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Fuselage access hatch: the stepped slot through the top wall, the two flush vase hatches,
//  their magnets and the hook plate
// =====================================================================
//  Uses: fuselage (b_up, sec_up_in, cav_a, cav_mid, keel), ribs-like vase construction (slit_w).
// =====================================================================
// ---------------------------------------------------------------------
//  Access hatch: a STEPPED slot through the top wall, closed flush by two vase hatches as thick as
//  the wall (hatch_nose | hatch_split | hatch_tail), ribbed like the fuselage wall.
//    inner outline (plug)  hatch_w wide, narrowed to the cavity at the front, round
//                          aft corners (hatch_r); the slot goes through the wall into the cavity,
//    outer outline (seat)  hatch_step[0] wider all round, hatch_step[1] deep (normal to the skin): the
//                          hatch's flange rests on the seat, so it cannot fall in; both outlines end
//                          in a 45 deg point at the front, round at the aft end; 45 deg ears for the magnets.
//  Print orientation: both hatches stand on their flat split face, so every other end (the narrow
//  front, the round aft end, the hook plate) is at the top of the print. In the fuselage the slot
//  front closes at the cavity's taper (< 45 deg), the seat at 45 deg.
//  Hold: hatch_nose (opened often) has a hook plate under its front that tucks under the top wall beside the
//  narrowing slot front and magnets at its aft end (hatch_magnet, in pockets in the seat and in the flange
//  underside, inside the ears). hatch_tail (opened rarely) is screwed: an M2 countersunk self-tapping screw in each
//  of its four ears (hatch_screw). The hatch has printed hole markers (countersink + blind clearance hole along the
//  skin normal, the last line + 0.3 mm drilled: a hole through a vase part would split its loop); the seat has screw
//  sockets: a blind pilot hole with ring slits round it (each prints as a fused double wall: the reinforcement), on
//  a boss into the cavity where the wall under the seat is thinner than the screw's grip. The two hatches are not
//  glued together: with hatch_tail screwed in, hatch_nose goes in front first, its aft end raised over hatch_tail,
//  slid forward until the hook is under the wall, then lowered onto its magnets.
// ---------------------------------------------------------------------
// inner outline: hatch_w wide, narrowed to the cavity at the front, its sides 2 lines + 3 mm inside the cavity's
// (also the battery bay check)
function hatch_ho(X) = min(hatch_w/2, cav_a(X) - 2*body_lw - 3);
HATCH_X0 = max(HATCH_XF, bisect(function(X) hatch_ho(X) - 1, CAV_X0, hatch_x[1], true, 16));
HT_X1 = hatch_x[1];
HT_W  = hatch_w/2;
HT_E  = hatch_step[0];
HT_F  = hatch_step[1];
assert(hatch_r <= HT_W, "hatch_r must not exceed hatch_w/2");
// round aft corners: half width of a rounded end (corner centre HT_X1 - hatch_r, offset by e)
function ht_round(X, e) = let(d = X - (HT_X1 - hatch_r), r = hatch_r + e) d <= 0 ? HT_W + e : d >= r ? 0 : HT_W - hatch_r + sqrt(r*r - d*d);
// (front: a 45 deg point from HATCH_X0, so body_nose closes over the slot without a bridge)
function ht_wi(X) = X < HATCH_X0 || X > HT_X1 ? 0 : min(hatch_ho(X), X - HATCH_X0 + 0.5, ht_round(X, 0));
HT_XO = HATCH_X0 + 0.5 - HT_E*sqrt(2);                     // front point of the outer outline
// magnets: pocket radius, ear half diagonal (pocket + 2 lines all round), ear centre |Y| (2 lines of seat
// between the slot and the pocket), stations [X, part]: aft end of hatch_nose, both ends of hatch_tail
HM_R   = hatch_magnet[0]/2 + 0.15;
HM_D   = hatch_magnet[1] + 0.2;
HM_A   = (HM_R + 2*body_lw)*sqrt(2);
HM_Y   = HT_W + 2*body_lw + HM_R;
HM_EXT = HM_A + HM_Y - (HT_W + HT_E);                       // ear reach along X beyond its centre on the seat edge
HM_OFF = HM_R*sqrt(2) + 2*body_lw + 0.1;                    // magnet centres either side of the split
HT_MAGS = [hatch_split - HM_OFF];                                  // magnets: hatch_nose's aft end
HT_SCR  = [hatch_split + HM_OFF, HT_X1 - hatch_r - HM_EXT];         // screws: both ends of hatch_tail
HT_EARS = concat(HT_MAGS, HT_SCR);
// screws (HSC_*; HS_* is the TPU hinges'): pilot radius, ring slits round it (as many as fit between the pilot and the
// slot: material between the slits >= line + 0.3 keeps the vase loop whole and the lines fused), socket grip below
// the seat, its boss, the screw length
HSC_RP  = hatch_screw[0]/2;
HSC_P   = body_lw + 0.3;                                            // ring pitch
HSC_NR  = max(0, min(2, floor((HM_Y - HT_W - HSC_RP)/HSC_P - 1)));
HSC_RR  = [for (k = [1:HSC_NR]) HSC_RP + k*HSC_P];                  // ring slit radii
HSC_RB  = HSC_RP + (HSC_NR + 1)*HSC_P + body_lw;                    // boss / slit-free radius
HSC_D   = hatch_screw[3];
HSC_L   = let(need = HT_F + HSC_D, st = [4, 5, 6, 8, 10, 12]) max(concat([st[0]], [for (l = st) if (l <= need) l]));
// outer outline: inner + seat, 45 deg ramp ahead of the slot front, ears (45 deg diamonds) at the magnets
function ht_wo(X) = X < HT_XO || X > HT_X1 + HT_E ? 0 :
  max(min(HT_W + HT_E, hatch_ho(max(X, HATCH_X0)) + HT_E, X - HT_XO, ht_round(X, HT_E)),
      max([for (m = HT_EARS) HM_Y + HM_A - abs(X - m)]));
// seat surface (normal depth HT_F) and cavity ceiling at X, y
// (aft end: the depth ramps in from 0 at the outer outline's end at 1:2 - body_tail prints nose up, so there the seat
// begins: at full depth at once its floor line would span the flat aft end over the hollow wall. hatch_tail's flange,
// which follows the seat, ends at HT_XHE where it is still 1.5 lines thick: the seat's last mm or two stay open)
function ht_fd(X) = min(HT_F, max(0.05, (HT_X1 + HT_E - X)/2));
HT_XHE = max(HT_X1 + 0.1, HT_X1 + HT_E - 3*body_lw);
function ht_seat(X, y) = sec_up_in(X, y, ht_fd(X), b_ye(X));
function ht_ceil(X, y) = sec_up_in(X, y, body_wall, b_ye(X));
// hook plate (hatch_nose): slid HK_SLIDE aft it passes the slot, slid forward it reaches under the top wall
// beside the narrowing slot front; half width also limited to where the cavity is tall enough
HK_SLIDE = 2*HM_OFF;                                        // hatch_nose's aft magnets land on hatch_tail's front seats
HK_X1 = HATCH_X0 + 1.5;                                     // plate front: behind the slot's point, so the plug joins
                                                            // plate and flange in every layer (one vase loop)
HK_X0 = HK_X1 + hatch_hook[0];                               // plate aft end (45 deg ramp from the plug)
function hk_cav(X) = let(ye = b_ye(X), h = function(y) ht_ceil(X, y) - sec_lo_in(X, y, body_wall, ye) - hatch_clear - hatch_hook[1] - 1.5)
  h(0) <= 0 ? 0 : h(cav_a(X) - 0.3) > 0 ? cav_a(X) - 0.3 : bisect(h, 0, cav_a(X) - 0.3, false, 14);
function hk_w(X) = max(0.3, min(hatch_hook[2]/2, ht_wi(X + HK_SLIDE) - hatch_clear - 0.3, hk_cav(X) - 0.5));
// X breakpoints of the outlines (dense where they curve)
HT_BP = concat([HT_XO, HATCH_X0, HT_X1, HK_X1, HK_X0, HK_X0 - hatch_hook[1]],
               [for (k = [1:12]) HATCH_X0 + k],
               [for (k = [1:8]) HATCH_X0 + k*k*0.3], [for (k = [1:12], e = [0, HT_E]) HT_X1 - hatch_r + (hatch_r + e)*sin(90*k/12)],
               [HT_X1 - 0.05, HT_X1 + HT_E - 0.05], [for (k = [1:4]) HT_X1 + HT_E - k*HT_F/2], [HT_XHE],
               [for (m = HT_EARS, o = [-HM_A - HM_EXT, -HM_A, 0, HM_A, HM_A + HM_EXT]) m + o]);

// ---- slot in the fuselage: seat (outer outline, HT_F deep) + slot through the wall (inner outline)
HM = 16;
module hatch_cut() {
  ring_loft(x_seq(HT_XO, HT_X1 + HT_E, 0, HT_BP), function(X) let(w = max(0.05, ht_wo(X)))
    concat([for (j = [0:HM]) let(y = -w + 2*w*j/HM) [y, ht_seat(X, y)]], [[w, 200], [-w, 200]]));
  ring_loft(x_seq(HATCH_X0, HT_X1, 0, HT_BP), function(X) let(h = max(0.5, ht_wi(X)))
    [[h, cav_mid(X)], [h, 200], [-h, 200], [-h, cav_mid(X)]]);
}
// ---- magnet pockets: plan footprint = circle capped by 45 deg points along X (prints both ways up)
function hm_half(d, r) = abs(d) <= r/sqrt(2) ? sqrt(r*r - d*d) : max(0, r*sqrt(2) - abs(d));
module hm_footprint(m, r) for (sg = [-1, 1])
  polygon([for (k = [0:24]) let(d = r*sqrt(2)*(k/12 - 1)) [m + d, sg*HM_Y + hm_half(d, r)],
           for (k = [24:-1:0]) let(d = r*sqrt(2)*(k/12 - 1)) [m + d, sg*HM_Y - hm_half(d, r)]]);
// pockets: in the seat (body = true: from the seat HM_D down) or in the flange underside (up from the seat)
module hatch_pockets(body) for (m = HT_MAGS) intersection() {
  translate([0, 0, -200]) linear_extrude(height = 400) hm_footprint(m, HM_R);
  for (sg = [-1, 1]) ring_loft(x_seq(m - HM_R*1.5, m + HM_R*1.5, 0, [m]), function(X)
    let(ys = [for (j = [0:8]) sg*HM_Y - HM_R - 1 + (2*HM_R + 2)*j/8])
    concat([for (y = ys) [y, ht_seat(X, y) - (body ? HM_D : 1)]], [for (j = [8:-1:0]) [ys[j], ht_seat(X, ys[j]) + (body ? 1 : HM_D)]]));
}
// slit-free zone around the pockets and the screws (fuselage and hatch rib grids)
module hatch_pocket_zones() {
  // (in the top wall only: from the section's mid line, inside the cavity there - through the floor wall too, ribs would start over the
  // zone's point there at their full height, for nothing)
  for (m = HT_MAGS) translate([0, 0, b_mid(m, HM_Y)]) linear_extrude(height = 400) hm_footprint(m, HM_R + 1.5);
  for (m = HT_SCR) translate([0, 0, b_mid(m, HM_Y)]) linear_extrude(height = 400) hm_footprint(m, max(HM_R, HSC_RB) + 1.5);
}
// ---- hatch_tail's screws. A footprint (circle capped at 45 deg along X, as the pockets: the parts print with X up) at
// each ear, cut between z0(X, y) and z1(X, y)
module hsc_cut(m, r, z0, z1) intersection() {
  translate([0, 0, -200]) linear_extrude(height = 400) hm_footprint(m, r);
  for (sg = [-1, 1]) ring_loft(x_seq(m - r*1.5 - 1, m + r*1.5 + 1, 0, [m]), function(X)
    let(ys = [for (j = [0:8]) sg*HM_Y - r - 1 + (2*r + 2)*j/8])
    concat([for (y = ys) [y, z0(X, y)]], [for (j = [8:-1:0]) [ys[j], z1(X, ys[j])]]));
}
// (a ring slit as wide as the rib slits: its double wall fuses like theirs; a narrower one leaves slivers at the 45 deg tips)
module hsc_ring(m, r, z0, z1) difference() { hsc_cut(m, r + slit_w/2, z0, z1); hsc_cut(m, r - slit_w/2, function(X, y) z0(X, y) - 1, function(X, y) z1(X, y) + 1); }
// sockets in the seat (fuselage): the pilot hole HSC_D deep, the ring slits from the seat down past it
module hatch_sockets() for (m = HT_SCR) {
  hsc_cut(m, HSC_RP, function(X, y) ht_seat(X, y) - HSC_D, function(X, y) ht_seat(X, y) + 1);
  for (r = HSC_RR) hsc_ring(m, r, function(X, y) ht_seat(X, y) - HSC_D - 0.3, function(X, y) ht_seat(X, y) + 1);
}
// wall left under the seat over the socket's footprint (vertical; the seat and the ceiling curve), the boss below the
// cavity ceiling that the deepest cut (the ring slits, HSC_D + 0.3) needs with a band of a line + 0.3 under it
function hsc_wall(m) = min([for (dx = [-1, 0, 1], dy = [-1, 0, 1]) let(X = m + dx*HSC_RB, y = HM_Y + dy*HSC_RB)
                            ht_seat(X, y) - ht_ceil(X, y)]);
HSC_BOSS = [for (m = HT_SCR) max(0, HSC_D + 0.3 + 2*body_lw + 0.3 - hsc_wall(m))];
// bosses: kept out of the cavity under the sockets where the wall is thinner than the grip. Both fuselage parts print nose
// up (print Z = -X): the footprint grows at 45 deg from its aft point, but its first layers would already hang the boss's
// whole depth from the ceiling (a long unsupported double line). A thin ramp (HSC_RW wide, 2 lines) aft of the footprint
// grows from the ceiling at 45 deg to the boss's depth at its aft point, so every layer of the boss stands on the one below.
HSC_RW = 2*body_lw + 0.2;
// (HSC_UP: up into the wall past the joiner's locating groove, which else parts a boss it runs through from the ceiling)
HSC_UP = max(0, joiner_groove_h) + 0.5;
module hatch_socket_bosses() for (k = [0:len(HT_SCR) - 1]) if (HSC_BOSS[k] > 0) let(m = HT_SCR[k]) {
  hsc_cut(m, HSC_RB, function(X, y) ht_ceil(X, y) - HSC_BOSS[k], function(X, y) ht_ceil(X, y) + HSC_UP);
  hsc_ramp(m, HSC_BOSS[k]);
}
module hsc_ramp(m, d) let(xt = m + HSC_RB*sqrt(2), x0 = xt - 1, x1 = xt + d) for (sg = [-1, 1])
  ring_loft(x_seq(x0, x1, 0, [xt]), function(X) let(dp = max(0.02, min(d, x1 - X)), ys = [sg*HM_Y - HSC_RW/2, sg*HM_Y + HSC_RW/2])
    [[ys[0], ht_ceil(X, ys[0]) - dp], [ys[1], ht_ceil(X, ys[1]) - dp], [ys[1], ht_ceil(X, ys[1]) + HSC_UP], [ys[0], ht_ceil(X, ys[0]) + HSC_UP]]);
// hole markers in hatch_tail's flange: countersink from the skin + blind clearance hole along the skin normal at the
// ear (the flange slopes where the fuselage curves), a floor of a line + 0.3 left over the underside (thinner, the ear
// would part from the hatch in those layers): drilled through at assembly
HSC_FLOOR = body_lw + 0.3;
// depth along the normal n at P0: the nearest seat point under the countersink's footprint, less the floor (the
// fuselage curves under the ears: the seat comes closer to the marker's flat bottom away from its centre)
function hsc_depth(m, y, zt, sl, rh) = let(n = [0, -sin(atan(sl)), cos(atan(sl))])
  min([for (dx = [-1, -0.5, 0, 0.5, 1], dy = [-1, -0.5, 0, 0.5, 1]) let(q = [m + dx*rh, y + dy*rh])
         ([m, y, zt] - [q[0], q[1], ht_seat(q[0], q[1])])*n]) - HSC_FLOOR;
module hatch_markers() for (m = HT_SCR, sg = [-1, 1])
  let(y = sg*HM_Y, zt = b_up(m, y), sl = b_up(m, y + 0.5) - b_up(m, y - 0.5), rc = hatch_screw[1]/2, rh = hatch_screw[2]/2,
      dh = max(0.5, hsc_depth(m, y, zt, sl, rh + 0.5)))
    translate([m, y, zt]) rotate([atan(sl), 0, 0]) {
      translate([0, 0, -dh]) cylinder(r = rc, h = dh + 1, $fn = 24);
      translate([0, 0, -min(dh, rh - rc)]) cylinder(r1 = rc, r2 = rc + min(dh, rh - rc) + 0.5, h = min(dh, rh - rc) + 0.5, $fn = 32);
    }

// ---- the hatches (aircraft frame): flange (top HT_F, outer outline) + plug (inner outline, down to the
// cavity ceiling + hatch_clear), hatch_clear inside the slot; one vase loop per (Y, Z) layer
function ht_ring(X) =
  let(yo = max(0.1, ht_wo(X) - hatch_clear), wi = ht_wi(X) - hatch_clear, plug = wi > 0.1, yi = plug ? min(wi, yo - 0.05) : 0.6*yo,
      // (plug bottom: rises to the seat at 45 deg over the last mm before HT_X1, so hatch_tail - printed tail up -
      // ends its plug without a flat ceiling)
      zb = function(y) plug ? max(ht_ceil(X, y) - hatch_clear, ht_seat(X, y) - 0.05 - max(0, HT_X1 - X)) : ht_seat(X, y) - 0.05)
  concat([for (j = [0:HM]) let(y = yo - 2*yo*j/HM) [y, b_up(X, y)]],
         [[-yo, ht_seat(X, -yo)], [-yi, ht_seat(X, -yi)]],
         [for (j = [0:HM]) let(y = -yi + 2*yi*j/HM) [y, zb(y)]],
         [[yi, ht_seat(X, yi)], [yo, ht_seat(X, yo)]]);
// hook plate under hatch_nose's front: its top hatch_clear under the cavity ceiling, its aft end grows from
// the plug at 45 deg (prints upward from the split face)
module hook_plate() let(t = hatch_hook[1])
  ring_loft(x_seq(HK_X1, HK_X0, 0, [HK_X0 - t]), function(X) let(w = hk_w(X), tt = max(0.02, min(t, HK_X0 - X)),
      ys = [for (j = [0:HM]) -w + 2*w*j/HM])
    concat([for (y = ys) [y, ht_ceil(X, y) - hatch_clear - tt]],
           [for (j = [HM:-1:0]) [ys[j], ht_ceil(X, ys[j]) - hatch_clear + (abs(ys[j]) < ht_yi(X) - 0.1 ? 0.3 : 0.01)]]));
// (its top 0.3 mm into the plug where under it: the plug's bottom follows the same ceiling sampled at other y, two
// coplanar faces would leave hairline gaps between them - loose slivers of loop in the print)
function ht_yi(X) = let(yo = max(0.1, ht_wo(X) - hatch_clear), wi = ht_wi(X) - hatch_clear) wi > 0.1 ? min(wi, yo - 0.05) : 0;
// rib grid: the fuselage's diagonal slits from the top and from the bottom (plug / flange underside) to a band
// in the middle of the flange; none around the pockets nor over the hook plate
module ht_slits(xa, xb) difference() {
  br_grid(xa, xb);
  ring_loft(x_seq(xa - 1, xb + 1, 0, HT_BP), function(X) let(Xc = min(max(X, HT_XO + 0.1), HT_X1 + HT_E - 0.1),
      w = max(0.5, ht_wo(Xc) + 1), ys = [for (j = [0:HM]) -w + 2*w*j/HM], m = [for (y = ys) sec_up_in(Xc, y, ht_fd(Xc)/2, b_ye(Xc))])
    concat([for (j = [0:HM]) [ys[j], m[j] - BR_B/2]], [for (j = [HM:-1:0]) [ys[j], m[j] + BR_B/2]]));
  hatch_pocket_zones();
  translate([HK_X1 - 5, -100, -200]) cube([HK_X0 - HK_X1 + 7, 200, 400]);
}
HT_XA = min(HT_XO, HK_X1);
HATCH_XS = [HT_XA, HT_XHE];
// room (mm) round body_mid's joint to body_nose (its ledge, the inset cavity behind it): to the hatch's magnet pockets, screw
// sockets and their bosses, and to the hook plate ahead of it (where hatch_nose is put in, HK_SLIDE further aft)
BM_ROOM = !BM_ON ? [99, 99] : let(a = BM_X - ledge_len - 1, b = BM_X + 2 + LG_I)
  [min([for (z = concat([for (m = HT_MAGS) [m - HM_R*1.5, m + HM_R*1.5]], [for (k = [0:len(HT_SCR) - 1]) [HT_SCR[k] - HSC_RB*1.5, HT_SCR[k] + HSC_RB*1.5 + HSC_BOSS[k]]]))
          max(z[0] - b, a - z[1])]), a - (HK_X0 + HK_SLIDE)];
module hatch_nose_ac() difference() {
  union() {
    ring_loft(x_seq(HT_XO + 0.05, hatch_split - 0.1, 0, HT_BP), function(X) ht_ring(X));
    hook_plate();
  }
  ht_slits(HT_XA - 1, hatch_split);
  hatch_pockets(false);
}
module hatch_tail_ac() difference() {
  ring_loft(x_seq(hatch_split + 0.1, HT_XHE, 0, HT_BP), function(X) ht_ring(X));
  ht_slits(hatch_split, HT_X1 + HT_E + 1);
  hatch_markers();
}
module hatch_ac() { hatch_nose_ac(); hatch_tail_ac(); }
