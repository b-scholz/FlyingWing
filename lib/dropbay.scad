// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Payload drop bay (drop_bay = true): a stepped slot through the fuselage's floor, closed by one flush
//  vase door (drop_door) that hooks in at its front and is held shut by magnets at its aft end
// =====================================================================
//  Uses: fuselage (b_lo, sec_lo_in, cav_a, cav_floor, cav_mid, x_seq, ring_loft, br_grid), hatch (hm_half).
//
//  The payload (e.g. a water bottle) lies along X in the cavity over the slot and hangs from a release
//  (a servo-driven pin through a strap round it), not on the door. Released, it falls onto the door and
//  pushes it open against its magnets; the door swings down about its front edge (its pivot plate rests on
//  the floor beside the slot's narrowing front) and the bottle drops out; the airflow swings the door shut
//  again and the magnets catch it. Loading: through the open door from below.
//
//  The slot is the mirror of the top hatch's (lib/hatch.scad): inner outline drop_w wide (narrowed to the
//  cavity), a 45 deg point at the front (body_nose / body_tail print nose up: the wall closes over it at
//  45 deg), a SQUARE aft end (the door prints standing on its flat aft end); the seat drop_step[0] wider
//  all round and drop_step[1] deep (normal to the skin). Over the slot the keel cut is not needed: the slot
//  opens the cavity to the outside from below and keeps every layer one vase loop (the top hatch must not
//  overlap the slot in X: the two would cut the layer in two).
// =====================================================================
DR_ON = drop_bay;
function dr_ho(X) = min(drop_w/2, cav_a(X) - 2*body_lw - 3);
DR_X0 = DR_ON ? max(drop_x[0], bisect(function(X) dr_ho(X) - 1, CAV_X0, drop_x[1], true, 16)) : 0;
DR_X1 = drop_x[1];
DR_W  = drop_w/2;
DR_E  = drop_step[0];
DR_F  = drop_step[1];
// inner outline: 45 deg point at the front, square aft end
function dr_wi(X) = X < DR_X0 || X > DR_X1 ? 0 : min(dr_ho(X), X - DR_X0 + 0.5);
DR_XO = DR_X0 + 0.5 - DR_E*sqrt(2);                         // front point of the outer outline
// magnets: as the hatch's (pocket radius, ear half diagonal, ear centre |Y|), two pairs near the aft end
DM_Y   = DR_W + 2*body_lw + HM_R;
DM_EXT = HM_A + DM_Y - (DR_W + DR_E);
DR_MAGS = [DR_X1 - HM_R - 2*body_lw - 1, DR_X1 - HM_R - 2*body_lw - 1 - drop_magnet_dx];
function dr_wo(X) = X < DR_XO || X > DR_X1 + DR_E ? 0 :
  max(min(DR_W + DR_E, dr_ho(max(X, DR_X0)) + DR_E, X - DR_XO), max([for (m = DR_MAGS) DM_Y + HM_A - abs(X - m)]));
// seat surface (DR_F above the lower skin, normal to it) and cavity floor at X, y
// (aft end: the depth ramps in from 0 at the outer outline's end at 1:2, as the top hatch's seat - body_tail prints nose
// up, so there the seat begins; the door, whose flange follows the seat, ends at DR_XHE where it is 1.5 lines thick)
function dr_fd(X) = min(DR_F, max(0.05, (DR_X1 + DR_E - X)/2));
DR_XHE = DR_X1 + DR_E - 3*body_lw;
function dr_seat(X, y) = sec_lo_in(X, y, dr_fd(X), b_ye(X));
function dr_floor(X, y) = sec_lo_in(X, y, body_wall, b_ye(X));
// pivot plate on the door's plug at its front: slid DK_SLIDE aft it passes the slot, slid forward it rests on the floor
// beside the narrowing slot front (the door's hinge)
DK_SLIDE = drop_hook[0]/2;
DK_X1 = DR_X0 + 2.5;                                        // (where the plug under it is wide enough to hold it)
DK_X0 = DK_X1 + drop_hook[0];
function dk_w(X) = max(0.3, min(drop_hook[2]/2, dr_wi(X + DK_SLIDE) - drop_clear - 0.3, cav_a(X) - 3));
DR_BP = DR_ON ? concat([DR_XO, DR_X0, DR_X1, DR_X1 + DR_E, DK_X1, DK_X0, DK_X0 - drop_hook[1]], [for (k = [1:12]) DR_X0 + k],
                       [for (k = [1:8]) DR_X0 + k*k*0.3], [DR_X1 - drop_clear, DR_X1 - 0.05, for (k = [1:12]) DR_X1 - drop_clear - k*0.75, DR_X1 + DR_E - drop_clear - 0.05, DR_XHE], [for (k = [1:4]) DR_X1 + DR_E - k*DR_F/2],
                       [for (m = DR_MAGS, o = [-HM_A - DM_EXT, -HM_A, 0, HM_A, HM_A + DM_EXT]) m + o]) : [];

// ---- slot in the fuselage: seat (outer outline, DR_F deep) + slot through the floor (inner outline)
module drop_cut() if (DR_ON) {
  ring_loft(x_seq(DR_XO, DR_X1 + DR_E, 0, DR_BP), function(X) let(w = max(0.05, dr_wo(X)))
    concat([[-w, -200], [w, -200]], [for (j = [0:HM]) let(y = w - 2*w*j/HM) [y, dr_seat(X, y)]]));
  ring_loft(x_seq(DR_X0, DR_X1, 0, DR_BP), function(X) let(h = max(0.5, dr_wi(X)))
    [[-h, -200], [h, -200], [h, cav_mid(X)], [-h, cav_mid(X)]]);
}
// magnet pockets: in the seat (body = true: from the seat DR_D up into the wall) or in the flange top (down from the seat)
module drop_pockets(body) if (DR_ON) for (m = DR_MAGS) intersection() {
  translate([0, 0, -200]) linear_extrude(height = 400) dm_footprint(m, HM_R);
  for (sg = [-1, 1]) ring_loft(x_seq(m - HM_R*1.5, m + HM_R*1.5, 0, [m]), function(X)
    let(ys = [for (j = [0:8]) sg*DM_Y - HM_R - 1 + (2*HM_R + 2)*j/8])
    let(ye = b_ye(X), lo = body ? DR_F - 1 : DR_F - HM_D, hi = body ? DR_F + HM_D : DR_F + 1)   // depths normal to the skin
    concat([for (y = ys) [y, sec_lo_in(X, y, lo, ye)]], [for (j = [8:-1:0]) [ys[j], sec_lo_in(X, ys[j], hi, ye)]]));
}
// a thin fuselage wall (body_wall 4): the wall behind the pockets thickened into the cavity to DB_W (the cavity's outline is a polygon: on
// the steep side of a narrow pod its chords cut into the little that is left there)
DB_W = 1.5;
module drop_bosses() if (DR_ON && body_wall - DR_F - HM_D < DB_W) for (m = DR_MAGS) let(r = HM_R + 1.5) intersection() {
  translate([0, 0, -200]) linear_extrude(height = 400) dm_footprint(m, r);
  for (sg = [-1, 1]) ring_loft(x_seq(m - r*1.5, m + r*1.5, 0, [m]), function(X)
    let(ys = [for (j = [0:12]) sg*DM_Y - r - 1 + (2*r + 2)*j/12], ye = b_ye(X))
    concat([for (y = ys) [y, sec_lo_in(X, y, DR_F, ye)]], [for (j = [12:-1:0]) [ys[j], sec_lo_in(X, ys[j], DR_F + HM_D + DB_W, ye)]]));
}
module dm_footprint(m, r) for (sg = [-1, 1])
  polygon([for (k = [0:24]) let(d = r*sqrt(2)*(k/12 - 1)) [m + d, sg*DM_Y + hm_half(d, r)],
           for (k = [24:-1:0]) let(d = r*sqrt(2)*(k/12 - 1)) [m + d, sg*DM_Y - hm_half(d, r)]]);
module drop_pocket_zones() if (DR_ON) for (m = DR_MAGS) translate([0, 0, -200]) linear_extrude(height = 400) dm_footprint(m, HM_R + 1.5);

// the same in the fuselage's floor wall only (up to the section's mid line, inside the cavity there), and ahead of each pocket's point - print-upward -
// shrinking toward the cavity's line at 45 deg: the rib that ends there grows in from the skin instead of standing over the point at the wall's full
// height in one layer (shrinking to the middle of the wall, it left a piece of slit closed off beside the cavity, which a vase print leaves out)
module drop_pocket_wall_zones() if (DR_ON) for (m = DR_MAGS) let(r = HM_R + 1.5, ap = m - r*sqrt(2), zt = b_mid(m, DM_Y)) {
  intersection() { translate([0, 0, zt - 400]) linear_extrude(height = 400) dm_footprint(m, r); translate([m - 100, -200, -400]) cube([200, 400, 400 + zt]); }
  for (sg = [-1, 1]) let(f = function(y) let(yy = min(y, cav_a(ap) - 0.5)) (b_lo(ap, y) + cav_floor(ap, yy))/2, D = min(12, max(1, (cav_floor(ap, min(DM_Y, cav_a(ap) - 0.5)) - b_lo(ap, DM_Y))/2 + 1)))
    hull() {
      translate([ap - 0.05, sg*DM_Y, f(DM_Y)]) cube([1, 1, 2*D], center = true);
      for (e = [-1, 1]) let(d = 2*D + 0.5, g = function(y) cav_floor(ap, min(y, cav_a(ap) - 0.5))) translate([ap - 2*D, sg*(DM_Y + e*d), g(DM_Y) + e*(f(DM_Y + 2) - f(DM_Y - 2))/4*d]) cube([0.05, 0.1, 0.4], center = true);
    }
}

// ---- the door (aircraft frame): flange (outer outline, DR_F) + plug (inner outline, up to the cavity floor + drop_clear),
// drop_clear inside the slot (also short of the square aft end); one vase loop per (Y, Z) layer
function dr_ring(X) =
  let(yo = max(0.1, dr_wo(X) - drop_clear), wi = X <= DR_X1 - drop_clear ? dr_wi(X) - drop_clear : 0, plug = wi > 0.1,
      yi = plug ? min(wi, yo - 0.05) : 0.6*yo,
      // (plug top: rises from the flange at 45 deg over the first mm before its aft end, as the top hatch's - the door prints
      // standing on that end, so the plug does not start at its full height in one layer)
      zt = function(y) plug ? min(dr_floor(X, y) + drop_clear, dr_seat(X, y) + 0.05 + max(0, DR_X1 - drop_clear - X)) : dr_seat(X, y) + 0.05)
  concat([for (j = [0:HM]) let(y = -yo + 2*yo*j/HM) [y, b_lo(X, y)]],
         [for (j = [0:8]) let(y = yo + (yi - yo)*j/8) [y, dr_seat(X, y)]],       // (the seat followed: on a round belly a chord
         [for (j = [0:HM]) let(y = yi - 2*yi*j/HM) [y, zt(y)]],                 //  would stand off it where there is no plug)
         [for (j = [0:8]) let(y = -yi - (yo - yi)*j/8) [y, dr_seat(X, y)]]);
// pivot plate on the plug's front: its underside drop_clear over the cavity floor; its aft end grows from the plug at 45 deg
// (the door prints standing on its aft end, front up)
module drop_plate() let(t = drop_hook[1])
  ring_loft(x_seq(DK_X1, DK_X0, 0, [DK_X0 - t]), function(X) let(w = dk_w(X), tt = max(0.02, min(t, DK_X0 - X)),
      ys = [for (j = [0:HM]) w - 2*w*j/HM])
    concat([for (j = [HM:-1:0]) [ys[j], dr_floor(X, ys[j]) + drop_clear - 0.01]], [for (y = ys) [y, dr_floor(X, y) + drop_clear + tt]]));
// rib grid: the fuselage's diagonal slits from the skin and from the plug to a band in the middle of the flange; none around
// the pockets nor under the pivot plate
module dr_slits(xa, xb) difference() {
  br_grid(xa, xb);
  ring_loft(x_seq(xa - 1, xb + 1, 0, DR_BP), function(X) let(Xc = min(max(X, DR_XO + 0.1), DR_X1 + DR_E - 0.1),
      w = max(0.5, dr_wo(Xc) + 1), ys = [for (j = [0:HM]) -w + 2*w*j/HM], m = [for (y = ys) sec_lo_in(Xc, y, dr_fd(Xc)/2, b_ye(Xc))])
    concat([for (j = [0:HM]) [ys[j], m[j] - BR_B/2]], [for (j = [HM:-1:0]) [ys[j], m[j] + BR_B/2]]));
  drop_pocket_zones();
  translate([DK_X1 - 5, -100, -200]) cube([DK_X0 - DK_X1 + 7, 200, 400]);
  // none in the flange beside the plug: on a rounded belly it climbs the steep sides, where a vertical slit runs along it
  // and cuts a sliver off
  for (sg = [-1, 1]) translate([xa - 2, sg > 0 ? DR_W - 2*body_lw : -200 - DR_W + 2*body_lw, -200]) cube([xb - xa + 4, 200, 400]);
  // (that limit widens from the plug's top down to the band, as lib/planform.scad's wall_stop: a slit that comes in from it starts at the
  // plug's top and grows, instead of standing there at the steep side's full height in one layer)  (not over the first 3 mm: the plug grows on the ribs there)
  for (sg = [-1, 1]) ring_loft(x_seq(max(xa - 1, DR_XO + 0.1), min(xb + 1, DR_X1 - 3), 0, DR_BP), function(X) let(y0 = DR_W - 2*body_lw,
      M = function(y) sec_lo_in(X, y, dr_fd(X)/2, b_ye(X)), T = function(y) max(M(y), dr_floor(X, y) + drop_clear), L = WALL_K*30, K = 16,
      r = concat([[y0 + 0.5, T(y0) + 0.05]], [for (k = [0:K]) let(y = y0 - L*pow(k/K, 1.5)) [y, max(M(y), T(y) - (y0 - y)/WALL_K) + 0.02]],
                 [for (k = [K:-1:0]) let(y = y0 - L*pow(k/K, 1.5)) [y, M(y) - 0.02]], [[y0 + 0.5, M(y0) - 0.02]]))
    sg > 0 ? r : [for (k = [len(r) - 1:-1:0]) [-r[k][0], r[k][1]]]);
}
DR_XS = [min(DR_XO, DK_X1), min(DR_X1 + DR_E - drop_clear, DR_XHE)];
module drop_door_ac() if (DR_ON) difference() {
  union() {
    ring_loft(x_seq(DR_XO + 0.05, DR_XS[1], 0, DR_BP), function(X) dr_ring(X));
    drop_plate();
  }
  dr_slits(DR_XS[0] - 1, DR_XS[1] + 1);
  drop_pockets(false);
}
// keel cut outside the slot (the slot replaces it over DR_X0 .. DR_X1)
module keel_dr(xa, xb, bed = undef) if (!DR_ON || xb <= DR_X0 || xa >= DR_X1) keel(xa, xb, bed);
  else { if (xa < DR_X0) keel(xa, DR_X0, bed); if (xb > DR_X1) keel(DR_X1, xb, bed); }

