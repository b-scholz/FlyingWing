// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Spar joiner: THREE printed parts (PLA) joining the left and right main and
//  rear rods inside the fuselage cavity, built in the cavity through the hatch
// =====================================================================
//
//  Two V-shaped sleeves along the straight swept spar axes (main and rear),
//  each from wall to wall of the cavity, tied by a top plate (joiner_plate
//  thick) and longitudinal ribs (joiner_rib wide, joiner_rib_h deep under the
//  plate, on the centre line and at +-joiner_rib_y) into one stiff frame.
//  Its flat top lies 2 mm above the main rod; outboard, where the cavity gets
//  low, the sleeves fill it 0.3 mm inside its walls, so the frame is glued to the
//  floor, the top wall and the side walls. The flight computer and Rx sit on the
//  plate; the rods slide in through the spar channels from the wing roots.
//  Locating ridges: where the sleeves meet the cavity wall, the joiner follows the cavity offset by
//  -0.3 mm (glue gap) plus gr_p(X), the profile of the V-grooves in body_tail's cavity (fuselage.scad,
//  joiner_groove_*): two 45-deg trapezoid ridges (joiner_groove_h - 0.3 high) seat in the grooves and fix X.
//
//  The frame does not go into body_tail in one piece (the joint opening to body_nose is too small), so
//  it is cut on the centre line into two halves (joiner_left / joiner_right, joiner_gap apart), each
//  narrow enough on edge to pass through the hatch slot, and joined by a third part:
//    * joiner_base: a plate on the cavity floor (underside following the floor 0.3 mm inside it, flat top
//      JB_ZT), hatch_w - 2 wide so it drops in flat. Within its width the halves' sleeves, centre ribs and
//      two screw bosses per half reach down to its top (feet). Each half is glued onto it and fixed by two
//      M2 self-tapping screws from above through its bosses into the base (pilot holes in the base). The
//      halves butt on the centre line (glued): in a positive load the butt takes the compression of the
//      bending across the centre, the base the tension (the screws in shear), the base is glued to the floor.
//    * with a drop bay (its slot runs under the joiner, the payload hangs below it) the base cannot reach the floor:
//      it is a flat plate of the same width hanging under the sleeves (joiner_base_t thick), the halves' feet on
//      it as above. It stays on the bending's tension side (a strap on top would put the butt in tension).
//      There the cavity is deep and the sleeves would touch it with little more than their ends. So each sleeve has a foot over its
//      outer joiner_pad mm that reaches down to the cavity's sloping floor beside the slot (0.3 mm glue gap): it brings the
//      sleeve's end load into the fuselage. The floor falls inboard, so the half still slides outboard into its place.
//  Assembly: glue the base onto the floor (drop bay: hold it under the halves), lower each half on edge through the hatch,
//  turn it flat and slide it outboard onto the base until its sleeve end sits against the side wall with
//  its ridges in the grooves; glue, screw, then push the rods in from the root faces.
// ---------------------------------------------------------------------
function joiner_dir(i) = let(pr = spar_pt_ac(i, 0), pe = spar_pt_ac(i, spar_end_s(i))) (pe - pr)/(pe[1] - pr[1]);   // per mm of Y
function joiner_p0(i) = spar_pt_ac(i, 0) - bw*joiner_dir(i);                         // centre line
function joiner_a(i) = jt_on(i) ? jt_y0(i) - 0.2 : bw - body_wall;                 // sleeve to the side wall (trimmed by the cavity), or to
                                                                                    // its joiner_collar in the wall's tunnel (lib/body.scad)
function joiner_d(i) = [main_spar_d, rear_spar_d][i];
function joiner_r(i) = (joiner_d(i) + 4)/2;                                          // sleeve radius
// front X of the joiner on the centre line (battery bay limit)
JOINER_X0 = joiner_p0(0)[0] - (main_spar_d + 4)/2;
JOINER_X1 = joiner_p0(1)[0] + (rear_spar_d + 4)/2;
// flat top: 2 mm above the main rod
JOINER_T  = joiner_p0(0)[2] + main_spar_d/2 + 2;

// ---- the third part: base on the floor, or (drop bay, or a floor far below the sleeves: a belly pod) a plate hanging
// under the sleeves
JB_W   = hatch_w - 2;                                                                 // width: through the hatch flat
// X range: the sleeves over its width (they run aft with the sweep)
JB_X   = [JOINER_X0, joiner_p0(1)[0] + JB_W/2*joiner_dir(1)[0] + joiner_r(1)];
function jb_floor_pts() = [for (k = [0:12], j = [0:6]) let(X = lerp(JB_X[0], JB_X[1], k/12), y = JB_W/2*j/6) cav_floor(X, y)];
JB_FMAX = max(jb_floor_pts());
JB_FAVG = sumv(jb_floor_pts())/len(jb_floor_pts());
JN_LOW = min(joiner_p0(0)[2] - joiner_r(0), joiner_p0(1)[2] - joiner_r(1));           // the sleeves' lowest point
JB_FLOOR = !drop_bay && JN_LOW - JB_FMAX <= 20;
// base top (the halves' feet end joiner_gap above it): over the floor, or (drop bay) at the sleeves' lowest point
JB_ZT  = JB_FLOOR ? JB_FMAX + joiner_base_t : JN_LOW - joiner_gap;
// screws: per half two, beside the main sleeve's aft side and the rear sleeve's front side at |Y| JS_Y
JS_R   = joiner_screw[2]/2;
JS_Y   = max(joiner_rib + JS_R - 1, JB_W/2 - JS_R - 1.5);   // (overlapping the centre rib on a narrow hatch, never tangent)
JS_X   = let(xm = joiner_p0(0)[0] + JS_Y*joiner_dir(0)[0] + joiner_r(0), xr = joiner_p0(1)[0] + JS_Y*joiner_dir(1)[0] - joiner_r(1))
         xr - xm >= 4*JS_R + 2 ? [xm + JS_R - 1, xr - JS_R + 1] : [(xm + xr)/2];
JS_P   = [for (x = JS_X, sg = [-1, 1]) [x, sg*JS_Y]];
// the halves' underside (their feet on the base)
JN_ZB  = JB_ZT + joiner_gap;
// the outer feet on the cavity's floor (no base on the floor, see above): from |Y| jp_y0 to the sleeve's end; only where the
// half with its feet still goes on edge through the hatch (a small fuselage with a deep pod: no feet)
function jp_y0(i) = max(JB_W/2 + 5, joiner_a(i) - joiner_pad);
function jp_z(i, y) = let(X = joiner_p0(i)[0] + y*joiner_dir(i)[0]) min([for (e = [-1, 1]) cav_floor(X + e*joiner_r(i), y)]) + 0.3;
JP_LOW = min([for (i = [0, 1], k = [0:4]) jp_z(i, lerp(jp_y0(i), joiner_a(i), k/4))]);      // the feet's lowest point
JP_ON  = !JB_FLOOR && joiner_pad > 0 && JOINER_T - JP_LOW <= hatch_w - 1;
JN_ZL  = JP_ON ? min(JN_ZB, JP_LOW) : JN_ZB;                                          // the halves' lowest point
module jn_pads() if (JP_ON) for (i = [0, 1]) let(dir = joiner_dir(i), p0 = joiner_p0(i), r = joiner_r(i), y0 = jp_y0(i), a = joiner_a(i))
  intersection() {
    hull() for (y = [y0 - 2*r, a + 2*r], z = [p0[2], JN_ZL - 5]) let(p = p0 + y*dir) translate([p[0] - r, y, z]) cube([2*r, 0.01, 0.01]);
    translate([-500, y0, -500]) cube([1000, a - y0, 1000]);
  }
// screw length: through the boss into the base
JS_GRIP = joiner_base_t - 0.8;
JS_L    = let(need = JOINER_T - JN_ZB + JS_GRIP, st = [6, 8, 10, 12, 16, 20, 25, 30])
          max(concat([st[0]], [for (l = st) if (l <= need) l]));

// one half (right: sg = 1; left: mirrored), before the cuts
module jn_half_raw() {
  // V sleeve halves (each runs on by a sleeve diameter past the centre line and the side wall and is cut flat at
  // Y = 0 and Y = joiner_a: the swept axis meets both planes at an angle, so square-cut ends would leave a notch on
  // the outer side of the V's angle and a short aft side at the wall)
  for (i = [0, 1]) let(dir = joiner_dir(i), p0 = joiner_p0(i), d = joiner_d(i), e = d + 4, a = joiner_a(i))
    intersection() {
      hull() {
        cyl_between(p0 - e*dir, p0 + (a + e)*dir, d + 4);
        for (p = [p0 - e*dir, p0 + (a + e)*dir]) translate([p[0] - (d + 4)/2, p[1], JOINER_T - 1]) cube([d + 4, 0.01, 1]);
      }
      translate([-500, 0, -500]) cube([1000, a, 1000]);
    }
  // half the top plate and the ribs under it (the centre rib whole on each half: they butt on the centre line)
  let(x0 = joiner_p0(0)[0], x1 = joiner_p0(1)[0], w = joiner_rib_y + joiner_rib, zr = JOINER_T - joiner_plate - joiner_rib_h) {
    hull() for (y = [0, w]) {
      translate([x0, y, JOINER_T - joiner_plate]) cube([0.01, 0.01, joiner_plate]);
      translate([x1, y, JOINER_T - joiner_plate]) cube([0.01, 0.01, joiner_plate]);
    }
    for (y = [0, joiner_rib_y - joiner_rib/2]) let(zb = y < JB_W/2 ? JN_ZB : zr)
      translate([x0, y, zb]) cube([x1 - x0, joiner_rib, JOINER_T - zb + 0.01]);
  }
  // feet: over the base's width the sleeves reach down to it
  for (i = [0, 1]) let(dir = joiner_dir(i), p0 = joiner_p0(i), r = joiner_r(i))
    hull() {
      cyl_between(p0 - 2*dir, p0 + JB_W/2*dir, 2*r);
      for (p = [p0 - 2*dir, p0 + JB_W/2*dir]) translate([p[0] - r, p[1], JN_ZB]) cube([2*r, 0.01, 0.01]);
    }
  // screw bosses
  for (q = JS_P) if (q[1] > 0)
    translate([q[0], q[1], JN_ZB]) cylinder(d = joiner_screw[2], h = JOINER_T - JN_ZB + 0.01, $fn = 32);
}

// right half (sg = 1) or left half (sg = -1) in place
module joiner_half(sg = 1) mirror([0, sg < 0 ? 1 : 0, 0]) difference() {
  intersection() {
    union() {
      intersection() {
        jn_half_raw();
        translate([-500, joiner_gap/2, JN_ZB]) cube([1000, 500, JOINER_T - JN_ZB]);
      }
      jn_pads();
    }
    cav_loft(JOINER_X0 - 20, JOINER_X1 + 20 + bw*abs(joiner_dir(1)[0]), -0.3);
  }
  for (i = [0, 1]) let(dir = joiner_dir(i), p0 = joiner_p0(i))
    cyl_between(p0 - 2*dir, p0 + (bw + 10)*dir, joiner_d(i) + 0.2);
  for (q = JS_P) if (q[1] > 0) translate([q[0], q[1], JN_ZB - 1]) cylinder(d = joiner_screw[1], h = JOINER_T - JN_ZB + 2, $fn = 16);   // clearance
}

// Longitudinal locating groove (fixes Y; the ring grooves at GR_X fix X): a trapezoid V-groove along the cavity floor's centre
// line under the base (joiner_groove_h deep, joiner_groove_tip flat, 45 deg flanks; in body_tail's nose-up print it runs
// vertically - a notch in every layer's floor line, no overhang - and its ends rise at 45 deg in X), the base's underside a
// matching ridge (the groove's profile raised dz: 0.3 mm glue gap normal to the flanks). Only on a base that sits on the floor.
JB_GR = joiner_groove_h > 0 && JB_FLOOR;
JB_GX = [max(JB_X[0], body_split + 1) + 2, JB_X[1] - 2];
function jb_gh(X) = max(0.01, min(joiner_groove_h, X - JB_GX[0], JB_GX[1] - X));
module jb_groove(dz = 0) if (JB_GR && JB_GX[1] - JB_GX[0] > 2*joiner_groove_h + 2)
  let(c = joiner_groove_tip/2, H = joiner_groove_h + 1)
  ring_loft(x_seq(JB_GX[0], JB_GX[1], 3, [JB_GX[0] + joiner_groove_h, JB_GX[1] - joiner_groove_h]), function(X)
    let(h = jb_gh(X), f = cav_floor(X, 0) + dz, w = c + h + 1)
      [[-w, f + 1], [-c, f - h], [c, f - h], [w, f + 1], [w, f + H + 1], [-w, f + H + 1]]);
module jb_ridge() intersection() {
  jb_groove(0.3*sqrt(2));
  translate([JB_X[0], -JB_W/2, JB_Z0]) cube([JB_X[1] - JB_X[0], JB_W, JB_ZT - JB_Z0]);
}

// the third part in place (pilot holes for the screws, blind)
JB_Z0 = JB_FLOOR ? JB_FMAX - 200 : JB_ZT - joiner_base_t;
module joiner_base() difference() {
  union() {
    intersection() {
      translate([JB_X[0], -JB_W/2, JB_Z0]) cube([JB_X[1] - JB_X[0], JB_W, JB_ZT - JB_Z0]);
      cav_loft(JOINER_X0 - 20, JOINER_X1 + 20, -0.3);
    }
    jb_ridge();
  }
  for (q = JS_P) let(dz = (JB_FLOOR ? JB_ZT - cav_floor(q[0], q[1]) : joiner_base_t) - 0.8)
    translate([q[0], q[1], JB_ZT - dz]) cylinder(d = joiner_screw[0], h = dz + 1, $fn = 16);
  rl_pilots();                                               // (drop bay: release_mount's screws, from below)
}

// ---- joiner collars: where the cavity no longer holds the sleeve, the spar's tunnel (lib/body.scad: jt_*) runs on through the
// side wall to the fused plate behind the root face. The collar fills it (0.3 mm glue gap): V-shaped like the tunnel, the rod
// bore through it, to 0.3 mm short of the plate. Inboard of the tunnel's mouth (a Y plane, where the sleeve ends 0.2 mm short) it goes on
// into the cavity as a socket for the joiner half's sleeve (JC_L long at most, clear of the half's plate and ribs): walls JC_T thick beside and under the
// sleeve, JC_G from it, as far as the cavity has room; open at the top, so the half goes in from above as well as from inboard, and round
// the half's foot (joiner_pad), where there is one. Pushed along the rod into the tunnel from the cavity and glued to the walls and
// against the plate; then the halves go in, glued. One part per side holds both collars (main, rear), printed standing on their plate face.
JC_K = [for (k = [0, 1]) if (jt_on(k)) k];
JC_L = 14;
JC_T = 1.2;
JC_G = 0.2;
function jc_len(k) = rf_y1(k) - 0.3 - jt_y0(k);                                                   // in the tunnel
function jc_y0(k) = min(jt_y0(k) - 1, max(jt_y0(k) - JC_L, joiner_rib_y + joiner_rib + 1, JB_W/2 + 1));   // the socket's inboard end
// the sleeve's outline grown by g between |Y| ya and yb, its flat top at JOINER_T + t
module jc_sleeve(k, g, ya, yb, t = 0) let(r = joiner_r(k) + g, e = 2*r) intersection() {
  hull() {
    cyl_between(rc_pt(k, ya - e), rc_pt(k, yb + e), 2*r, $fn = 48);
    for (y = [ya - e, yb + e]) let(p = rc_pt(k, y)) translate([p[0] - r, y, JOINER_T + t - 1]) cube([2*r, 0.01, 1]);
  }
  translate([-500, ya, -500]) cube([1000, yb - ya, 1000]);
}
module jc_socket(k) let(y0 = jc_y0(k), y1 = jt_y0(k), c = JC_G + JC_T) difference() {
  intersection() {
    hull() { jc_sleeve(k, c, y0, y1 + 1); jc_sleeve(k, 0, y0, y1 + 1 + c); }                      // (45 deg back to the tunnel's filling: no overhang)
    jc_cav(-0.3);
  }
  jc_sleeve(k, JC_G, y0 - 1, y1, 50);
  if (JP_ON) hull() for (y = [y0 - 1, y1]) let(p = rc_pt(k, y), r = joiner_r(k) + JC_G) translate([p[0] - r, y, p[2] - 200]) cube([2*r, 0.01, 200]);
}
// the cavity d inside its walls (without the locating grooves, with the joint's inset)
module jc_cav(d) let(xa = JOINER_X0 - 20, xb = JOINER_X1 + 20 + bw*abs(joiner_dir(1)[0])) intersection() {
  cav_loft(xa, xb, d, false);
  cav_loft(xa, xb, d);
}
module joiner_collar_ac(k) difference() {
  union() {
    intersection() {
      jt_shape(k, jt_r(k) - 0.3, 0.3);                         // the tunnel (lib/body.scad), 0.3 mm glue gap all round
      for (z = [-0.3, 0.3]) translate([0, 0, z]) rf_skin(k, jt_y0(k) - 2);
      translate([-500, jt_y0(k), -500]) cube([1000, jc_len(k), 1000]);
    }
    jc_socket(k);
  }
  cyl_between(rc_pt(k, jc_y0(k) - 5), rc_pt(k, bw + 5), joiner_d(k) + 0.2, $fn = 32);
}
// print: aircraft Y down (the plate face on the bed), X and Z in the bed plane; the two collars side by side; left: mirrored
module joiner_collars_print(sg = 1) mirror([sg < 0 ? 1 : 0, 0, 0])
  for (j = [0:len(JC_K) - 1]) let(k = JC_K[j], ye = jt_y0(k) + jc_len(k), p = rc_pt(k, ye))
    translate([j*(2*jt_rs(0)*sqrt(2) + 10), 0, 0]) multmatrix([[1, 0, 0, -p[0]], [0, 0, 1, -p[2]], [0, -1, 0, ye], [0, 0, 0, 1]])
      joiner_collar_ac(k);
JC_M = sumv(concat([0], [for (k = JC_K) 2*1.24*(jc_len(k)*(PI*pow(jt_r(k) - 0.3, 2) + pow(jt_r(k) - 0.3, 2) - PI/4*pow(joiner_d(k) + 0.2, 2))
                                                 + (jt_y0(k) - jc_y0(k))*JC_T*(PI + 2)*joiner_r(k))/1000]));   // g, both sides (solid)

// the assembled joiner (assembly, exploded views)
module joiner() { joiner_half(1); joiner_half(-1); joiner_base(); for (sg = [-1, 1], k = JC_K) mirror([0, sg < 0 ? 1 : 0, 0]) joiner_collar_ac(k); }

// fit through the hatch: the base flat (its width and length against the slot), a half on edge (its height against
// the slot's width, its length along the slot)
JB_FIT = [hatch_w - JB_W, (HT_X1 - HATCH_X0) - (JB_X[1] - JB_X[0])];
JN_FIT = [hatch_w - 1 - (JOINER_T - JN_ZL), (HT_X1 - HATCH_X0) - (JB_X[1] - JOINER_X0 + 2*joiner_a(0)*abs(joiner_dir(1)[0]))];

// mass (PLA, 4 walls / 30 % infill ~ 60 % of solid): sleeves + plate + ribs, the feet, the base or strap
JOINER_M = let(sl = sumv([for (i = [0, 1]) let(d = joiner_d(i), h = JOINER_T - joiner_p0(i)[2] + (d + 4)/2)
                            2*joiner_a(i)*((d + 4)*h - PI*d*d/4)]),
               pl = 2*(joiner_rib_y + joiner_rib)*(joiner_p0(1)[0] - joiner_p0(0)[0])*joiner_plate,
               rb = 4*joiner_rib*joiner_rib_h*(joiner_p0(1)[0] - joiner_p0(0)[0]),
               ft = sumv([for (i = [0, 1]) let(d = joiner_d(i)) JB_W*(d + 4)*max(0, joiner_p0(i)[2] - (d + 4)/2 - JN_ZB)])
                    + 4*PI*JS_R*JS_R*(JOINER_T - JN_ZB)
                    + (!JP_ON ? 0 : sumv([for (i = [0, 1], k = [0:4]) let(L = joiner_a(i) - jp_y0(i), y = jp_y0(i) + L*(k + 0.5)/5)
                         2*2*joiner_r(i)*L/5*max(0, joiner_p0(i)[2] - joiner_r(i) - jp_z(i, y))])),
               bs = JB_W*(JB_X[1] - JB_X[0])*(JB_FLOOR ? JB_ZT - JB_FAVG : joiner_base_t))
  (sl + pl + rb + ft + bs)*1.24*0.6/1000 + JC_M;
