// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Fuselage servos in the cavity: fits, servo cradles, report
// =====================================================================
//  The part of the fuselage servo drive that needs the fuselage cavity (lib/fuselage.scad: cav_floor,
//  cav_ceil, cav_a) and the spar joiner (JOINER_*).
//  Geometry of the drive itself: fservo.scad. Exploded drive view: exploded_drive.scad.
// =====================================================================

// ---------------------------------------------------------------------
//  Fits: the servo in the pod's bay, the cut horn in the driven surface
// ---------------------------------------------------------------------
// clearance of a local point (radius r around it) to the cavity: floor, ceiling and side
function fs_clr(q, r = 0) = let(p = fs2a(q))
  min(cav_ceil(p[0], p[1]) - p[2] - r, p[2] - cav_floor(p[0], p[1]) - r, cav_a(p[0]) - p[1] - r);
// gap between the two servos at the centre line, and to the rear spar sleeve of the joiner (ahead of the case)
function fs_mid_gap()  = 2*min([for (x = [FS_X0, FS_X1], z = [-FS_T/2, FS_T/2]) fs2a([x, -FS_W, z])[1]]);
function fs_joiner_gap() = min([for (y = [-FS_W, -FS_W/2, 0], z = [-FS_T/2, FS_T/2]) let(p = fs2a([FS_X0, y, z]))
                                 p[0] - (spar_pt_ac(1, p[1] - bw)[0] + (rear_spar_d + 4)/2)]);
// the cavity floor under a local point (local z): plumb below the point, then where the frame's slightly tilted z meets a
// steep floor (a belly pod's sides)
function fs_floor_z1(x, y, z) = let(p = fs2a([x, y, z])) z + (cav_floor(p[0], p[1]) - p[2])/FS_EZ[2];
function fs_floor_z(x, y) = let(z = fs_floor_z1(x, y, 0)) drop_bay ? fs_floor_z1(x, y, fs_floor_z1(x, y, z)) : z;
function fs_mount_m() = !FS ? 0 : 1.24*0.6*(((ST_PX[1] - ST_PX[0])*(ST_PY[1] - ST_PY[0]) - FS_LC*(ST_PY[1] - ST_YB))*(ST_PZ[1] - ST_PZ[0])
                             + (ST_FL ? 0 : (ST_UP ? 2*ST_ER : 10)*(ST_PY[0] - ST_YE + ST_ER)*4)
                             + FS_LC*(ST_PY[1] - ST_YB)*1.2 + (ST_FL ? 2.3*9*10 + 6*8*ST_T : 0))/1000;   // cradle (g, PLA ~60 % solid): frame, ear, plate, flange
// both sides in the aircraft frame; ex: the exploded view - the servos outboard out of their cradles, the cradles inboard, each on its own
// side of the centre line
module fs_parts(ex = 0) if (FS) {
  kc = ex*max(0, min(40, fs2a([ST_PX[1], ST_PY[0], 0])[1] - 4));
  both_sides() multmatrix(M_FS) translate([0, ex*22, 0]) fs_servo_local();
  for (sg = [-1, 1]) translate(-kc*[FS_EY[0], sg*FS_EY[1], FS_EY[2]]) color("SeaGreen") st_cradle_ac(sg);
}
module fs_report() { fs_report0(); st_report(); fs_slot_report(); }

// skin left round the bay (local: corners and edge midpoints of the case section + clearance, along the case) and round the
// dome's bore; the cradle's section at the bay's inboard start in the cavity (it slides out from there)
function fs_skin(q) = let(p = fs2a(q)) min(b_up(p[0], p[1]) - p[2], p[2] - b_lo(p[0], p[1]));
FS_BAY_SKIN = FS ? min([for (x = [FS_X0, FS_CX, FS_X1], y = [-FS_W, -FS_W/2, 0], z = [-FS_BH, FS_BH]) fs_skin([x, y, FS_BZ + z])]) : 0;
FS_DOME_SKIN = FS ? min([for (a = [0:30:330], y = [0, servo_dome[1], (bw - 0.3 - FS_O[1])/FS_EY[1]]) fs_skin([FS_DR*cos(a), y, FS_DR*sin(a)])]) : 0;
// Bay: the case's section (servo_clear all round) swept along the axis from the cavity (FS_BY0: the servo goes in through
// the hatch and slides outboard along the axis) to the case top, its forward end a 45 deg gable (a void's roof in the nose-up
// print); grown by g it is the rib-free zone. The dome's bore on from the case top to the face is the root-face hole k = 2
// (lib/body.scad: rc_*), V-shaped and capped like the spar bores.
// Aft end (the void's floor): the axis is swept, so a flat end opens layer by layer from the root face inwards, 1/tan(sweep) mm per
// mm, the wall's line over the hollow between the skins. So the end is drawn out to a point aft and inboard, inside the cavity:
// the bay opens from the cavity outwards at 45 deg. fs_bt: how far (mm aft and inboard), the furthest that keeps the skin
// over the bay and ends in the cavity ahead of the cone's ledge; 0 (a flat end): there is none. Near the base, where the cavity is only a
// mm or two away: a short one whose cut through the wall (up to fs_bt_x) ends ahead of the ledge and the alignment rods.
function fs_a2(v) = [v*FS_EX, v*FS_EY, v*FS_EZ];                             // aircraft direction -> local
function fs_bt_ok(w) = let(e = [FS_X1, 0, FS_BZ], d = w*fs_a2([1, -1, 0]), P = fs2a(e + d))
  P[0] <= tail_x - (ar_on(1) ? max(ledge_len, AR_L[1][0]) : ledge_len) - 3 && P[1] <= ar_cw(1, P[0], P[2]) - 1   // (ahead of the alignment rods' bosses)
  && min([for (t = [0.1:0.1:0.9], z = [-1, 1]) let(q = e + t*d + [0, 0, z*(1 - t)*FS_BH]) fs_clr(q) > 0 ? 99 : fs_skin(q)]) >= min(FS_PS, FS_BAY_SKIN) - 0.02;
// The cavity narrows at 45 deg to the cone's ledge itself (ar_cw): where the bay's corner lies outside that line, the point reaches a
// little further inboard, to 0.5 mm inside the cavity, at most 1.4 mm per mm (54 deg: each layer still rests on half the line below).
function fs_in_cav(q) = let(P = fs2a(q)) fs_clr(q) > 0 && P[1] <= ar_cw(1, P[0], P[2]);
function fs_bt_d(w) = let(e = fs2a([FS_X1, 0, FS_BZ])) fs_a2([w, min(-w, ar_cw(1, e[0] + w, e[2]) - 0.5 - e[1]), 0]);
function fs_bt_x(w) = let(e = [FS_X1, 0, FS_BZ], d = fs_bt_d(w)) max([for (t = [0:0.1:1], z = [-1, 0, 1]) let(q = e + t*d + [0, 0, z*(1 - t)*FS_BH]) fs_in_cav(q) ? 0 : fs2a(q)[0]]) + 0.1*w;
function fs_bt_near(w) = let(e = [FS_X1, 0, FS_BZ], d = fs_bt_d(w), E = fs2a(e), P = fs2a(e + d)) E[1] - P[1] <= 1.4*w && fs_in_cav(e + d)
  && fs_bt_x(w) <= tail_x - (ar_on(1) ? max(ledge_len, AR_L[1][0] + 4) : ledge_len) - 0.3
  && min([for (t = [0.1:0.1:0.9], z = [-1, 1]) let(q = e + t*d + [0, 0, z*(1 - t)*FS_BH]) fs_in_cav(q) ? 99 : fs_skin(q)]) >= min(FS_PS, FS_BAY_SKIN) - 0.02;
// the point (local, from the bay's aft corner); undef: none
function fs_bt() = let(w = [for (w = [4:FS_W]) if (fs_bt_ok(w)) w], n = [for (w = [4:0.5:FS_W]) if (fs_bt_near(w)) w]) len(w) ? max(w)*fs_a2([1, -1, 0]) : len(n) ? fs_bt_d(n[0]) : undef;   // (the shortest: clear of the rods' bosses)
module fs_bay_local(g = 0) translate([0, 0, FS_BZ]) hull() {
  translate([FS_X0 - g, FS_BY0, -FS_BH - g]) cube([FS_L + 2*g, -FS_BY0 + g, 2*(FS_BH + g)]);
  translate([FS_X0 - FS_BH - 2*g, FS_BY0, -0.01]) cube([0.01, -FS_BY0 + g, 0.02]);
  // (on webs, FS_FY: a level floor from the bay's outboard corner to inside the cavity - it opens in one layer, on the webs below it)
  if (len(FS_FY)) let(y = max(FS_BY0, (FS_FC - 1 - fs2a([FS_X1, 0, 0])[1])/FS_EY[1]))
    translate([FS_X1 + g - y*max(0, FS_EY[0]/FS_EX[0]) - 0.02, y, -FS_BH - g]) cube([0.02, 0.02, 2*(FS_BH + g)]);
  let(d = fs_bt()) if (d != undef) translate(d + g*fs_a2([1, -1, 0]) + [FS_X1 + g, 0, 0]) cube(0.02, center = true);
}
// (the bay is square to the swept axis: its forward end comes close to the root face, the void itself stops a skin short of it)
module fs_bay(g = 0) if (FS) both_sides() intersection() {
  multmatrix(M_FS) fs_bay_local(g);
  if (g == 0) translate([-1000, -bw, -500]) cube([2000, 2*bw - FS_PS, 1000]);
  else cube(4000, center = true);
}
// Webs under a level floor: near the base there may be no room for the point, and the bay's wall line would span more than a bridge
// from the cavity to the bay's outboard end. Rib slits from both skins to the band, from the print bed up to the floor: one under
// the bay's outboard wall, the others FS_WEB apart at most, carry it.
FS_WEB = 7.5;
FS_BRG = 8;                                                      // (a shorter stretch of wall line is a bridge: no webs)
FS_FC = !FS ? 0 : let(p = fs2a([FS_X1, 0, 0])) min(ar_cw(1, p[0], p[2]), cav_a(p[0]));    // the cavity's side at the floor's X
FS_FY = !FS ? [] : let(y1 = fs2a([FS_X1, 0, 0])[1] + slit_w, w = y1 - FS_FC, n = ceil(w/FS_WEB))
  fs_bt() != undef || w <= FS_BRG ? [] : [for (k = [0:n - 1]) y1 - k*w/n];
module fs_bay_webs() if (len(FS_FY)) let(x0 = fs2a([FS_X1, 0, 0])[0]) difference() {
  both_sides() for (y = FS_FY) translate([x0, y - slit_w/2, -500]) cube([tail_x - x0 + 1, slit_w, 1000]);
  b_band(x0 - 1, tail_x + 1, true);
}
module fs_report0() if (FS) {
  echo(str("fuselage servos (servo ", FSV_SIZE, ", ", FSV_MASS, " g): in its cradle in a bay of body_tail's pod, output shaft ON the hinge axis, case ",
           fservo_case_aft ? "aft" : "ahead", " of the shaft, case top at |Y| ", FS_O[1], " (X ", FS_O[0], ", Z ", FS_O[2], "), turned ", atan2(FS_EY[0], FS_EY[1]),
           " deg in plan to the swept axis; the stock horn on the spline, cut to the ", DR_NAME, "'s root profile and glued into its slot: 1:1, +-", elevon_throw,
           " deg. Gap between the servos ", fs_mid_gap(), " mm, to the joiner's rear sleeve ", fs_joiner_gap(), " mm; the cradle at ", ST_LONG ? "the bay's inboard start" : "its inboard end", " (|Y| ",
           fs2a([0, ST_LONG ? FS_BY0 : ST_PY[0], 0])[1], ") clears the cavity", FS_NARROW ? "" : str(" by ", FS_IN_FIT, " mm"), " (it goes in through the hatch and slides outboard along the axis) -> ",
           ok(fs_mid_gap() >= 1 && fs_joiner_gap() >= 0.5 && FS_IN_FIT >= 0)));
  echo(str("servo pod (each side): the fuselage raised to +-", FS_PH, " mm about ", abs(FS_BZ), " mm ", FS_PSD > 0 ? "above" : "below", " the hinge axis over the bay (case + ", servo_clear, " mm + the mount's plate, ", FS_PLT, " mm", FS_PSD > 0 ? " above" : " below", ", + a ", FS_PS,
           " mm skin), fairings ", fservo_pod_fair[0]*FS_PH, " mm ahead / ", fservo_pod_fair[1]*FS_PH, " mm behind; skin left round the bay ", FS_BAY_SKIN,
           " mm, round the dome's bore ", FS_DOME_SKIN, " mm; end wall between the case top and the root face ", bw - FS_O[1], " mm (the case top rests on it); dome bore ",
           2*FS_DR, " mm (V, capped at the face: cut the cap off) -> ", ok(FS_BAY_SKIN >= 2*body_lw && FS_DOME_SKIN >= 2*body_lw && bw - FS_O[1] >= servo_dome[1] + 0.5, "TOO THIN")));
  echo(str("cut servo horn (each side): hub ", FSV_HUB, " mm on the spline (screw), plate ", FSV_ARM[1], " mm from ", FSV_SHAFT[1],
           " mm above the case top: cut it to the ", DR_NAME, "'s root profile less ", HS_SKIN, " mm skins - ", HS_H, " mm high at the hub, ", HS_H1, " mm at the arm's end ",
           FSV_ARM[0], " mm aft of the axis (the slot is 0.2 mm larger; nothing forward of the axis beyond the nose); the plate is square to the swept axis, so it is ",
           HS_IN[0], " mm inside the ", DR_NAME, "'s inboard end at the hub and ", HS_IN[1], " mm at the arm's end (the rest in the ", DR_S0,
           " mm end gap). The slot is open toward the inboard end (the horn slides in as the wing goes onto the spar rods, the ", DR_NAME,
           " at neutral) and forward through the nose; glue the horn in with epoxy after a dry fit -> ", ok(HS_H >= 1 && HS_H1 >= 0.6 && HS_IN[1] >= 0.2, "THIN")));
}


// ---------------------------------------------------------------------
//  Servo cradles: PLA, one per side; the servo is screwed into the cradle, the cradle to body_tail
// ---------------------------------------------------------------------
//  The cradle fills the pod's bay round the servo (0.15 mm clearance): a tray, closed on one flat side by a plate (FS_PLT), with a recess for the
//  case between two posts and a block behind it. The servo is laid into the recess, its tabs on the posts' ends, its lead in the channel at the
//  shaft's end, and fixed with its own two screws through the tabs into the posts (along the shaft: pilot holes fservo_tab_screw). The
//  cradle with the servo then slides outboard along the axis into the bay until the case top meets the end wall, and one M2 screw holds it:
//    * in a narrow fuselage (ST_FL): a flange ahead of the forward post, on the cavity floor. It keeps away from the centre line, so the second servo in its
//      cradle still gets past the first (~20 mm further inboard, then outboard into its bay); the screw leans toward the centre line, square
//      to the driver that comes through the hatch slot,
//    * in a wide one: a foot on the cavity floor, forward to an ear ahead of the bay, beside the centre line under the hatch slot (screw from above),
//    * with a drop bay (no floor there) an ear inboard of the block under the cavity's ceiling (screw from below, through
//      the open door).
//  servo_cradle_screw = [pilot d, clearance d, ear thickness]: an M2 self-tapping screw into a blind socket in the cavity wall - a
//  pilot hole into the ribbed wall with two reinforcing ring slits round it (their double walls fuse into a solid ring the
//  thread bites into, as at hatch_tail's screws), its footprint capped at 45 deg along X (the wall prints standing nose
//  up: a hole along Z is horizontal in the print).
ST_ON  = FS;
ST_UP  = drop_bay;                                               // the ear under the ceiling
ST_T   = servo_cradle_screw[2];
ST_ER  = 3.2;                                                    // ear half size
// sockets: pilot depth (2 lines of skin left behind it), ring slits, slit-free radius
ST_RP  = servo_cradle_screw[0]/2;
ST_SD  = max(1.5, min(5, body_wall - 2*body_lw - 0.3));
ST_L   = let(n = ST_T + 0.2 + ST_SD, l = [for (l = [4, 5, 6, 8, 10]) if (l <= n) l]) max(l);   // the longest screw that does not reach the skin
ST_PI  = body_lw + 0.3;
ST_RR  = [for (k = [1:2]) ST_RP + k*ST_PI];
ST_RB  = ST_RP + 3*ST_PI + body_lw;
// the body: the bay's section less 0.15 mm, from the tabs' inner face to the block behind the case. A narrow fuselage (its cavity
// reaches out to the servos): the block is ST_BLK thick - the servo in its cradle must still pass the other side's, fitted before
// it (it slides ~15 mm inboard out of the pod, then forward under the hatch); a wide one (a waist between cavity and pod): the block
// fills the bay to 2 mm inboard of its mouth, so that the foot starts in the cavity
ST_BLK = 3;
ST_BV  = 1.2;                                                     // bevel of its aft edges
ST_PX = [FS_X0 + 0.15, FS_X1 - 0.15];
ST_PZ = [FS_BZ - FS_BH + 0.15, FS_BZ + FS_BH - 0.15];
ST_PO  = -FS_TB[2] - FS_TB[1] - 6;                                 // the plate ends here: outboard of it the second servo has to pass under the pod's edge
ST_LONG = !FS_NARROW && fs2a([ST_PX[1], FS_BYW - 2, 0])[1] >= 25;
ST_PYB = ST_LONG ? FS_BY0 - 2 : -FS_W - 0.3 - ST_BLK;             // the body's inboard end
// a flange ahead of the forward post instead of an ear beside the centre line: up to this width of the fuselage (mm)
ST_FL = FS && !drop_bay && body_width < 180;
// the ear (local x, y): ahead of the body beside the centre line, or inboard of it (drop bay); its point on the cavity wall (aircraft)
ST_EY  = max(ST_ER + 0.5, hatch_w/2 - 2.3);                       // |Y|: the driver (d 4) passes the hatch slot's edge; clear of the other side's
// (the flange: beside the front end of the block, no further out than a driver leaning ST_TMAX reaches through the slot)
ST_FW  = 2;                                                      // flange: its upright's thickness, against the post
ST_FE  = 2.8;                                                    // ... half size round the screw
ST_TMAX = 36;
ST_XE  = ST_UP ? FS_CX : ST_FL ? FS_X0 - ST_FW - 2.2 : ST_LONG ? FS_X0 - ST_ER - 1 : FS_X0 + 1;
function st_y_loc(Y) = (Y - FS_O[1] - ST_XE*FS_EX[1])/FS_EY[1];
ST_HY  = hatch_w/2 - 2.3;                                        // the driver's axis at the slot's edge, |Y|
ST_YE  = ST_UP ? ST_PYB - ST_ER - 0.5 : ST_FL ? min(ST_PYB + ST_FE + 0.1, st_y_loc(ST_HY + 22*tan(ST_TMAX))) : st_y_loc(ST_EY);
// (a flange that reaches further inboard, where the driver could not get at it otherwise: the body and its recess go on to there - the print stands on both)
ST_PY = [ST_FL ? min(ST_PYB, ST_YE - ST_FE) : ST_PYB, -FS_TB[2] - FS_TB[1]];
// the cradle's section in the cavity where it leaves the bay (long block), or at its inboard end (short: its front part - from there it goes forward, out of the bay)
FS_IN_FIT = FS_NARROW ? 99 : FS ? min([for (e = concat([for (x = ST_LONG ? [ST_PX[0], FS_CX, ST_PX[1] - ST_BV] : [ST_PX[0], FS_CX]) [x, 0]], ST_LONG ? [[ST_PX[1], ST_BV]] : []), k = [0, 1])
  fs_clr([e[0], ST_LONG ? FS_BY0 + 0.5 : ST_PY[0], (ST_LONG && FS_PSD == (k ? 1 : -1) ? FS_PSD*(FS_T + servo_clear - 0.3)/2 : ST_PZ[k]) + (k ? -1 : 1)*e[1]])]) : 0;                   // (its aft edges are bevelled)
ST_FY = ST_LONG ? FS_BY0 - 0.2 : -FS_W - 0.3;                      // the foot reaches under the block to here
ST_YB = -FS_W - 0.3 - (ST_LONG ? 0 : ST_PYB - ST_PY[0]);            // the block's face behind the case
ST_LX = (FS_CX < 0 ? 1 : -1);                                     // the lead leaves the case at the shaft's end
ST_LC = [3.4, 4, 7];                                              // its channel: depth off the case's end, below the top (to z = 6.1 - 4 - ...), length over the case's bottom
ST_POST = (ST_PX[1] - ST_PX[0] - FS_LC)/2;                        // post thickness
ST_PWALL = min(FS_TB[3]/2 - FS_LC/2, (ST_PX[1] - ST_PX[0])/2 - FS_TB[3]/2) - fservo_tab_screw[0]/2;   // wall beside the pilot holes
ST_PLEN = ST_PY[1] + FS_W - ST_LC[2];                             // length of the full post behind the tabs, at the lead's end
function fs_ceil_z(x, y) = let(f = function(z) let(p = fs2a([x, y, z])) z + (cav_ceil(p[0], p[1]) - p[2])/FS_EZ[2]) f(f(0));
function st_wall(X, y) = ST_UP ? cav_ceil(X, abs(y)) : cav_floor(X, abs(y));
function st_z(x, y) = ST_UP ? fs_ceil_z(x, y) - 0.2 : fs_floor_z(x, y) + 0.2;             // the foot's face (local z): 0.2 mm off the wall
ST_PT = !ST_ON ? [0, 0, 0] : let(p = fs2a([ST_XE, ST_YE, 0])) [p[0], p[1], st_wall(p[0], p[1])];
ST_TILT = !ST_FL ? 0 : max(0, atan((ST_PT[1] - ST_HY)/(b_up(ST_PT[0], hatch_w/2) - ST_PT[2])));      // the screw's lean toward the centre line (deg)
// fit: the ear's corners and its screw's head in the cavity; the foot clear of the joiner's base; the ear within the hatch slot
function st_ear_fit() = min([for (dx = [-1, 1], dy = [-1, 1]) let(x = ST_XE + dx*ST_ER, y = ST_YE + dy*ST_ER, s = ST_UP ? -1 : 1)
                              min(fs_clr([x, y, st_z(x, y) + s*(ST_T + 2)]), fs_clr([x, y, st_z(x, y) - s*0.15]))]);
function st_joiner_gap() = ST_UP || !JB_FLOOR ? 99 : fs2a([ST_XE, ST_YE, 0])[0] - (ST_FL ? ST_FE : ST_ER) - JB_X[1];
function st_reach() = ST_UP ? 0 : ST_FL ? HT_X1 - ST_PT[0] - 2 : min(HT_X1 - ST_PT[0], hatch_w/2 - ST_PT[1]) - 2;            // (room for the driver, d 4)
module st_body() difference() {
  // (the aft end's long edges bevelled: pulled inboard past the centre line it moves over the floor's rise toward the tail)
  translate([0, ST_PY[1], 0]) rotate([90, 0, 0]) linear_extrude(height = ST_PY[1] - ST_PY[0]) let(c = ST_BV)
    polygon([[ST_PX[0], ST_PZ[0]], [ST_PX[1] - c, ST_PZ[0]], [ST_PX[1], ST_PZ[0] + c], [ST_PX[1], ST_PZ[1] - c], [ST_PX[1] - c, ST_PZ[1]], [ST_PX[0], ST_PZ[1]]]);
  scale([1, 1, FS_PSD]) {                                                                                       // (z > 0: the plate's side)
    translate([-100, ST_PO, (FS_T + servo_clear)/2]) cube([200, 100, 50]);                                         // (no plate at the tabs)
    if (ST_LONG) translate([-100, -200, (FS_T + servo_clear)/2 - 0.15]) cube([200, 200 + ST_YB - 2, 50]);           // (nor at a long block's inboard end, in the cavity)
    translate([FS_CX - FS_LC/2, ST_YB, -50]) cube([FS_LC, 100, 50 + (FS_T + servo_clear)/2]);                       // the recess for the case
    translate([ST_LX > 0 ? FS_CX + FS_LC/2 - 0.5 : FS_CX - FS_LC/2 - ST_LC[0], ST_PY[0] - 1, -50]) cube([ST_LC[0] + 0.5, ST_LC[2] - FS_W - ST_PY[0] + 1, 50 - FS_T/2 + ST_LC[1] + 4]);   // the lead
  }
  for (sg = [-1, 1]) translate([FS_CX + sg*FS_TB[3]/2, ST_PY[1] + 1, 0]) rotate([90, 0, 0]) cylinder(d = fservo_tab_screw[0], h = fservo_tab_screw[1] + 1, $fn = 16);
}
ST_Y0  = min(ST_PY[0], ST_YE - ST_FE);                             // the inboard end: the flange is cut off flat there (the print stands on it)
module st_cradle_local() if (ST_FL) {
  st_body();
  intersection() { multmatrix(minv(M_FS)) st_flange_ac(); translate([-500, ST_Y0, -500]) cube(1000); }
} else difference() {
  union() {
    st_body();
    let(xa = ST_XE - ST_ER, xb = ST_UP ? ST_XE + ST_ER : ST_PX[0] + 14, ya = ST_YE, yb = ST_FY,
        in = ST_UP ? min(ST_PZ[1], FS_T/2) - 2 : max(ST_PZ[0], -FS_T/2) + 2)                                                                // (the foot reaches 2 mm into the body)
      intersection() {
        height_slab(xa, xb, ya - ST_ER, yb, 12, 6, function(x, y) ST_UP ? max(in + 0.01, st_z(x, y)) : max(in, st_z(x, y) + ST_T),
                    function(x, y) ST_UP ? min(in, st_z(x, y) - ST_T) : min(in - 0.01, st_z(x, y)));
        translate([0, 0, -50]) linear_extrude(height = 100) hull() {
          translate([ST_XE, ya]) circle(r = ST_ER, $fn = 32);
          let(x0 = ST_UP ? xa : ST_PX[0]) translate([x0, ST_PY[0]]) square([xb - x0, yb - ST_PY[0]]);
        }
      }
    if (!ST_UP && ST_LONG) translate([ST_PX[0], FS_BY0 - 1.5, ST_PZ[0]]) cube([14, 3, 3.3]);
  }
  translate([ST_XE, ST_YE, -50]) cylinder(d = servo_cradle_screw[1], h = 100, $fn = 16);
  // room for the screw's head and the driver
  let(zz = st_z(ST_XE, ST_YE)) translate([ST_XE, ST_YE, ST_UP ? zz - ST_T - 60 : zz + ST_T + 0.3]) cylinder(r = 2.3, h = 60 - 0.3, $fn = 24);
}
// The flange (right side, aircraft frame): a plate ST_T thick on the cavity floor round the screw, and an upright against the forward post
module st_lean(p) translate(p) rotate([ST_TILT, 0, 0]) translate(-p) children();
module st_flange_plan(up) {
  y0 = ST_YE - ST_FE; y1 = min(ST_PY[1] - 4, max(ST_YE + 7, ST_PY[0] + 9));
  module upright() polygon([for (q = [[FS_X0 - ST_FW, y0], [FS_X0 + 1.2, y0], [FS_X0 + 1.2, y1], [FS_X0 - ST_FW, y1]]) let(P = fs2a([q[0], q[1], 0])) [P[0], P[1]]]);
  if (up) upright(); else hull() { translate([ST_PT[0], ST_PT[1]]) circle(r = ST_FE, $fn = 32); upright(); }
}
module st_flange_ac() difference() {
  union() for (up = [false, true]) intersection() {
    let(p = ST_PT, zt = fs2a([FS_X0, ST_YE, ST_PZ[0]])[2] + 6) height_slab(p[0] - 5, p[0] + 9, p[1] - 6, p[1] + 14, 8, 10,
      function(x, y) up ? max(zt, cav_floor(x, y) + 0.2 + ST_T) : cav_floor(x, y) + 0.2 + ST_T, function(x, y) cav_floor(x, y) + 0.2);
    translate([0, 0, -500]) linear_extrude(height = 1000) st_flange_plan(up);
  }
  st_lean(ST_PT) translate([ST_PT[0], ST_PT[1], ST_PT[2] - 20]) cylinder(d = servo_cradle_screw[1], h = 40, $fn = 16);
  st_lean(ST_PT) translate([ST_PT[0], ST_PT[1], ST_PT[2] + 0.2 + ST_T + 0.2]) cylinder(r = 2.1, h = 40, $fn = 24);                   // the screw's head, the driver
}
// The way in: the second servo in its cradle goes in under the hatch, aft beside the first, and outboard into its bay. Taken out: f mm
// further forward its outboard corners - tabs, case top, dome - must be clear of the pod, FS_WAY[k][1] mm inboard along the axis; the two
// blocks and the flanges must not have met there (FS_ROOM: the least gap on the way; their faces open forward as the axes are swept). 0.35 mm of touching
// allowed: rounded corners, and it can be moved up or down by 2 mm.
FS_OUT = [for (x = [FS_X0, FS_X1], z = [-1, 1]) [x, -FS_TB[2], z*FS_T/2], for (x = [-1, 1], z = [-1, 1]) [FS_CX + x*FSV_SIZE[0]/2, 0, z*FS_T/2],
          for (y = [ST_PY[0], ST_PO], z = ST_PZ) [ST_PX[0], y, z], for (z = ST_PZ) [ST_PX[1], ST_PO, z],
          for (a = [0:45:315]) [servo_dome[0]/2*cos(a), servo_dome[1], servo_dome[0]/2*sin(a)]];
function fs_free(p, f, up) = min([for (q = FS_OUT) let(P = fs2a(q - [0, p, 0]) + [-f, 0, up])
  min(cav_ceil(P[0], abs(P[1])) - P[2], P[2] - cav_floor(P[0], abs(P[1])), cav_a(P[0]) - abs(P[1]))]) >= -0.35;
function fs_pull(f, p) = p >= 45 || max([for (u = [0, 1, -1, 2, -2]) fs_free(p, f, u) ? 1 : 0]) > 0 ? p : fs_pull(f, p + 0.5);
function fs_way(f = 2, p = 8) = f > 26 ? [] : let(q = fs_pull(f, p)) concat([[f, q]], fs_way(f + 3, q));
FS_WAY = ST_FL ? fs_way() : [];
FS_ROOM = !ST_FL ? 99 : let(y = fs2a([ST_PX[1], ST_PY[0], 0])[1]) min([for (w = FS_WAY) 2*(ST_PT[1] - ST_FE) - w[1]*FS_EY[1], for (w = FS_WAY) 2*y - w[1]*FS_EY[1] + (w[0] + w[1]*FS_EY[0])*abs(FS_EX[1]/FS_EX[0])]);
// and the bevelled aft edges between the cavity's floor and ceiling where the bays do not reach in to the centre line (FS_BY0): the clearance, < 0: they touch
FS_SCR = !ST_FL ? 99 : min([99, for (p = [0:1:FS_WAY[0][1]], y = [ST_PY[0], ST_YB], e = [[0, ST_BV], [ST_BV, 0]], sg = [-1, 1]) if (fs2a([0, y - p, 0])[1] > 0 && y - p < FS_BY0)
  let(P = fs2a([ST_PX[1] - e[0], y - p, sg*(ST_PZ[1] - e[1])])) sg > 0 ? cav_ceil(P[0], P[1]) - P[2] : P[2] - cav_floor(P[0], P[1])]);
// in place (aircraft): sg = 1 right, -1 left (mirrored)
module st_cradle_ac(sg = 1) if (ST_ON) mirror([0, sg < 0 ? 1 : 0, 0]) multmatrix(M_FS) st_cradle_local();
// print: with a flange standing on the inboard end, the recess open to the top (no support); else flat on the side away from the ear (support under
// it, and under the plate where that is up)
module st_cradle_print(sg = 1) mirror([sg < 0 ? 1 : 0, 0, 0])
  if (ST_FL) translate([0, 0, -ST_Y0]) rotate([90, 0, 0]) st_cradle_local();
  else translate([0, 0, ST_UP ? -ST_PZ[0] : ST_PZ[1]]) rotate([ST_UP ? 0 : 180, 0, 0]) st_cradle_local();
// the sockets in the cavity wall (aircraft, both sides) and their slit-free zone
function st_half(d, r) = abs(d) <= r/sqrt(2) ? sqrt(r*r - d*d) : max(0, r*sqrt(2) - abs(d));
module st_foot(p, r) translate([0, 0, -200]) linear_extrude(height = 400)
  polygon([for (k = [0:24]) let(d = r*sqrt(2)*(k/12 - 1)) [p[0] + d, p[1] + st_half(d, r)], for (k = [24:-1:0]) let(d = r*sqrt(2)*(k/12 - 1)) [p[0] + d, p[1] - st_half(d, r)]]);
module st_cut(p, r, d0, d1) let(a = 2*r + 1 + (ST_TILT > 0 ? 5 : 0)) intersection() {
  st_lean(p) st_foot(p, r);
  height_slab(p[0] - a, p[0] + a, p[1] - a, p[1] + a, 6, 6, function(x, y) st_wall(x, y) + (ST_UP ? d0 : d1), function(x, y) st_wall(x, y) - (ST_UP ? d1 : d0));
}
module st_sockets() if (ST_ON) both_sides() let(p = ST_PT) {
  st_cut(p, ST_RP, ST_SD, 1);
  for (r = ST_RR) difference() { st_cut(p, r + slit_w/2, ST_SD + 0.3, 1); st_cut(p, r - slit_w/2, ST_SD + 1.3, 2); }
}
// (in the ceiling: only there, not down to the steep floor beside the slot, where it would cut a rib off over its whole height)
module st_zones() if (ST_ON) both_sides() intersection() {
  st_lean(ST_PT) st_foot(ST_PT, ST_RB + 1.5);
  if (ST_UP) translate([-500, -500, ST_PT[2] - 10]) cube([1000, 1000, 500]);
  else if (ST_FL) translate([-500, -500, ST_PT[2] - 500]) cube([1000, 1000, 508]);        // (the floor only, not the hatch slot's edge)
  else cube(2000, center = true);
}
// drop bay: the servos and their cradles beside the slot (the payload falls between them). Plan gap of a point [X, |Y|] to the
// slot through the floor, the least of the bay's inboard mouth and the cradle's end
function fs_slot_gap(p) = p[0] < DR_X0 ? DR_X0 - p[0] : p[0] > DR_X1 ? p[0] - DR_X1 : abs(p[1]) - dr_wi(p[0]);
FS_SLOT = !(FS && DR_ON) ? 99 : min([for (u = [0:0.1:1], y = [ST_PY[0], ST_PY[1]]) fs_slot_gap(fs2a([lerp(ST_PX[0], ST_PX[1], u), y, 0]))]);
module fs_slot_report() if (FS && DR_ON)
  echo(str("fuselage servos beside the drop bay: servo_cradles ", FS_SLOT, " mm clear of the slot (the payload falls between them)",
           FS_SLOT >= 1 ? " -> OK" : " -> DOES NOT FIT: OVERLAPS THE SLOT",
           "; reach the servos through the open door, without the payload"));
module st_report() if (ST_ON) {
  echo(str("servo_cradle (2, PLA): the servo keeps its mounting tabs and lies in the cradle's recess (plate 1.2 mm) and is screwed into it with its own two screws (pilot holes ", fservo_tab_screw[0], " x ", fservo_tab_screw[1],
           " mm in the ", ST_POST, " mm posts, ", ST_PWALL, " mm of wall beside them, ", ST_PLEN, " mm of post behind the tabs); the cradle fills the pod's bay (0.15 mm clearance) and is ",
           ST_FL ? str("screwed to the cavity floor by its flange (from above, through the hatch, the driver leaning ", ST_TILT, " deg) with 1") :
           ST_UP ? "screwed to the cavity's ceiling (from below, through the open door) with 1" : "screwed to the cavity floor (from above, through the hatch) with 1",
           " M2 x ", ST_L, " self-tapping screw", " at X ", ST_PT[0], ", |Y| ", ST_PT[1],
           " (clearance ", servo_cradle_screw[1], " mm, pilot ", servo_cradle_screw[0], " mm, ", ST_SD, " mm deep, 2 reinforcing ring slits); ", ST_FL ? "flange " : "ear ", ST_T, " mm, its clearance in the cavity ", st_ear_fit(), " mm",
           ST_UP ? "" : str(", ", st_reach(), " mm of room beside the driver in the hatch slot, ", st_joiner_gap(), " mm behind joiner_base"), " -> ",
           ok(st_ear_fit() >= 0 && ST_SD >= 2 && ST_PWALL >= 1 && ST_PLEN >= fservo_tab_screw[1] && st_reach() >= 0 && st_joiner_gap() >= 0.5, "TIGHT")));
  if (ST_FL) echo(str("fitting the second fuselage servo: in its cradle it passes the first ", FS_WAY[len(FS_WAY) - 1][1], " mm inboard of its seat, the cradles and flanges at least ", FS_ROOM, " mm apart on the way", FS_SCR < 99 ? str(", ", FS_SCR, " mm off the cavity's floor and ceiling") : "", " -> ",
           FS_ROOM < 1 ? "DOES NOT FIT: widen the fuselage (body_width)" : ok(FS_SCR >= -0.35)));
}
