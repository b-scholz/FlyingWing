// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Payload release (drop_bay and drop_release): one servo unlocks the drop door and lets the payload go
// =====================================================================
//  Uses: dropbay (DR_*, dr_wi, dr_floor), payload (PL_*, pl_r), joiners (JB_*, jp_y0), fuselage (cav_*), layout (servo parameters).
//
//  release_mount (PLA) hangs under joiner_base (4 M2 screws from below) and holds
//    * the release servo, upright ahead of the payload's shoulder, screwed on by its mounting tabs,
//    * two saddles that bear on the bottle's top, a strap round the bottle pulls it up against them: it cannot swing,
//    * two lugs on the right with a slot between them for the ring on the strap's free end; its other end hangs on a screw through the
//      same two lugs on the left.
//  One spring-steel wire runs from the servo's horn along X through the lugs, through the strap's ring between them, and on into the
//  hole in drop_latch, a post (PLA) glued onto drop_door's plug that stands up beside the bottle. The servo pulls the wire
//  forward: first it leaves the post - the door is only held by its magnets -, then the ring: the bottle drops, pushes the door open and is
//  gone. Three servo positions:
//    LOCKED    through the ring and the post: the door cannot open in flight, the magnets need not hold it
//    LOADING   the wire's tip inside the aft lug: the strap holds the bottle, the door can be opened and closed
//    RELEASED  the tip inside the forward lug
//  Loading: LOADING, door open; bottle in, ring into the slot (RELEASED and back to LOADING), strap tight, door shut, LOCKED.
// =====================================================================
RL_ON = drop_bay && drop_release && payload[0] > 0;
RL_T  = 2.4;                                                 // plate thickness
RL_ZP = JB_Z0 - RL_T;                                        // the plate's underside
RL_H  = release_servo[1]; RL_L = release_servo[0]; RL_W = release_servo[2];
RL_ZS = RL_ZP - release_servo[4] - 3.1;                      // the servo's case top (horn plate + its screw's head under the plate)
RL_ZW = RL_ZS + release_servo[4] - release_wire/2 - 0.3;     // the wire: under the horn's plate, bent up into its hole
RL_X  = payload[1];                                          // the ring: at the payload's centre of mass
// along X, aft of the ring's slot: lug, 1 mm gap, latch post; the wire's tip 2.5 mm beyond it
RL_SL = 4;  RL_LA = 8;  RL_LB = 4;  RL_PT = 4;
RL_XB = RL_X + RL_SL/2 + RL_LB;                              // the aft lug's aft face
RL_XP = RL_XB + 1;                                           // the post's front face
RL_TIP = RL_XP + RL_PT + 2.5;                                // locked
RL_STROKE = 2*release_arm[0]*sin(release_arm[1]);
RL_TIP1 = RL_TIP - RL_STROKE;                                // released
RL_TIPL = RL_XB - RL_LB/2;                                   // loading
// across: the post between the bottle and the slot's edge
RL_YO = RL_ON ? min([for (k = [0:4]) dr_wi(RL_XP + 14*k/4)]) - drop_clear - 0.5 : 0;
RL_YI = PL_D/2 + 0.5;
RL_YW = RL_YO - 1.3 - release_wire/2 - 0.4;                  // the wire
RL_YL = RL_YW + 3.4;                                         // the lugs' outer faces
RL_ZL = RL_ZW - release_wire/2 - 2.6;                        // the lugs' lower faces
// the servo: shaft up, its horn towards the wire (mean of its arc on the wire's line); case aft of or ahead of the shaft: as far aft as the
// bottle's shoulder allows
RL_YS = RL_YW - release_arm[0]*(1 + cos(release_arm[1]))/2;
RL_YB = RL_YS - RL_W/2 - 0.3;                                // the case's inboard face
RL_ZB = RL_ZS - RL_H;                                        // the case's bottom
function rl_servo_gap(xc) = min([for (k = [0:12]) let(X = xc - RL_L/2 + RL_L*k/12, r = pl_r(X)) r <= 0 ? 99 : norm([max(0, RL_YB), min(0, PL_ZC - RL_ZB)]) - r]);
RL_XC = !RL_ON ? 0 : let(c = [for (x = [floor(RL_X - RL_SL/2 - RL_LA - fservo_tabs[0]/2 - 6):-1:ceil(JB_X[0] + 6)]) if (rl_servo_gap(x) >= 1.5) x]) len(c) ? c[0] : JB_X[0] + 6;
RL_XS = RL_XC + release_servo[3];                            // the shaft
RL_WIRE = [RL_XS + release_arm[0]*sin(release_arm[1]), RL_TIP];   // the wire's ends, locked
RL_RY = RL_YB - 1.5;                                         // the two ribs (3 mm), the right one is the servo's back wall
RL_PX = [RL_X - 30, RL_X + 30];                              // saddles
RL_XR = [RL_XC - fservo_tabs[0]/2 - 0.5, RL_PX[1] + 2];      // the plate
RL_ZR = max(RL_ZP - 8, PL_ZC + sqrt(max(0, pow(PL_D/2, 2) - pow(RL_RY + 1.5, 2))) + 1);                  // the ribs' lower edge
RL_ZT = RL_ZS - fservo_tabs[2];                              // the tabs' upper face: they are screwed from below against two 8 mm ledges
RL_LT = RL_ZW - release_wire/2 - 1.2;                        // the ledges' top, under the wire and the horn
// screws into joiner_base from below: between the ribs, 4 mm inside its ends
RL_SX = [max(RL_XR[0], JB_X[0]) + 5, min(RL_X - RL_SL/2 - RL_LA - 4, JB_X[1] - 4)];
RL_SY = max(3, RL_RY - 6);
RL_SP = [for (x = RL_SX, sg = [-1, 1]) [x, sg*RL_SY]];
RL_PD = joiner_base_t - 0.8;                                 // pilot depth in the base
module rl_pilots() if (RL_ON) for (q = RL_SP) translate([q[0], q[1], JB_Z0 - 1]) cylinder(d = joiner_screw[0], h = RL_PD + 1, $fn = 16);
module rl_box(x, y, z) translate([x[0], y[0], z[0]]) cube([x[1] - x[0], y[1] - y[0], z[1] - z[0]]);
module release_mount_ac() if (RL_ON) difference() {
  union() {
    rl_box(RL_XR, [-RL_RY - 1.5, RL_RY + 1.5], [RL_ZP, JB_Z0]);
    for (sg = [-1, 1]) rl_box(RL_XR, [sg*RL_RY - 1.5, sg*RL_RY + 1.5], [RL_ZR, RL_ZP + 0.01]);
    // lugs: two webs right across, the plate over the slot between them
    rl_box([RL_X - RL_SL/2 - RL_LA, RL_XB], [-RL_YL, RL_YL], [RL_ZP, JB_Z0]);
    rl_box([RL_X - RL_SL/2 - RL_LA, RL_X - RL_SL/2], [-RL_YL, RL_YL], [RL_ZL, RL_ZP + 0.01]);
    rl_box([RL_X + RL_SL/2, RL_XB], [-RL_YL, RL_YL], [RL_ZL, RL_ZP + 0.01]);
    // saddles
    for (x = RL_PX) rl_box([x - 2, x + 2], [-RL_RY - 1.5, RL_RY + 1.5], [PL_ZC, RL_ZP + 0.01]);
    // the servo's back wall and the two ledges over its tabs
    rl_box([RL_XC - fservo_tabs[0]/2, RL_XC + fservo_tabs[0]/2], [RL_RY - 1.5, RL_RY + 1.5], [RL_ZT, RL_ZP + 0.01]);
    for (sg = [-1, 1]) let(a = RL_XC + sg*(RL_L/2 + 0.2), b = RL_XC + sg*fservo_tabs[0]/2) rl_box([min(a, b), max(a, b)], [RL_RY - 1.5, RL_YS + RL_W/2], [RL_ZT, RL_LT]);
  }
  translate([0, 0, PL_ZC]) rotate([0, 90, 0]) translate([0, 0, RL_PX[0] - 10]) cylinder(d = PL_D + 0.6, h = RL_PX[1] - RL_PX[0] + 20, $fn = 96);
  // windows in the plate between the ribs
  let(w = RL_RY - 1.5 - 2.5) {
    let(a = RL_SX[0] + 6, b = RL_PX[0] - 6) if (b - a > 6) rl_box([a, b], [-w, w], [RL_ZP - 1, JB_Z0 + 1]);
    let(a = RL_XB + 4, b = RL_PX[1] - 6) if (b - a > 6) rl_box([a, b], [-w, w], [RL_ZP - 1, JB_Z0 + 1]);
  }
  // the wire (right), the strap's fixed end: an M2 x 16 screw from the front, into the aft lug (left)
  translate([RL_X - 50, RL_YW, RL_ZW]) rotate([0, 90, 0]) cylinder(d = release_wire + 0.4, h = 100, $fn = 24);
  translate([RL_X - 50, -RL_YW, RL_ZW]) rotate([0, 90, 0]) cylinder(d = joiner_screw[1], h = 50 + RL_SL/2, $fn = 16);
  translate([RL_X, -RL_YW, RL_ZW]) rotate([0, 90, 0]) cylinder(d = joiner_screw[0], h = 50, $fn = 16);
  for (q = RL_SP) translate([q[0], q[1], RL_ZP - 1]) cylinder(d = joiner_screw[1], h = RL_T + 2, $fn = 16);
  for (sg = [-1, 1]) translate([RL_XC + sg*fservo_tabs[3]/2, RL_YS, RL_ZT - 1]) cylinder(d = fservo_tab_screw[0], h = 60, $fn = 16);
}
// the post on the door: a foot on the plug's top (kept off the bottle), the shaft beside the bottle, behind the strap, the head with the
// wire's hole (0.8 mm larger: the door's play in the slot)
RL_FX = [RL_XP, RL_XP + 26];
module drop_latch_ac() if (RL_ON) difference() {
  union() {
    intersection() {
      height_slab(RL_FX[0], RL_FX[1], RL_YI - 7, RL_YO, 4, 8, function(x, y) dr_floor(x, y) + drop_clear + 2.6, function(x, y) dr_floor(x, y) + drop_clear + 0.15);
      rl_box(RL_FX, [0, RL_YO], [-500, 500]);
    }
    rl_box([RL_XP + 2, RL_XP + 14], [RL_YI, RL_YO], [dr_floor(RL_XP, RL_YI) + 1.5, RL_ZL]);
    rl_box([RL_XP, RL_XP + RL_PT], [RL_YW - release_wire/2 - 1.8, RL_YO], [RL_ZL, RL_ZW + release_wire/2 + 2]);
    // (from the head's front edge into the shaft)
    hull() { rl_box([RL_XP, RL_XP + 14], [RL_YI, RL_YO], [RL_ZL - 1, RL_ZL]); rl_box([RL_XP + 2, RL_XP + 14], [RL_YI, RL_YO], [RL_ZL - 5, RL_ZL - 4]); }
    hull() { rl_box([RL_XP, RL_XP + 14], [RL_YI, RL_YO], [RL_ZL - 1, RL_ZL]); rl_box([RL_XP, RL_XP + RL_PT], [RL_YI, RL_YO], [RL_ZW, RL_ZW + 1]); }
  }
  // (the foot under the bottle)
  translate([0, 0, PL_ZC]) rotate([0, 90, 0]) cylinder(d = PL_D + 1, h = 1000, $fn = 96);
  translate([RL_XP - 10, RL_YW, RL_ZW]) rotate([0, 90, 0]) cylinder(d = release_wire + 0.8, h = 40, $fn = 24);
}
// print: the mount on its plate's top, the latch on its flat outboard face
module release_mount_print() translate([0, 0, JB_Z0]) rotate([180, 0, 0]) release_mount_ac();
module drop_latch_print() translate([0, 0, RL_YO]) rotate([-90, 0, 0]) drop_latch_ac();
// models: servo, wire, strap (assembly)
module release_model(pos = 0) if (RL_ON) let(a = release_arm[1] - pos*2*release_arm[1], xh = RL_XS + release_arm[0]*sin(a), yh = RL_YS + release_arm[0]*cos(a)) {
  color("DimGray") {
    rl_box([RL_XC - RL_L/2, RL_XC + RL_L/2], [RL_YS - RL_W/2, RL_YS + RL_W/2], [RL_ZB, RL_ZS]);
    rl_box([RL_XC - fservo_tabs[0]/2, RL_XC + fservo_tabs[0]/2], [RL_YS - RL_W/2, RL_YS + RL_W/2], [RL_ZT - fservo_tabs[1], RL_ZT]);
    translate([RL_XS, RL_YS, RL_ZS]) cylinder(d = servo_dome[0], h = servo_dome[1], $fn = 32);
  }
  color("White") {
    translate([RL_XS, RL_YS, RL_ZS + servo_dome[1]]) cylinder(d = 7, h = release_servo[4] + 1.6 - servo_dome[1], $fn = 24);
    hull() { translate([RL_XS, RL_YS, RL_ZS + release_servo[4]]) cylinder(d = 6, h = 1.6, $fn = 24); translate([xh, yh, RL_ZS + release_servo[4]]) cylinder(d = 4, h = 1.6, $fn = 24); }
  }
  color("Red") cyl_between([xh, yh, RL_ZW], [RL_TIP - pos*RL_STROKE, RL_YW, RL_ZW], release_wire, $fn = 12);
  color("DarkGreen", 0.8) translate([RL_X, 0, 0]) for (sg = [-1, 1]) {
    translate([-6, 0, PL_ZC]) rotate([0, 90, 0]) difference() { cylinder(d = PL_D + 1.6, h = 12, $fn = 96); translate([0, 0, -1]) cylinder(d = PL_D + 0.2, h = 14, $fn = 96); translate([-200, -100, -1]) cube([200, 200, 14]); }
    rl_box([-0.8, 0.8], [sg*RL_YW - 1, sg*RL_YW + 1], [PL_ZC, RL_ZW]);
  }
}
// ---- masses (g): the mount and the latch (PLA, ~85 % solid), servo, wire, strap and screws
RL_MM = !RL_ON ? 0 : let(ln = RL_XR[1] - RL_XR[0], w = 2*RL_RY + 3)
  1.24*0.85*(ln*w*RL_T*0.6 + 2*ln*3*(RL_ZP - RL_ZR) + (RL_LA + RL_LB)*2*RL_YL*(RL_ZP - RL_ZL) + (RL_LA + RL_LB + RL_SL)*2*(RL_YL - RL_RY)*RL_T
    + 2*4*w*max(0, RL_ZR - PL_ZC - PL_D/2 + 3) + fservo_tabs[0]*3*(RL_ZR - RL_ZT) + 2*(fservo_tabs[0] - RL_L)/2*RL_W*(RL_LT - RL_ZT))/1000;
RL_ML = !RL_ON ? 0 : 1.24*0.95*(12*(RL_YO - RL_YI)*(RL_ZW - dr_floor(RL_XP, RL_YI)) + (RL_FX[1] - RL_FX[0])*6*2.5 + 80)/1000;
RL_EST = !RL_ON ? [0, payload[1]] : let(ms = [[RL_MM, (RL_XR[0] + RL_XR[1])/2], [RL_ML, RL_XP + 8], [release_servo[5], RL_XC], [6, RL_X]], m = sumv([for (q = ms) q[0]]))
  [m, sumv([for (q = ms) q[0]*q[1]])/m];
// ---- checks. Forces at n g (the strap's two ends share the payload's weight): wire friction (ring on steel 0.2, wire in the lugs 0.3)
// against the servo's pull at the arc's ends; stresses in the webs (cantilever from the rib to the wire) and in the wire over the slot
RL_F1  = payload[0]*9.81/1000/2;                               // N per strap end at 1 g
RL_NMAX = release_torque*1000/release_arm[0]/(0.5*max(1e-6, RL_F1));
RL_SIG = !RL_ON ? 0 : release_load*RL_F1*(RL_YW - RL_RY - 1.5)/((RL_LA + RL_LB)*pow(JB_Z0 - RL_ZL, 2)/6);
RL_SIGW = release_load*RL_F1*(RL_SL + 2)/4/(PI*pow(release_wire, 3)/32);
RL_FIT = !RL_ON ? [] : [
  ["servo to the bottle", rl_servo_gap(RL_XC), 1],
  ["servo's case to the cavity", min([for (x = [-1, 1]) let(X = RL_XC + x*RL_L/2, y = RL_YS + RL_W/2) min(RL_ZB - cav_floor(X, y), cav_a(X) - y)]), 1],
  ["bottle under the ribs and lugs", min(RL_ZR - PL_ZC - sqrt(max(0, pow(PL_D/2, 2) - pow(RL_RY + 1.5, 2))), norm([RL_RY + 1.5, RL_ZL - PL_ZC]) - PL_D/2), 0.8],
  ["lugs to the cavity", min([for (X = [RL_X - RL_SL/2 - RL_LA, RL_XB]) min(RL_ZL - cav_floor(X, RL_YL), cav_a(X) - RL_YL, cav_ceil(X, RL_YL) - JB_Z0)]), 1],
  ["lugs to the joiner's feet", JP_ON ? min(jp_y0(0), jp_y0(1)) - RL_YL : 99, 0.5],
  ["latch's thickness beside the bottle", RL_YO - RL_YI, 2],
  ["latch's foot ahead of the slot's end", DR_X1 - drop_clear - RL_FX[1], 3],
  ["servo behind the slot's front", RL_XR[0] - DR_X0, 2],
  ["stroke beyond the ring's slot", RL_X - RL_SL/2 - RL_TIP1, 1],
  ["wire left in the forward lug", RL_TIP1 - (RL_X - RL_SL/2 - RL_LA), 1],
  ["mount's screws apart on joiner_base", RL_SX[1] - RL_SX[0], 25]];
RL_OK = len([for (f = RL_FIT) if (f[1] < f[2]) f]) == 0;
module rl_report() if (drop_bay) {
  if (!RL_ON) echo("payload release: none (drop_release = false or no payload): fit your own release over the bay");
  else {
    echo(str("payload release (release_mount ", RL_MM, " g under joiner_base, 4 M2 screws; servo ", release_servo[5], " g at X ", RL_XC, ", shaft up; drop_latch ", RL_ML, " g on the door): one ",
             release_wire, " mm spring-steel wire along Y ", RL_YW, ", Z ", RL_ZW, " from the ", release_arm[0], " mm horn arm (X ", RL_WIRE[0], ") to X ", RL_WIRE[1], ", stroke ", RL_STROKE, " mm at +-", release_arm[1],
             " deg: LOCKED tip at X ", RL_TIP, "; LOADING X ", RL_TIPL, " (", asin((RL_TIPL - RL_TIP + RL_STROKE/2)/release_arm[0]), " deg from the arm's middle: the door is free, the strap still held); RELEASED X ", RL_TIP1,
             ". The door is unlocked after ", RL_TIP - RL_XP, " mm, the strap let go after ", RL_TIP - RL_X + RL_SL/2, " mm -> ", ok(RL_TIP - RL_XP < RL_TIP - RL_X - RL_SL/2 && RL_STROKE >= RL_TIP - RL_X + RL_SL/2, "TOO SHORT a stroke")));
    echo(str("payload release, fit (mm, least allowed): ", [for (f = RL_FIT) str(f[0], " ", round(f[1]*100)/100, " (", f[2], ")")], " -> ", ok(RL_OK)));
    echo(str("payload release, loads: strap end ", RL_F1, " N per g; at ", release_load, " g the mount's lugs ", RL_SIG, " MPa (PLA: 20 allowed), the wire ", RL_SIGW, " MPa (spring steel: 1000), ",
             release_load*2*RL_F1/4, " N per mount screw (", RL_PD, " mm in joiner_base: 60 allowed); the servo (", release_torque, " Nm, ASSUMED) pulls the wire out up to ", RL_NMAX, " g -> ",
             ok(RL_SIG <= 20 && RL_SIGW <= 1000 && release_load*2*RL_F1/4 <= 60 && RL_NMAX >= 2, "TOO WEAK")));
  }
}
