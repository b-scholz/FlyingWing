// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Fuselage servos in the cavity: fits, servo trays, report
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
function fs_mount_m() = !FS ? 0 : 1.24*0.35*((ST_PX[1] - ST_PX[0])*(ST_PY[1] - ST_PY[0])*(ST_PZ[1] - ST_PZ[0])
                             + (ST_SCR ? (ST_PX[1] - ST_EARS[0][0] + ST_ER)*(FS_BY0 - ST_EARS[0][1] + ST_ER)*4 : 0))/1000;   // tray (g, PLA ~35 % solid)
// both sides in the aircraft frame (ex: pull the servo and the tray apart, for the exploded view)
module fs_parts(ex = 0) if (FS) {
  both_sides() multmatrix(M_FS) translate([0, -ex*25, 0]) fs_servo_local();
  for (sg = [-1, 1]) translate([0, -sg*ex*40, -ex*15]) color("SeaGreen") st_tray_ac(sg);
}
module fs_report() { fs_report0(); st_report(); fs_slot_report(); }

// skin left round the bay (local: corners and edge midpoints of the case section + clearance, along the case) and round the
// dome's bore; the case's section at the bay's inboard start in the cavity (the servo slides out from there)
function fs_skin(q) = let(p = fs2a(q)) min(b_up(p[0], p[1]) - p[2], p[2] - b_lo(p[0], p[1]));
FS_BAY_SKIN = FS ? min([for (x = [FS_X0, FS_CX, FS_X1], y = [-FS_W, -FS_W/2, 0], z = [-FS_BH, FS_BH]) fs_skin([x, y, z])]) : 0;
FS_DOME_SKIN = FS ? min([for (a = [0:30:330], y = [0, servo_dome[1], (bw - 0.3 - FS_O[1])/FS_EY[1]]) fs_skin([FS_DR*cos(a), y, FS_DR*sin(a)])]) : 0;
FS_IN_FIT = FS ? min([for (x = [FS_X0, FS_CX, FS_X1], z = [-FS_BH, FS_BH]) fs_clr([x, FS_BY0 + 0.5, z])]) : 0;
// Bay: the case's section (servo_clear all round) swept along the axis from the cavity (FS_BY0: the servo goes in through
// the hatch and slides outboard along the axis) to the case top, its forward end a 45 deg gable (a void's roof in the nose-up
// print); grown by g it is the rib-free zone. The dome's bore on from the case top to the face is the root-face hole k = 2
// (lib/body.scad: rc_*), V-shaped and capped like the spar bores.
// Aft end (the void's floor): the axis is swept, so a flat end opens layer by layer from the root face inwards, 1/tan(sweep) mm per
// mm, the wall's line over the hollow between the skins. So the end is drawn out to a point aft and inboard, inside the cavity:
// the bay opens from the cavity outwards at 45 deg. fs_bt: how far (mm aft and inboard), the furthest that keeps the skin
// over the bay and ends in the cavity ahead of the cone's ledge; 0 (a flat end): there is none.
function fs_a2(v) = [v*FS_EX, v*FS_EY, v*FS_EZ];                             // aircraft direction -> local
function fs_bt_ok(w) = let(e = [FS_X1, 0, 0], d = w*fs_a2([1, -1, 0]), P = fs2a(e + d))
  P[0] <= tail_x - (ar_on(1) ? max(ledge_len, AR_L[1][0]) : ledge_len) - 3 && P[1] <= ar_cw(1, P[0], P[2]) - 1   // (ahead of the alignment rods' bosses)
  && min([for (t = [0.1:0.1:0.9], z = [-1, 1]) let(q = e + t*d + [0, 0, z*(1 - t)*FS_BH]) fs_clr(q) > 0 ? 99 : fs_skin(q)]) >= min(FS_PS, FS_BAY_SKIN) - 0.02;
function fs_bt() = let(w = [for (w = [4:FS_W]) if (fs_bt_ok(w)) w]) len(w) ? max(w) : 0;
module fs_bay_local(g = 0) hull() {
  translate([FS_X0 - g, FS_BY0, -FS_BH - g]) cube([FS_L + 2*g, -FS_BY0 + g, 2*(FS_BH + g)]);
  translate([FS_X0 - FS_BH - 2*g, FS_BY0, -0.01]) cube([0.01, -FS_BY0 + g, 0.02]);
  let(w = fs_bt()) if (w > 0) translate(fs_a2([1, -1, 0]*(w + g)) + [FS_X1 + g, 0, 0]) cube(0.02, center = true);
}
// (the bay is square to the swept axis: its forward end comes close to the root face, the void itself stops a skin short of it)
module fs_bay(g = 0) if (FS) both_sides() intersection() {
  multmatrix(M_FS) fs_bay_local(g);
  if (g == 0) translate([-1000, -bw, -500]) cube([2000, 2*bw - FS_PS, 1000]);
  else cube(4000, center = true);
}
module fs_report0() if (FS) {
  echo(str("fuselage servos (servo ", FSV_SIZE, ", ", FSV_MASS, " g, tabs cut off): lying in a bay of body_tail's pod, output shaft ON the hinge axis, case ",
           fservo_case_aft ? "aft" : "ahead", " of the shaft, case top at |Y| ", FS_O[1], " (X ", FS_O[0], ", Z ", FS_O[2], "), turned ", atan2(FS_EY[0], FS_EY[1]),
           " deg in plan to the swept axis; the stock horn on the spline, cut to the ", DR_NAME, "'s root profile and glued into its slot: 1:1, +-", elevon_throw,
           " deg. Gap between the servos ", fs_mid_gap(), " mm, to the joiner's rear sleeve ", fs_joiner_gap(), " mm; the case at the bay's inboard start (|Y| ",
           fs2a([0, FS_BY0, 0])[1], ") clears the cavity by ", FS_IN_FIT, " mm (it goes in through the hatch and slides outboard along the axis) -> ",
           ok(fs_mid_gap() >= 1 && fs_joiner_gap() >= 0.5 && FS_IN_FIT >= 0)));
  echo(str("servo pod (each side): the fuselage raised to +-", FS_PH, " mm about the hinge axis over the bay (case + ", servo_clear, " mm + a ", FS_PS,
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
//  Servo trays: PLA, screwed to body_tail's cavity floor (removable servos)
// ---------------------------------------------------------------------
//  The servo slides outboard along the axis into the pod's bay; the tray is a plug that follows it into the bay's
//  inboard part (the bay's section, 0.15 mm clearance; the gable ahead of the case stays free for the lead) and holds the
//  case against the end wall, with a foot on the floor under the bay's mouth. The two mouths face each other close to the
//  centre line, so both feet reach forward to one socket on the centre line ahead of the plugs, their ears stacked
//  (right: on the floor, left: on top of it): one screw through both. Fit the right tray first.
//  servo_tray_screw = [pilot d, clearance d, ear thickness]: an M2 self-tapping screw from above into a
//  blind socket in the cavity floor - a pilot hole into the ribbed floor with two reinforcing ring slits round it (their
//  double walls fuse into a solid ring the thread bites into, as at hatch_tail's screws), its footprint capped at 45 deg
//  along X (the floor prints standing nose up: a hole along Z is horizontal in the print).
//  Beside a drop bay there is no floor on the centre line: the tray is the plug alone, glued into the bay's mouth with a
//  few drops of hot glue (the servos stay removable).
ST_ON  = FS;
ST_SCR = ST_ON && !drop_bay;
ST_T   = servo_tray_screw[2];
ST_ER  = 3.5;                                                    // ear half size
// sockets: pilot depth (2 lines of skin left under it), ring slits, slit-free radius
ST_RP  = servo_tray_screw[0]/2;
ST_SD  = max(1.5, min(5, body_wall - 2*body_lw - 0.3));
ST_PI  = body_lw + 0.3;
ST_RR  = [for (k = [1:2]) ST_RP + k*ST_PI];
ST_RB  = ST_RP + 3*ST_PI + body_lw;
// the ear on the centre line, ahead of the plug (local x, y) and its floor point (aircraft)
ST_XE  = FS_X0 - ST_ER - 1;
ST_YE  = -(FS_O[1] + ST_XE*FS_EX[1])/FS_EY[1];
ST_EARS = ST_SCR ? [[ST_XE, ST_YE]] : [];
function st_pt(q) = let(p = fs2a([q[0], q[1], 0])) [p[0], p[1], cav_floor(p[0], abs(p[1]))];
ST_PTS = [for (q = ST_EARS) st_pt(q)];
function st_fz(x, y) = fs_floor_z(x, y) + 0.2;                 // tray underside (local z): 0.2 mm over the floor
// fit: the ear's corners in the cavity (floor up to the ears' top)
function st_ear_fit() = !ST_SCR ? 99 : min([for (q = ST_EARS, dx = [-1, 1], dy = [-1, 1]) let(x = q[0] + dx*ST_ER, y = q[1] + dy*ST_ER)
                              min(fs_clr([x, y, st_fz(x, y) + 2*ST_T + 0.1]), fs_clr([x, y, st_fz(x, y) + 0.05]))]);
// plug: the bay's section less 0.15 mm, from the case's inboard face to 2 mm inboard of the mouth (into the foot)
ST_PX = [FS_X0 + 0.15, FS_X1 - 0.15];
ST_PZ = [-FS_BH + 0.15, FS_BH - 0.15];
// (its inboard end kept 0.25 mm off the centre line: the two plugs' inboard corners would meet there)
ST_PY = [max(FS_BY0 - 2, (0.25 - FS_O[1] - max(ST_PX[0]*FS_EX[1], ST_PX[1]*FS_EX[1]) - max(ST_PZ[0]*FS_EZ[1], ST_PZ[1]*FS_EZ[1]))/FS_EY[1]), -FS_W - 0.05];
ST_FT = ST_PZ[0] + 2;                                             // foot top under the plug (local z): 2 mm into its bottom
module st_plug() multmatrix(M_FS) translate([ST_PX[0], ST_PY[0], ST_PZ[0]]) cube([ST_PX[1] - ST_PX[0], ST_PY[1] - ST_PY[0], ST_PZ[1] - ST_PZ[0]]);
// right (layer 0, its ear on the floor) / left (layer 1, its ear on top), both built on the right side
module st_tray_ft(layer) let(q = ST_EARS[0], e0 = function(x, y) st_fz(x, y) + layer*(ST_T + 0.1),
                             top = function(x, y) max(ST_FT, st_fz(x, y) + 2*ST_T + 0.1)) difference() {
  union() {
    st_plug();
    intersection() {                                                    // the foot, on its own side of the centre line: on the floor
      multmatrix(M_FS) union() {                                        // up to the mouth, then (in the bay) the plug's bottom
        height_slab(q[0] - ST_ER, ST_PX[1], q[1] - ST_ER, FS_BY0 - 0.2, 12, 6, top, function(x, y) st_fz(x, y));
        translate([ST_PX[0], FS_BY0 - 1.5, ST_PZ[0]]) cube([ST_PX[1] - ST_PX[0], ST_PY[0] - FS_BY0 + 3, ST_FT - ST_PZ[0]]);
      }
      translate([-500, 0.25, -500]) cube([1000, 1000, 1000]);
    }
    multmatrix(M_FS) intersection() {                                   // the ear
      height_slab(q[0] - ST_ER, q[0] + ST_ER, q[1] - ST_ER, q[1] + ST_ER, 4, 4, function(x, y) e0(x, y) + ST_T, e0);
      translate([q[0], q[1], -50]) cylinder(r = ST_ER, h = 100, $fn = 32);
    }
  }
  multmatrix(M_FS) {
    translate([q[0], q[1], -50]) cylinder(d = servo_tray_screw[1], h = 100, $fn = 16);
    if (layer == 1) intersection() {                                    // room for the right tray's ear under this one's
      translate([q[0], q[1], -50]) cylinder(r = ST_ER + 0.3, h = 100, $fn = 32);
      height_slab(q[0] - ST_ER - 1, q[0] + ST_ER + 1, q[1] - ST_ER - 1, q[1] + ST_ER + 1, 4, 4, function(x, y) st_fz(x, y) + ST_T + 0.1, function(x, y) st_fz(x, y) - 1);
    }
  }
}
module st_tray(layer) if (ST_SCR) st_tray_ft(layer); else st_plug();
// in place (aircraft): sg = 1 right, -1 left (mirrored)
module st_tray_ac(sg = 1) if (ST_ON) mirror([0, sg < 0 ? 1 : 0, 0]) st_tray(sg < 0 ? 1 : 0);
// print: on the plug's aft face (support under the left tray's ear)
M_FSI = [[FS_EX[0], FS_EX[1], FS_EX[2], -FS_EX*FS_O], [FS_EY[0], FS_EY[1], FS_EY[2], -FS_EY*FS_O], [FS_EZ[0], FS_EZ[1], FS_EZ[2], -FS_EZ*FS_O], [0, 0, 0, 1]];
module st_tray_print(sg = 1) mirror([sg < 0 ? 1 : 0, 0, 0])
  translate([0, 0, ST_PX[1]]) rotate([0, 90, 0]) multmatrix(M_FSI) st_tray(sg < 0 ? 1 : 0);
// the floor sockets (aircraft, both sides) and their slit-free zone
function st_half(d, r) = abs(d) <= r/sqrt(2) ? sqrt(r*r - d*d) : max(0, r*sqrt(2) - abs(d));
module st_foot(p, r) translate([0, 0, -200]) linear_extrude(height = 400)
  polygon([for (k = [0:24]) let(d = r*sqrt(2)*(k/12 - 1)) [p[0] + d, p[1] + st_half(d, r)], for (k = [24:-1:0]) let(d = r*sqrt(2)*(k/12 - 1)) [p[0] + d, p[1] - st_half(d, r)]]);
module st_cut(p, r, d0, d1) let(a = 2*r + 1) intersection() {
  st_foot(p, r);
  height_slab(p[0] - a, p[0] + a, p[1] - a, p[1] + a, 6, 6, function(x, y) cav_floor(x, abs(y)) + d1, function(x, y) cav_floor(x, abs(y)) - d0);
}
module st_sockets() if (ST_SCR) both_sides() for (p = ST_PTS) {
  st_cut(p, ST_RP, ST_SD, 1);
  for (r = ST_RR) difference() { st_cut(p, r + slit_w/2, ST_SD + 0.3, 1); st_cut(p, r - slit_w/2, ST_SD + 1.3, 2); }
}
module st_zones() if (ST_SCR) both_sides() for (p = ST_PTS) st_foot(p, ST_RB + 1.5);
// drop bay: the servos and their trays beside the slot (the payload falls between them). Plan gap of a point [X, |Y|] to the
// slot through the floor, the least of the bay's inboard mouth and the plug's end
function fs_slot_gap(p) = p[0] < DR_X0 ? DR_X0 - p[0] : p[0] > DR_X1 ? p[0] - DR_X1 : abs(p[1]) - dr_wi(p[0]);
FS_SLOT = !(FS && DR_ON) ? 99 : min([for (u = [0:0.1:1], y = [ST_PY[0], ST_PY[1]]) fs_slot_gap(fs2a([lerp(ST_PX[0], ST_PX[1], u), y, 0]))]);
module fs_slot_report() if (FS && DR_ON)
  echo(str("fuselage servos beside the drop bay: servo_trays ", FS_SLOT, " mm clear of the slot (the payload falls between them)",
           FS_SLOT >= 1 ? " -> OK" : " -> DOES NOT FIT: OVERLAPS THE SLOT",
           "; reach the servos through the open door, without the payload"));
module st_report() if (ST_ON)
  echo(str("servo_tray (2, PLA, 20 % infill): a plug in the bay behind each servo (", ST_PX[1] - ST_PX[0], " x ", ST_PZ[1] - ST_PZ[0], " mm, ", ST_PY[1] - ST_PY[0],
           " mm long, 0.15 mm clearance; the gable ahead of the case stays free for the lead) holding the case against the end wall",
           ST_SCR ? str(", its foot on the floor; both feet reach to one M2 screw on the centre line at X ",
             ST_PTS[0][0], " (ears stacked: fit the right tray first, the left one's ear on top of it); 1 M2 x 8 self-tapping screw (clearance ", servo_tray_screw[1],
             " mm) into a socket in the cavity floor (pilot ", servo_tray_screw[0], " mm, ", ST_SD, " mm deep, 2 reinforcing ring slits); ears ", ST_T, " mm, ear clearance in the cavity ",
             st_ear_fit(), " mm -> ", ok(st_ear_fit() >= 0 && ST_SD >= 2, "TIGHT"))
           : str("; held in the bay's mouth with a few drops of hot glue (no floor on the centre line beside the drop bay) -> ", ok(ST_PY[1] - ST_PY[0] >= 5, "TOO SHORT"))));
