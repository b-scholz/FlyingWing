// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Fuselage servos (servo_place = "fuselage"): the drive's geometry - servos on the hinge axis
// =====================================================================
//
//  Each elevon (or flaperon) is turned directly by a servo in the fuselage: the servo (e.g. SG90) lies with its output
//  shaft ON the surface's hinge axis, its case top just behind the root face, in a bay in a local pod of the fuselage (the
//  wing root is far too thin there); its gear dome turns in a bore through the end wall (capped at the face like the spar
//  holes) and the stock horn, cut to the surface's root profile, is glued into a slot in the surface's inboard end: 1:1, no
//  rod, crank or pushrod.
//
//  This file holds what needs no fuselage: the servo frame, the pod's and the bay's shape, the horn's slot. What
//  needs the cavity - fits, the cradles, reports - is in fservo_mount.scad (after body.scad); the exploded drive view in
//  exploded_drive.scad.
//
//  Servo frame (right side, aircraft): origin on the axis in the plane of the case's top (its
//  outboard face, on the axis at |Y| = FS_YO); ey along the axis, outboard; ex aft
//  (horizontal); ez up. Shaft at x = z = 0; the case spans y -W .. 0, z -T/2 .. T/2 and
//  x around FS_CX. The left servo is the mirror image (Y -> -Y).
//  Uses: layout (FS, WS, HF_ROOT, FSV_*), hingeaxis (hinge_pt, EL_S0, FP_S0), servo (servo_cell).
// =====================================================================
// (FS, WS: lib/layout.scad)
// inboard end of the surface the servo drives: the flaperon, else the elevon
DR_S0 = flaperon ? FP_S0 : EL_S0;
DR_NAME = flaperon ? "flaperon" : "elevon";
assert(servo_place == "wing" || servo_place == "fuselage" || FREE, "servo_place must be \"wing\", \"fuselage\" or \"none\" (free flight)");
assert(!FS || HF_ROOT, "servo_place = \"fuselage\" needs elevon_root = true or flaperon = true (the servo turns the surface at the root)");
assert(!flaperon || FS, "flaperon needs servo_place = \"fuselage\" (fuselage servos drive the flaperons, wing servos the elevons)");
function fs_ax(y) = let(p = hinge_pt(y - bw)) [p[0], y, p[1] + wing_z];    // hinge axis (aircraft frame, right side)
FS_EY = unit(fs_ax(bw) - fs_ax(0));
FS_EX = unit(cross(FS_EY, [0, 0, 1]));
FS_EZ = cross(FS_EX, FS_EY);
// the case top where the horn's plate, FSV_SHAFT[1] above it on the axis, meets the surface's inboard end - the hub
// stays outside the thin surface
FS_YO = bw + DR_S0 - FSV_SHAFT[1]*FS_EY[1];
FS_O  = fs_ax(FS_YO);
M_FS  = [[FS_EX[0], FS_EY[0], FS_EZ[0], FS_O[0]], [FS_EX[1], FS_EY[1], FS_EZ[1], FS_O[1]],
         [FS_EX[2], FS_EY[2], FS_EZ[2], FS_O[2]], [0, 0, 0, 1]];
function fs2a(q) = FS_O + q[0]*FS_EX + q[1]*FS_EY + q[2]*FS_EZ;            // local -> aircraft
assert(len(fservo_tabs) == 4 || !FS, "fservo_tabs = [overall length, thickness, case top to the tabs' top face, spacing of the screw holes]");
FS_TB = FS ? fservo_tabs : [0, 0, 0, 0];
FS_LIP = 2.2;                                                              // the seat of the case top in the end wall: depth of the pocket round it (the heads of the
                                                                           // servo's two screws stay clear of its lip: they lie between it and the tabs)
FS_LC = FSV_SIZE[0] + servo_clear;                                         // the case, with the clearance
FS_L  = max(FS_TB[0] + servo_clear, FS_LC);                                // the bay: as long as the mounting tabs (the servo keeps them: it is
                                                                           // screwed into its cradle, lib/fservo_mount.scad)
FS_W  = FSV_SIZE[1];
FS_T  = FSV_SIZE[2];
FS_CX = (fservo_case_aft ? 1 : -1)*FSV_SHAFT[0];                           // case centre x (the shaft is off centre)
FS_X  = fs2a([FS_CX, -FS_W/2, 0])[0];                                      // servo mass point (X)
FS_DR = servo_dome[0]/2 + 0.3;                                             // the gear dome's bore, radius
// the servos' mass points [X, |Y|] (VLM mass points)
function servo_mpt() = FS ? [FS_X, fs2a([FS_CX, -FS_W/2, 0])[1]] : [servo_cell()[0], bw + servo_cell()[1]];
// the bay's ends along x (local): the tabs' ends, with the clearance
FS_X0 = FS_CX - FS_L/2;  FS_X1 = FS_CX + FS_L/2;
// servo (case, gear dome, hub, cut horn at neutral), local frame
module fs_servo_local() {
  color("DimGray") translate([FS_CX - FSV_SIZE[0]/2, -FS_W, -FS_T/2]) cube([FSV_SIZE[0], FS_W, FS_T]);
  color("DimGray") difference() {
    translate([FS_CX - FS_TB[0]/2, -FS_TB[2] - FS_TB[1], -FS_T/2]) cube([FS_TB[0], FS_TB[1], FS_T]);
    for (sg = [-1, 1]) translate([FS_CX + sg*FS_TB[3]/2, 0, 0]) rotate([90, 0, 0]) cylinder(d = 2, h = 50, $fn = 16);
  }
  color("DimGray") rotate([-90, 0, 0]) cylinder(h = servo_dome[1], d = servo_dome[0], $fn = 40);
  color("White") translate([0, servo_dome[1] + 0.3, 0]) rotate([-90, 0, 0]) cylinder(h = FSV_SHAFT[1] - servo_dome[1] - 0.3, d = FSV_HUB, $fn = 24);
  color("White") translate([0, FSV_SHAFT[1], 0]) rotate([-90, 0, 0]) linear_extrude(height = FSV_ARM[1])
    intersection() { translate([-1.5, -HS_H/2]) square([FSV_ARM[0] + 1.5, HS_H]); circle(r = FSV_ARM[0], $fn = 32); }
}

// =====================================================================
//  Servo pod, servo bay, horn slot in the driven surface (elevon or flaperon)
// =====================================================================
//  The case lies in the servo frame (shaft on the axis, case top at local y = 0, FS_YO): FSV_SHAFT[1] is the horn's plate
//  (its inner face) above the case top with the horn on the spline, servo_dome the gear dome round the shaft, FSV_HUB
//  the horn's hub, FSV_ARM = [arm length from the axis (cut), plate thickness]. The plate is square to the swept axis, so
//  its aft arm runs inboard by |FS_EX[1]| per mm: its inner face meets the elevon's end at the axis (the hub outside the
//  elevon) and lies partly in the end gap toward the arm's tip.
//  Pod: the fuselage surface (lib/fuselage.scad: b_up, b_lo) is raised round the bay to FS_PH about the axis - the case's
//  half thickness + clearance + a skin of 2 lines - over the case's length (and its gable, below), with straight fairings
//  ahead and behind (fservo_pod_fair x FS_PH long; behind: at most 45 deg from the print's vertical, body_tail prints nose
//  up; and never closer than 45 deg to the base) and inboard; the cavity, rib grid and band follow the raised surface.
//  A wide fuselage has a waist between its cavity and the pod: there the pod reaches fservo_pod_in further inboard, into the
//  cavity's height, its ends 45 deg longer toward the centre line - so the cavity's side moves along it gradually from one
//  printed layer to the next (else it would jump across the waist).
FS_PS = 2*body_lw + 0.2;                                                    // pod skin over the bay
// the servo's mount (servo_cradle) has a closed side, a plate under the servo: the bay is higher by FS_PLT on that side - above the servo where the
// hinge axis lies low in the fuselage, below it where it lies high (where the cavity leaves the room to bring it in) - its middle at local z = FS_BZ
FS_PLT = 1.35;                                                              // 1.2 mm plate + 0.15 mm
FS_PSD = FS_O[2] < -3.8 ? 1 : -1;                                           // plate side
FS_BZ = FS_PSD*FS_PLT/2;
FS_BH = (FS_T + servo_clear + FS_PLT)/2;                                    // bay half height (local z, about FS_BZ)
FS_PH = FS_BH + FS_PS;                                                      // pod half height about the axis
FS_PX = [FS_X0 - FS_BH - FS_PS - 1, FS_X1 + FS_PS + 1];                     // full-height pod (local x)
FS_PI = fservo_pod_in > 0 ? fservo_pod_in : bw > 55 ? 15 : 0;               // reach across the waist (0: chosen by the width)
FS_PY = -FS_W - 3 - FS_PI;                                                  // ... from this local y outboard
FS_PE = !FS ? 2 : max(1, min(2, tail_x - fs2a([FS_X1, 0, 0])[0] - FS_PH));   // 2 mm, down to 1 where the bay ends close to the base (its skin)
function fs_pod_lag(yy) = let(d = min(max(0, -yy), -FS_PY)) [1.1*d, 1.1*d];                                 // (longer ahead / behind)
function fs_pod_h(X, y) = !FS ? 0 : let(q = [X - FS_O[0], y - FS_O[1], 0], x0 = q*FS_EX, yy = q*FS_EY, f = fservo_pod_fair*FS_PH,
    lag = FS_PI > 0 ? fs_pod_lag(yy) : [0, 0], x = x0 < FS_PX[0] ? min(x0 + lag[0], FS_PX[0]) : x0 > FS_PX[1] ? max(x0 - lag[1], FS_PX[1]) : x0,
    fx = x < FS_PX[0] ? 1 - (FS_PX[0] - x)/f[0] : x > FS_PX[1] ? 1 - (x - FS_PX[1])/f[1] : 1,
    fy = yy < FS_PY ? 1 - (FS_PY - yy)/f[0] : 1)
  max(0, min(FS_PH*min(fx, fy), tail_x - FS_PE - X));   // (and down at 45 deg to FS_PE ahead of the base: the thin root TE there stays clear)
function fs_pod_zc(X, y) = FS_O[2] + FS_BZ + ((X - FS_O[0])*FS_EY[0] + (y - FS_O[1])*FS_EY[1])*FS_EY[2];      // axis height there
function fs_pod_up(X, y) = let(h = fs_pod_h(X, y)) h > 0 ? fs_pod_zc(X, y) + h : -1e9;
function fs_pod_lo(X, y) = let(h = fs_pod_h(X, y)) h > 0 ? fs_pod_zc(X, y) - h : 1e9;
// Bay (fs_bay: lib/fservo_mount.scad): it starts in the cavity, FS_BY0 along the axis. In a narrow fuselage the two bays run on into each other
// at the centre line: the second servo in its cradle is pushed in past it, over the cavity's step toward the tail
FS_BYW = -FS_W - 15;
FS_NARROW = FS && !drop_bay && fs2a([FS_X1, FS_BYW - 2, 0])[1] < 25;
FS_BY0 = FS_NARROW ? min(FS_BYW, -(FS_O[1] + 1)/FS_EY[1]) : FS_BYW;
// Horn slot (elevon, panel frame): the cut horn's outline - the elevon's root profile eroded by HS_SKIN, out to the arm's
// length - in the plate's plane (square to the axis, from the plate's inner face HS_A on the axis), FSV_ARM[1] + 0.3 thick,
// and swept along -s through the inboard end (the horn slides in as the wing goes onto the spar rods, the elevon at neutral);
// a strip forward from the axis opens it through the nose (each layer one vase loop: the section a C). Grown by g: the
// rib-free zone round it (ribbed: hzone).
HS_SKIN = 2*line_width;
HS_S  = DR_S0 + 1;                                                          // profile station
HS_A  = hinge_pt(DR_S0);                                                    // plate's inner face on the axis
HS_EX = EL_AFT;
HS_EZ = unit([0, 1, 0] - HAX_U[1]*HAX_U);
HS_OW = 0.8;                                                                // opening through the nose
// its height: on the axis, or as far beside it as leaves HS_SKIN to either skin (closer, the lip ahead of the axis is a loop of its own)
HS_OY = let(m = HS_SKIN + HS_OW/2, u = surf_pt(HS_A[0], HS_S, 1)[1] - m, l = surf_pt(HS_A[0], HS_S, -1)[1] + m) u < l ? (u + l)/2 : max(l, min(u, HS_A[1]));
function hs_ring() = [for (p = el_eroded_ring(HS_S, HS_SKIN)) let(q = to3d(p, HS_S)) [q[0], q[1]]];
// cut horn: height at the axis (the slot's, less 0.2) and at the arm's end; plate inside the elevon at the hub / the end
HS_H  = FS ? (yu_in(x2f(HS_A[0], HS_S, 1), HS_S, mm2n(HS_SKIN, HS_S)) - yl_in(x2f(HS_A[0], HS_S, -1), HS_S, mm2n(HS_SKIN, HS_S)))*chord(HS_S)/100 - 0.2 : 0;
HS_H1 = FS ? let(x = HS_A[0] + FSV_ARM[0]) max(0, (yu_in(x2f(x, HS_S, 1), HS_S, mm2n(HS_SKIN, HS_S)) - yl_in(x2f(x, HS_S, -1), HS_S, mm2n(HS_SKIN, HS_S)))*chord(HS_S)/100 - 0.2) : 0;
HS_IN = [FSV_ARM[1], max(0, FSV_ARM[1] - FSV_ARM[0]*abs(HS_EX[2]))];
module hs_region(g) offset(r = g) union() {
  intersection() { polygon(hs_ring()); translate([HS_A[0], HS_A[1]]) circle(r = FSV_ARM[0] + 0.3, $fn = 48); }
  translate([HS_A[0] - el_r(HS_S) - 2, HS_OY - HS_OW/2]) square([el_r(HS_S) + 2, HS_OW]);
}
module hs_place(dir, len) multmatrix([
    [HS_EX[0], HS_EZ[0], dir[0]*len, HS_A[0] - HS_A[0]*HS_EX[0] - HS_A[1]*HS_EZ[0]],
    [HS_EX[1], HS_EZ[1], dir[1]*len, HS_A[1] - HS_A[0]*HS_EX[1] - HS_A[1]*HS_EZ[1]],
    [HS_EX[2], HS_EZ[2], dir[2]*len, HS_A[2] - HS_A[0]*HS_EX[2] - HS_A[1]*HS_EZ[2]], [0, 0, 0, 1]])
  linear_extrude(height = 1) children();
module horn_slot(g = 0) if (FS) {
  translate(-g*HAX_U) hs_place(HAX_U, FSV_ARM[1] + 0.3 + 2*g) hs_region(g);
  hs_place([0, 0, -1], DR_S0 + 3) hs_region(g);
}
