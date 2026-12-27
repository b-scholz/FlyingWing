// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Fuselage servos (servo_place = "fuselage"): the drive's geometry - torque rods on the hinge axis
// =====================================================================
//
//  Each elevon (or flaperon) is turned by a servo in the fuselage cavity through a torque rod (spring
//  steel wire, torque_rod_d) on the control surface's hinge axis: from the servo through a bearing bore
//  in the fuselage side wall (a brass bushing, torque_bush), across the end gap and into a printed tube
//  in the surface's inboard end, where it is glued over torque_len. Two drives (fservo_drive):
//    direct   the servo lies flat with its output shaft ON the axis line; the rod's end is Z-bent into
//             the arm's hole (1:1, nothing outside the fuselage). Small servos only.
//    coaxial  the servo lies flat with its output shaft ON the axis line and drives the elevon directly about
//             it: the stock arm, cut to a stub, is glued into a printed servo_coupler (a cylinder on the axis)
//             whose blind bore holds the straight rod - the rod is the servo shaft's extension through the
//             side wall, no arm swing, no crank, no pushrod (1:1). Small servos only.
//    pushrod  the rod is cranked up at |Y| = fservo_y; an upright servo further forward (e.g. SG90)
//             drives the crank through a pushrod (arm = crank: 1:1).
//    horn     no rod: the servo (e.g. SG90) lies with its output shaft ON the axis, its case top just behind the root
//             face, in a bay in a local pod of the fuselage (the wing root is far too thin there); its gear dome turns
//             in a bore through the end wall (capped at the face like the spar holes) and the stock horn, cut to the
//             elevon's root profile, is glued into a slot in the elevon's inboard end (see "Horn drive" below).
//
//  This file holds what needs no fuselage: the servo frame, servo and rod dimensions, the rod path, the
//  tube in the control surface, the servos' plan footprint (the fuselage's servo slot needs it). What
//  needs the cavity - heights, fits, the mounts, the bushing's length, reports - is in fservo_mount.scad
//  (after body.scad); the exploded drive view in exploded_drive.scad.
//
//  Servo frame (right side, aircraft): origin on the axis in the plane of the case's
//  outboard face (Y = fservo_y on the axis); ey along the axis, outboard; ex aft
//  (horizontal); ez up. Shaft at x = z = 0; the case spans y -W .. 0, z -T/2 .. T/2 and
//  x around FS_CX; the arm (neutral: pointing aft) swings in the plane y = FS_YA.
//  The left servo is the mirror image (Y -> -Y).
//  Uses: layout (FS, WS, HF_ROOT), hingeaxis (hinge_pt, EL_S0, FP_S0), ribs (channel), servo (servo_cell).
// =====================================================================
// (FS, WS: lib/layout.scad)
// inboard end of the surface the torque rod drives: the flaperon, else the elevon
DR_S0 = flaperon ? FP_S0 : EL_S0;
DR_NAME = flaperon ? "flaperon" : "elevon";
FS_PR = FS && fservo_drive == "pushrod";
FS_CO = FS && fservo_drive == "coaxial";
FS_HO = FS && fservo_drive == "horn";
FS_RD = FS && !FS_HO;                                                       // a torque rod (direct, coaxial, pushrod)
assert(fservo_drive == "direct" || fservo_drive == "coaxial" || fservo_drive == "pushrod" || fservo_drive == "horn",
       "fservo_drive must be \"direct\", \"coaxial\", \"pushrod\" or \"horn\"");
assert(!FS_HO || !flaperon, "fservo_drive = \"horn\" drives an elevon from the root face (elevon_root), not flaperons");
assert(servo_place == "wing" || servo_place == "fuselage", "servo_place must be \"wing\" or \"fuselage\"");
assert(!FS || HF_ROOT, "servo_place = \"fuselage\" needs elevon_root = true or flaperon = true (the torque rod sits on the hinge axis at the root)");
assert(!flaperon || FS, "flaperon needs servo_place = \"fuselage\" (torque rods drive the flaperons, wing servos the elevons)");

function fs_ax(y) = let(p = hinge_pt(y - bw)) [p[0], y, p[1] + wing_z];    // hinge axis (aircraft frame, right side)
FS_EY = unit(fs_ax(bw) - fs_ax(0));
FS_EX = unit(cross(FS_EY, [0, 0, 1]));
FS_EZ = cross(FS_EX, FS_EY);
// (horn: the case top where the horn's plate, servo_shaft[1] above it on the axis, meets the elevon's inboard end - the hub
// stays outside the thin elevon; fservo_y is not used)
FS_YO = FS_HO ? bw + DR_S0 - servo_shaft[1]*FS_EY[1] : fservo_y;
FS_O  = fs_ax(FS_YO);
M_FS  = [[FS_EX[0], FS_EY[0], FS_EZ[0], FS_O[0]], [FS_EX[1], FS_EY[1], FS_EZ[1], FS_O[1]],
         [FS_EX[2], FS_EY[2], FS_EZ[2], FS_O[2]], [0, 0, 0, 1]];
function fs2a(q) = FS_O + q[0]*FS_EX + q[1]*FS_EY + q[2]*FS_EZ;            // local -> aircraft
FS_L  = servo_size[0] + servo_clear;
FS_W  = servo_size[1];
FS_T  = servo_size[2];
FS_CX = (fservo_case_aft ? 1 : -1)*servo_shaft[0];                         // case centre x (the shaft is off centre)
FS_YA = servo_shaft[1] + servo_arm[1]/2;                                    // arm plane
FS_R  = servo_arm[0];                                                       // arm hole radius = torque rod crank
FS_AD = fservo_arm_fwd ? -1 : 1;                                            // arm at neutral: forward (-x) or aft
FS_RT = FS_CO ? coupler_d/2 : FS_HO ? servo_arm_w/2 : servo_arm[0] + 1.75;   // arm tip radius (coaxial: the coupler's; horn: the hub's)
// coaxial: the servo_coupler on the axis (local y CP_Y0 .. CP_Y1): at its inboard end a slot right across it for the
// horn (a stock double arm cut to +-CP_STUB, CP_BW wide: its corners on the coupler's diameter, so nothing turns
// outside it) over the hub's pocket and a recess for the horn screw's head, then a floor, the rod's blind bore at its
// outboard end. The arm ends key the horn into the slot beyond the hub; glue (epoxy) fills it.
CP_BW   = 3.5;                                                              // arm width
CP_STUB = sqrt(pow(coupler_d/2, 2) - pow(CP_BW/2, 2));                      // horn cut to +-CP_STUB (shaft -> cut end)
CP_PK = servo_arm[1] + 0.2;                                                 // stub pocket depth
CP_SH = 1.2;                                                                // horn screw head recess depth
CP_Y0 = servo_shaft[1];                                                     // the horn's inboard face
CP_Y1 = CP_Y0 + CP_PK + CP_SH + 0.8 + coupler_rod;
CP_L  = CP_Y1 - CP_Y0;
CP_M  = FS_CO ? 1.24*PI/4*coupler_d*coupler_d*CP_L/1000 : 0;                // g (PLA, solid)
// torque rod (local): Z-bend through the arm hole, radial leg back to the axis just outboard of the arm,
// then along the axis to its end in the elevon tube (EL_S0 + torque_len, i.e. Y = bw + EL_S0 + torque_len)
FS_Y1 = FS_PR || FS_HO ? 0 : FS_CO ? CP_Y1 : FS_YA + servo_arm[1]/2 + 1;   // radial leg plane (pushrod: the crank; coaxial: the coupler's end)
FS_YE = (bw + DR_S0 + torque_len - FS_O[1])/FS_EY[1];                       // rod end (local y)
// (pushrod drive: the frame origin is the crank station; the rod is bent up into the crank (FS_R) there, its tip
// bent 3 mm inboard into a pin for the pushrod's eye)
FS_ROD = FS_HO ? []
       : FS_PR ? [[0, -3, FS_R], [0, 0, FS_R], [0, 0, 0], [0, FS_YE, 0]]
       : FS_CO ? [[0, CP_Y1 - coupler_rod, 0], [0, FS_YE, 0]]
               : [[FS_AD*FS_R, FS_YA - servo_arm[1]/2 - 2.5, 0], [FS_AD*FS_R, FS_Y1, 0], [0, FS_Y1, 0], [0, FS_YE, 0]];
FS_ROD_L = len(FS_ROD) < 2 ? 0 : sumv([for (i = [0:len(FS_ROD) - 2]) norm(FS_ROD[i + 1] - FS_ROD[i])]);
FS_ROD_M = PI/4*torque_rod_d*torque_rod_d*FS_ROD_L*7.85e-3;                 // g (spring steel)
FS_YB = fs2a([0, FS_Y1 + (FS_PR ? 2.5 : FS_CO || FS_HO ? 0 : 1.5), 0])[1];  // bearing bore starts here (aircraft Y; horn: the dome bore)
FS_X  = FS_PR ? fservo_x + FS_CX : fs2a([FS_CX, -FS_W/2, 0])[0];   // servo mass point (X)
// brass tube bushing for the torque rod in the side wall (torque_bush): a stepped bore - the tube (outer d + glue gap) from
// where the axis enters the side wall (out of the cavity) to where 2 lines of wall are left round it (the fuselage thins
// toward the wing root; at most the root face), then the plain rod bore to the face. Pushed in from the cavity side.
TB_ON = FS_RD && torque_bush[0] > 0;
FS_ROD_BR = FS_HO ? servo_dome[0]/2 + 0.3 : (torque_rod_d + torque_clear)/2;   // plain bore radius (horn: the gear dome's bore)
TB_R  = (torque_bush[0] + torque_bush[2])/2;                              // bushing bore radius
FS_BORE_R = TB_ON ? TB_R : FS_ROD_BR;                                     // the widest bore (slit-free zone)
// servo mass point [X, |Y|] (either placement; VLM mass points)
function servo_mpt() = FS_PR ? [FS_X, fservo_yc] : FS ? [FS_X, fs2a([FS_CX, -FS_W/2, 0])[1]] : [servo_cell()[0], bw + servo_cell()[1]];

// servo case ends along x (local), with the clearance
FS_X0 = FS_CX - FS_L/2;  FS_X1 = FS_CX + FS_L/2;
// mounting tabs (servo_tabs = [span over both tabs, thickness, tab's outboard face below the shaft face, screw pilot d];
// span 0: none): plates across the case's ends at y FS_TY0 .. FS_TY1, screwed to lugs of the mount
FS_TAB = servo_tabs[0] > FS_L;
FS_TX0 = FS_TAB ? FS_CX - servo_tabs[0]/2 : FS_X0;  FS_TX1 = FS_TAB ? FS_CX + servo_tabs[0]/2 : FS_X1;
FS_TY1 = -servo_tabs[2];  FS_TY0 = FS_TY1 - servo_tabs[1];
FS_TH = FS_TAB ? (servo_tabs[0] - servo_size[0])/2 : 0;                      // tab length beyond each case end
// servo (case, shaft, arm at neutral) + torque rod, local frame
module fs_servo_local() if (FS_HO) {
  color("DimGray") translate([FS_X0 + servo_clear/2, -FS_W, -FS_T/2]) cube([servo_size[0], FS_W, FS_T]);
  color("DimGray") rotate([-90, 0, 0]) cylinder(h = servo_dome[1], d = servo_dome[0], $fn = 40);
  color("White") translate([0, servo_dome[1] + 0.3, 0]) rotate([-90, 0, 0]) cylinder(h = servo_shaft[1] - servo_dome[1] - 0.3, d = servo_arm_w, $fn = 24);
  color("White") translate([0, servo_shaft[1], 0]) rotate([-90, 0, 0]) linear_extrude(height = servo_arm[1])
    intersection() { translate([-1.5, -HS_H/2]) square([servo_arm[0] + 1.5, HS_H]); circle(r = servo_arm[0], $fn = 32); }
} else {
  color("DimGray") translate([FS_X0 + servo_clear/2, -FS_W, -FS_T/2]) cube([servo_size[0], FS_W, FS_T]);
  if (FS_TAB) color("DimGray") translate([FS_TX0, FS_TY0, -FS_T/2]) cube([servo_tabs[0], servo_tabs[1], FS_T]);
  color("Silver") rotate([-90, 0, 0]) cylinder(h = FS_YA, d = 4, $fn = 20);
  if (FS_CO) color("White") translate([0, FS_YA - servo_arm[1]/2, 0]) rotate([-90, 0, 0]) cp_horn(0, servo_arm[1]);
  else color("White") hull() for (k = [0, 1]) translate([k*FS_AD*FS_R, FS_YA - servo_arm[1]/2, 0]) rotate([-90, 0, 0])
    cylinder(h = servo_arm[1], d = k == 0 ? servo_arm_w : 3.5, $fn = 20);
}
// servo_coupler (coaxial), its own frame: on the axis along +z, z = 0 the outboard (rod) end, z = CP_L the inboard end with
// the stub pocket (printed standing on the rod end, pocket up). In the servo frame: fs_coupler_place().
module servo_coupler_local() difference() {
  cylinder(h = CP_L, d = coupler_d, $fn = 40);
  translate([0, 0, -1]) cylinder(h = coupler_rod + 1, d = torque_rod_d + 0.15, $fn = 16);                   // rod (glued)
  translate([0, 0, CP_L - CP_PK - CP_SH]) cylinder(h = CP_SH + 0.01, d = 4.2, $fn = 20);                   // horn screw head
  translate([0, 0, CP_L - CP_PK]) cp_horn(0.3, CP_PK + 1);                                                // cut horn (glued)
}
// the cut horn (hub + double arm to +-CP_STUB) along +z from z = 0, grown by c (diameter)
module cp_horn(c, h) {
  cylinder(h = h, d = servo_arm_w + c, $fn = 24);
  let(e = c > 0 ? CP_STUB + c + 1 : CP_STUB) translate([-e, -(CP_BW + c)/2, 0]) cube([2*e, CP_BW + c, h]);   // (grown: a slot out of the coupler)
}
// coaxial: the cavity's half width is capped at |Y| CAV_CY (just outboard of the coupler's end) from the coupler's front to
// past the root face's axis point, widening at 45 deg beyond (lib/fuselage.scad: cav_a, cav_ring). The layers lie only
// ~10 deg off the swept axis, so each one cuts the rod's bore into a long slot: a cavity reaching near the root face would
// meet it and the slot would cut the side wall in two (no longer one vase loop). The cap leaves the bore >= ~15 mm of wall.
// (direct drive beside a drop bay, fservo_side: the belly pod's cavity reaches almost to the root face; capped FS_CAPW short of it)
FS_SIDE = drop_bay || fservo_side;
FS_CAP  = FS_CO || (FS_RD && !FS_PR && FS_SIDE);
FS_CAPW = 24;
CAV_CY = FS_CO ? fs2a([0, CP_Y1, 0])[1] + torque_rod_d/2 + 0.4 : bw - FS_CAPW;
CAV_CX = FS_CO ? [fs2a([-FS_RT, CP_Y0, 0])[0] - 1, fs_ax(bw)[0] + 3] : [fs_ax(bw - FS_CAPW)[0] - 2.5*FS_BORE_R, fs_ax(bw)[0] + 3];
function cav_cap(X) = FS_CAP ? CAV_CY + max(0, CAV_CX[0] - X) + max(0, X - CAV_CX[1]) : 1e9;
module fs_coupler_place() translate([0, CP_Y1, 0]) rotate([90, 0, 0]) children();
module fs_rod_local() color("Black") for (i = [0:len(FS_ROD) - 2]) hull() for (p = [FS_ROD[i], FS_ROD[i + 1]])
  translate(p) sphere(d = torque_rod_d, $fn = 10);
// elevon: torque tube channel on the hinge axis over the rod length, and openings through the bottom layers
function fs_tube_channel() = channel(2, torque_rod_d, DR_S0, DR_S0 + torque_len, DR_S0 + torque_len);
module fs_tube_opening() if (FS_RD)
  intersection() {
    cyl_between(hinge_pt(DR_S0 - 5), hinge_pt(DR_S0 + 5), torque_rod_d + root_open_d, $fn = 24);
    translate([-500, -500, DR_S0 - 1]) cube([1000, 1000, 1 + root_open_h]);
  }

// =====================================================================
//  Pushrod drive (fservo_drive = "pushrod"): servos too big for the low cavity at the hinge axes (e.g. SG90)
// =====================================================================
//  The torque rod is bent up into a crank (servo_arm[0] long) at |Y| = fservo_y, where the cavity beside the
//  axis is tall enough, its tip bent inboard into a pin. The servos stand upright side by side further forward
//  (shaft up, case centre at |Y| = fservo_yc, shaft at X = fservo_x), each hanging by its mounting tabs on the
//  two rails of its servo_mount (screwed, pilot holes; a web along the case's inboard side joins the rails, so
//  the mount is one stiff piece; left and right meet at the centre line); the arm (same length as the crank: 1:1) points inboard at
//  neutral and swings in the horizontal plane above the case, so its tip moves along X like the crank's. A
//  pushrod (pushrod_d) joins arm and crank.
// ---------------------------------------------------------------------
FP_YA = fservo_y;                                                           // crank / torque rod station |Y|
// servo (right side): case x (along the length), y (thickness) around the centre, z from its bottom FP_ZB(k) up
FP_BOX = [[fservo_x + FS_CX - FS_L/2, fservo_x + FS_CX + FS_L/2], [fservo_yc - FS_T/2, fservo_yc + FS_T/2]];
FP_AD = fservo_arm_in ? -1 : 1;                                             // arm direction at neutral (-1: inboard)
FP_C   = fs2a([0, 0, FS_R]);                                                // crank tip (pin) at neutral
// tabs (servo_tabs): plates at both case ends, X span
FP_TX = [fservo_x + FS_CX - servo_tabs[0]/2, fservo_x + FS_CX + servo_tabs[0]/2];
FP_TH = elevon_throw + 3;
// the two servos (and their arms, which point inboard) apart at the centre line
function fp_servo_gap() = 2*min(fservo_yc - FS_T/2, fservo_arm_in ? fservo_yc - FS_RT : 99);   // (the arms swing in the same plane)
FP_X0 = min(FP_BOX[0][0], FS_TAB ? FP_TX[0] : 1e9, fservo_x - FS_RT);   // front of the servos (battery limit)
// mount: two rails under the tabs (from the floor + glue gap up to the tabs' underside, pilot holes for the tab screws),
// joined by a web along the case's inboard side (|Y| FP_WEB[0] .. [1], 0.3 mm off the case, at most 3 mm thick; from the
// centre line when the cases are closer than that, where the two mounts meet): two loose rails would print as two thin
// towers. The rails reach inboard to the web. Without tabs a block under the case. Printed on its flat top.
FP_RAILS = FS_TAB ? [[FP_TX[0], FP_BOX[0][0] - 0.3], [FP_BOX[0][1] + 0.3, FP_TX[1]]] : [FP_BOX[0]];
FP_WEB = let(y1 = FP_BOX[1][0] - 0.3) [max(0, y1 - 3), y1];
FP_MY = [FS_TAB ? FP_WEB[0] : FP_BOX[1][0], FP_BOX[1][1]];      // the mount's |Y| range

// =====================================================================
//  Horn drive (fservo_drive = "horn"): servo pod, servo bay, horn slot in the elevon
// =====================================================================
//  The case lies in the servo frame (shaft on the axis, case top at local y = 0, FS_YO): servo_shaft[1] is the horn's plate
//  (its inner face) above the case top with the horn on the spline, servo_dome the gear dome round the shaft, servo_arm_w
//  the horn's hub, servo_arm = [arm length from the axis (cut), plate thickness]. The plate is square to the swept axis, so
//  its aft arm runs inboard by |FS_EX[1]| per mm: its inner face meets the elevon's end at the axis (the hub outside the
//  elevon) and lies partly in the end gap toward the arm's tip.
//  Pod: the fuselage surface (lib/fuselage.scad: b_up, b_lo) is raised round the bay to FS_PH about the axis - the case's
//  half thickness + clearance + a skin of 2 lines - over the case's length (and its gable, below), with straight fairings
//  ahead and behind (fservo_pod_fair x FS_PH long; behind: at most 45 deg from the print's vertical, body_tail prints nose
//  up; and never closer than 45 deg to the base) and inboard; the cavity, rib grid and band follow the raised surface.
FS_PS = 2*body_lw + 0.2;                                                    // pod skin over the bay
FS_BH = (FS_T + servo_clear)/2;                                             // bay half height (local z)
FS_PH = FS_BH + FS_PS;                                                      // pod half height about the axis
FS_PX = [FS_X0 - FS_BH - FS_PS - 1, FS_X1 + FS_PS + 1];                     // full-height pod (local x)
FS_PY = -FS_W - 3;                                                          // ... from this local y outboard
function fs_pod_h(X, y) = !FS_HO ? 0 : let(q = [X - FS_O[0], y - FS_O[1], 0], x = q*FS_EX, yy = q*FS_EY, f = fservo_pod_fair*FS_PH,
    fx = x < FS_PX[0] ? 1 - (FS_PX[0] - x)/f[0] : x > FS_PX[1] ? 1 - (x - FS_PX[1])/f[1] : 1,
    fy = yy < FS_PY ? 1 - (FS_PY - yy)/f[0] : 1)
  max(0, min(FS_PH*min(fx, fy), tail_x - 2 - X));   // (and down at 45 deg to 2 mm ahead of the base: the thin root TE there stays clear)
function fs_pod_zc(X, y) = FS_O[2] + ((X - FS_O[0])*FS_EY[0] + (y - FS_O[1])*FS_EY[1])*FS_EY[2];      // axis height there
function fs_pod_up(X, y) = let(h = fs_pod_h(X, y)) h > 0 ? fs_pod_zc(X, y) + h : -1e9;
function fs_pod_lo(X, y) = let(h = fs_pod_h(X, y)) h > 0 ? fs_pod_zc(X, y) - h : 1e9;
// Bay: the case's section (servo_clear all round) swept along the axis from the cavity (FS_BY0: the servo goes in through
// the hatch and slides outboard along the axis) to the case top, its forward end a 45 deg gable (a void's roof in the nose-up
// print); grown by g it is the rib-free zone. The dome's bore on from the case top to the face is the root-face hole k = 2
// (lib/body.scad: rc_*), V-shaped and capped like the spar bores.
FS_BY0 = -FS_W - 15;
module fs_bay_local(g = 0) hull() {
  translate([FS_X0 - g, FS_BY0, -FS_BH - g]) cube([FS_L + 2*g, -FS_BY0 + g, 2*(FS_BH + g)]);
  translate([FS_X0 - FS_BH - 2*g, FS_BY0, -0.01]) cube([0.01, -FS_BY0 + g, 0.02]);
}
module fs_bay(g = 0) if (FS_HO) both_sides() multmatrix(M_FS) fs_bay_local(g);
// Horn slot (elevon, panel frame): the cut horn's outline - the elevon's root profile eroded by HS_SKIN, out to the arm's
// length - in the plate's plane (square to the axis, from the plate's inner face HS_A on the axis), servo_arm[1] + 0.3 thick,
// and swept along -s through the inboard end (the horn slides in as the wing goes onto the spar rods, the elevon at neutral);
// a strip forward from the axis opens it through the nose (each layer one vase loop: the section a C). Grown by g: the
// rib-free zone round it (ribbed: hzone).
HS_SKIN = 2*line_width;
HS_S  = DR_S0 + 1;                                                          // profile station
HS_A  = hinge_pt(DR_S0);                                                    // plate's inner face on the axis
HS_EX = EL_AFT;
HS_EZ = unit([0, 1, 0] - HAX_U[1]*HAX_U);
HS_OW = 0.8;                                                                // opening through the nose
function hs_ring() = [for (p = el_eroded_ring(HS_S, HS_SKIN)) let(q = to3d(p, HS_S)) [q[0], q[1]]];
// cut horn: height at the axis (the slot's, less 0.2) and at the arm's end; plate inside the elevon at the hub / the end
HS_H  = FS_HO ? (yu_in(x2f(HS_A[0], HS_S, 1), HS_S, mm2n(HS_SKIN, HS_S)) - yl_in(x2f(HS_A[0], HS_S, -1), HS_S, mm2n(HS_SKIN, HS_S)))*chord(HS_S)/100 - 0.2 : 0;
HS_H1 = FS_HO ? let(x = HS_A[0] + servo_arm[0]) max(0, (yu_in(x2f(x, HS_S, 1), HS_S, mm2n(HS_SKIN, HS_S)) - yl_in(x2f(x, HS_S, -1), HS_S, mm2n(HS_SKIN, HS_S)))*chord(HS_S)/100 - 0.2) : 0;
HS_IN = [servo_arm[1], max(0, servo_arm[1] - servo_arm[0]*abs(HS_EX[2]))];
module hs_region(g) offset(r = g) union() {
  intersection() { polygon(hs_ring()); translate([HS_A[0], HS_A[1]]) circle(r = servo_arm[0] + 0.3, $fn = 48); }
  translate([HS_A[0] - el_r(HS_S) - 2, HS_A[1] - HS_OW/2]) square([el_r(HS_S) + 2, HS_OW]);
}
module hs_place(dir, len) multmatrix([
    [HS_EX[0], HS_EZ[0], dir[0]*len, HS_A[0] - HS_A[0]*HS_EX[0] - HS_A[1]*HS_EZ[0]],
    [HS_EX[1], HS_EZ[1], dir[1]*len, HS_A[1] - HS_A[0]*HS_EX[1] - HS_A[1]*HS_EZ[1]],
    [HS_EX[2], HS_EZ[2], dir[2]*len, HS_A[2] - HS_A[0]*HS_EX[2] - HS_A[1]*HS_EZ[2]], [0, 0, 0, 1]])
  linear_extrude(height = 1) children();
module horn_slot(g = 0) if (FS_HO) {
  translate(-g*HAX_U) hs_place(HAX_U, servo_arm[1] + 0.3 + 2*g) hs_region(g);
  hs_place([0, 0, -1], DR_S0 + 3) hs_region(g);
}
