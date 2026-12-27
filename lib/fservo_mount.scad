// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Fuselage servos in the cavity: heights, fits, servo mounts, torque rod bushing, report
// =====================================================================
//  The part of the fuselage servo drive that needs the fuselage cavity (lib/fuselage.scad: cav_floor,
//  cav_ceil, cav_a; lib/body.scad: the bushing's seat TB_*, the servo slot SS_*) and the spar joiner (JOINER_*).
//  Geometry of the drive itself: fservo.scad. Exploded drive view: exploded_drive.scad.
//  Each servo sits on a servo_tray screwed to the cavity floor (below; pushrod drive: a servo_mount glued to it):
//    direct, coaxial  a block between a flat seat (the servo's underside) and the floor, lugs under the tabs, lips, ears;
//    pushrod  two rails under the tabs (screwed) joined by a web: one U-shaped piece per servo,
//             keyed into the servo slot in the floor when servo_slot > 0.
// =====================================================================

// ---------------------------------------------------------------------
//  Torque rod bushing (its seat in the side wall: TB_Y0 .. TB_Y1, lib/body.scad)
// ---------------------------------------------------------------------
// report text: the side-wall bore with its bushing
function tb_txt() = str(2*FS_ROD_BR, " mm bore in the side wall (|Y| ", FS_YB, " .. ", bw, ", capped at the root face",
  TB_ON ? str("; stepped to ", 2*TB_R, " mm from |Y| ", TB_Y0, " to ", TB_Y1, TB_Y1 < bw - 0.01 ? str(" (", bw - TB_Y1, " mm short of the root face, where 2 lines of wall are left)") : " (the root face)",
              " for a brass tube bushing ", torque_bush[0], " x ", torque_bush[1], " mm, ", TB_L, " mm long, glued in from the ",
              TB_Y1 < bw - 0.01 ? str("cavity side (a blind seat: drill its ", TB_SKIN, " mm skin open with a ", torque_bush[0], " mm drill first, before the tail cone goes on)") : "root face (flush)",
              "; the rod turns in it (>= 1.5 rod diameters long) -> ", ok(TB_L >= 1.5*torque_rod_d, "TOO SHORT")) : "", ")");
// the bushing (right side, aircraft frame)
module fs_bush_ac() if (TB_ON) let(a = fs_ax(TB_Y0), b = fs_ax(TB_Y1)) color("Goldenrod")
  difference() { cyl_between(a, b, torque_bush[0], $fn = 24); cyl_between(a - FS_EY, b + FS_EY, torque_bush[1], $fn = 16); }

// ---------------------------------------------------------------------
//  Direct drive: fits and the servo mount
// ---------------------------------------------------------------------
// clearance of a local point (radius r around it) to the cavity: floor, ceiling and side
function fs_clr(q, r = 0) = let(p = fs2a(q))
  min(cav_ceil(p[0], p[1]) - p[2] - r, p[2] - cav_floor(p[0], p[1]) - r, cav_a(p[0]) - p[1] - r);
// fit: case corners and edge midpoints (top, bottom), the arm swept over +-servo_throw, the rod in the cavity
// (with tabs: also the tabs and the mount's lugs under them, from the tab to the case's inboard end)
function fs_case_fit() = min(concat([for (x = [FS_X0, FS_CX, FS_X1], y = [-FS_W, -FS_W/2, 0], z = [-FS_T/2, FS_T/2]) fs_clr([x, y, z])],
                                    FS_TAB ? [for (x = [FS_TX0, FS_TX1], y = [-FS_W, -FS_W/2, FS_TY1], z = [-FS_T/2, FS_T/2]) fs_clr([x, y, z])] : []));
// (the arm turns 1:1 with the elevon: +-(elevon_throw + 3) deg; coaxial: the coupler, a cylinder on the axis, at every angle)
function fs_arm_fit()  = FS_CO ? min([for (a = [0:30:330], y = [CP_Y0, (CP_Y0 + CP_Y1)/2, CP_Y1]) fs_clr([FS_RT*cos(a), y, FS_RT*sin(a)])])
                     : min([for (a = [-elevon_throw - 3:3:elevon_throw + 3], y = [FS_YA - servo_arm[1]/2, FS_YA + servo_arm[1]/2])
                              fs_clr([FS_AD*FS_RT*cos(a), y, FS_RT*sin(a)])]);
function fs_rod_fit()  = min([for (k = [0:10]) let(y = lerp(FS_Y1, (FS_YB - FS_O[1])/FS_EY[1], k/10)) fs_clr([0, y, 0], torque_rod_d/2)]);
// gap between the two servos at the centre line, and to the rear spar sleeve of the joiner (ahead of the case)
function fs_mid_gap()  = 2*min([for (x = [FS_X0, FS_X1], z = [-FS_T/2, FS_T/2]) fs2a([x, -FS_W, z])[1]]);
function fs_joiner_gap() = min([for (y = [-FS_W, -FS_W/2, FS_TY1], z = [-FS_T/2, FS_T/2]) let(p = fs2a([FS_TX0, y, z]))
                                 p[0] - (spar_pt_ac(1, p[1] - bw)[0] + (rear_spar_d + 4)/2)]);
// mount: seat (z = -T/2) down to the cavity floor + glue gap, over the case footprint (local z of the floor)
// (plumb below the point, then where the frame's slightly tilted z meets a steep floor: a belly pod's sides)
function fs_floor_z1(x, y, z) = let(p = fs2a([x, y, z])) z + (cav_floor(p[0], p[1]) - p[2])/FS_EZ[2];
function fs_floor_z(x, y) = let(z = fs_floor_z1(x, y, 0)) FS_SIDE ? fs_floor_z1(x, y, fs_floor_z1(x, y, z)) : z;
function fs_mh() = [for (x = [FS_X0, FS_CX, FS_X1], y = [-FS_W, -FS_W/2, 0]) -FS_T/2 - (fs_floor_z(x, y) + 0.2)];   // block heights
function fs_mount_m() = FS_HO ? 1.24*0.35*((ST_PX[1] - ST_PX[0])*(ST_PY[1] - ST_PY[0])*(ST_PZ[1] - ST_PZ[0])
                                              + (ST_PX[1] - ST_EARS[0][0] + ST_ER)*(FS_BY0 - ST_EARS[0][1] + ST_ER)*4)/1000   // (tray: ~35 % solid)
                       : FS_PR ? fp_mount_m() : 1.24*(FS_L*FS_W*max(0.5, sumv(fs_mh())/9)
                              + (FS_TAB ? 2*FS_TH*(FS_TY0 + FS_W)*(FS_T + max(0.5, sumv(fs_mh())/9)) : 0))/1000*0.6;   // g, PLA ~60 %

// block under the case (seat z = -T/2) and, with tabs, a lug under each tab from the floor up to the case's top, between
// the tab and the case's inboard end, with a pilot hole for the tab screw (along the shaft axis). Printed on its inboard
// face (y = -W): every face is vertical or flat in that orientation.
module servo_mount_local() if (FS && !FS_PR) difference() {
  union() {
    height_slab(FS_X0, FS_X1, -FS_W, 0, 10, 8, function(x, y) -FS_T/2, function(x, y) fs_floor_z(x, y) + 0.2);
    if (FS_TAB) for (xs = [[FS_TX0, FS_X0 + 0.01], [FS_X1 - 0.01, FS_TX1]])
      height_slab(xs[0], xs[1], -FS_W, FS_TY0, 4, 8, function(x, y) FS_T/2, function(x, y) fs_floor_z(x, y) + 0.2);
  }
  if (FS_TAB) for (x = [FS_TX0 + FS_TH/2, FS_TX1 - FS_TH/2]) translate([x, -FS_W - 1, 0]) rotate([-90, 0, 0])
    cylinder(h = FS_W + 2, d = servo_tabs[3], $fn = 16);
}
// both sides in the aircraft frame (ex: pull the servo, mount and rod apart, for the exploded view)
module fs_parts(ex = 0) if (FS_PR) fp_parts(ex); else if (FS_HO) {
  both_sides() multmatrix(M_FS) translate([0, -ex*25, 0]) fs_servo_local();
  for (sg = [-1, 1]) translate([0, -sg*ex*40, -ex*15]) color("SeaGreen") st_tray_ac(sg);
}
else if (FS) both_sides() {
  multmatrix(M_FS) {
    translate([0, -ex*25, ex*40]) fs_servo_local();
    translate([0, -ex*25, -ex*20]) color("SeaGreen") st_tray_rd();
    if (FS_CO) translate([0, ex*20, ex*40]) color("Orange") fs_coupler_place() servo_coupler_local();
    translate([0, ex*60, 0]) fs_rod_local();
  }
  translate(ex*30*FS_EY) fs_bush_ac();
}

module fs_report() { fs_report0(); st_report(); fs_slot_report(); }
module fs_report0() if (FS_PR) fp_report(); else if (FS_CO) fs_co_report(); else if (FS_HO) fs_ho_report(); else if (FS) {
  echo(str("fuselage servos (servo ", servo_size, ", ", servo_mass, " g): lying flat in the cavity, output shaft on the hinge axis, case ",
           fservo_case_aft ? "aft" : "ahead", " of the shaft, arm ", fservo_arm_fwd ? "forward" : "aft", " at neutral, outboard face at |Y| ", fservo_y, " (X ", FS_O[0], ", Z ", FS_O[2],
           "), turned ", atan2(FS_EY[0], FS_EY[1]), " deg in plan to the swept axis; elevon = servo throw (1:1, +-", elevon_throw,
           " deg); clearance in the cavity: case ", fs_case_fit(), " mm, arm swing (+-", elevon_throw + 3, " deg, tip radius ", FS_RT, ") ",
           fs_arm_fit(), " mm, rod ", fs_rod_fit(), " mm; gap between the servos ", fs_mid_gap(), " mm, to the joiner's rear sleeve ",
           fs_joiner_gap(), " mm -> ",
           ok(min(fs_case_fit(), fs_arm_fit(), fs_rod_fit()) >= 0.2 && fs_mid_gap() >= 1 && fs_joiner_gap() >= 0.5)));
  echo(str("torque rods: ", torque_rod_d, " mm spring steel, ", FS_ROD_L, " mm each (", FS_ROD_M, " g): Z-bend through the servo arm hole (",
           FS_R, " mm crank), on the axis through a ", tb_txt(), " and the ", flap_end_gap, " mm end gap, glued ", torque_len,
           " mm into the printed tube on the axis in the ", DR_NAME, "'s inboard end (bore ", torque_rod_d + spar_clearance, " mm)"));
  echo(str("servo_tray block: under each servo between a flat seat and the cavity floor", FS_TAB ? str(", lugs under the tabs (",
           servo_tabs[3], " mm pilot holes for the tab screws)") : "", ", ", FS_L, " x ", FS_W,
           " mm, ", min(fs_mh()), " .. ", max(fs_mh()), " mm high, ~", fs_mount_m(), ST_SCR ? " g (screwed to the floor: servo_tray) -> " : " g (glued to the floor: servo_tray) -> ",
           ok(min(fs_mh()) >= 0.6, "TOO THIN")));
}

// horn drive: the servo in the pod's bay, the cut horn in the elevon
// skin left round the bay (local: corners and edge midpoints of the case section + clearance, along the case) and round the
// dome's bore; the case's section at the bay's inboard start in the cavity (the servo slides out from there)
function fs_skin(q) = let(p = fs2a(q)) min(b_up(p[0], p[1]) - p[2], p[2] - b_lo(p[0], p[1]));
FS_BAY_SKIN = FS_HO ? min([for (x = [FS_X0, FS_CX, FS_X1], y = [-FS_W, -FS_W/2, 0], z = [-FS_BH, FS_BH]) fs_skin([x, y, z])]) : 0;
FS_DOME_SKIN = FS_HO ? min([for (a = [0:30:330], y = [0, servo_dome[1], (bw - 0.3 - FS_O[1])/FS_EY[1]]) fs_skin([FS_ROD_BR*cos(a), y, FS_ROD_BR*sin(a)])]) : 0;
FS_IN_FIT = FS_HO ? min([for (x = [FS_X0, FS_CX, FS_X1], z = [-FS_BH, FS_BH]) fs_clr([x, FS_BY0 + 0.5, z])]) : 0;
module fs_ho_report() {
  echo(str("fuselage servos, horn drive (servo ", servo_size, ", ", servo_mass, " g, tabs cut off): lying in a bay of body_tail's pod, output shaft ON the hinge axis, case ",
           fservo_case_aft ? "aft" : "ahead", " of the shaft, case top at |Y| ", FS_O[1], " (X ", FS_O[0], ", Z ", FS_O[2], "), turned ", atan2(FS_EY[0], FS_EY[1]),
           " deg in plan to the swept axis; the stock horn on the spline, cut to the ", DR_NAME, "'s root profile and glued into its slot: 1:1, +-", elevon_throw,
           " deg, no rod, crank or pushrod. Gap between the servos ", fs_mid_gap(), " mm, to the joiner's rear sleeve ", fs_joiner_gap(), " mm; the case at the bay's inboard start (|Y| ",
           fs2a([0, FS_BY0, 0])[1], ") clears the cavity by ", FS_IN_FIT, " mm (it goes in through the hatch and slides outboard along the axis) -> ",
           ok(fs_mid_gap() >= 1 && fs_joiner_gap() >= 0.5 && FS_IN_FIT >= 0)));
  echo(str("servo pod (each side): the fuselage raised to +-", FS_PH, " mm about the hinge axis over the bay (case + ", servo_clear, " mm + a ", FS_PS,
           " mm skin), fairings ", fservo_pod_fair[0]*FS_PH, " mm ahead / ", fservo_pod_fair[1]*FS_PH, " mm behind; skin left round the bay ", FS_BAY_SKIN,
           " mm, round the dome's bore ", FS_DOME_SKIN, " mm; end wall between the case top and the root face ", bw - FS_O[1], " mm (the case top rests on it); dome bore ",
           2*FS_ROD_BR, " mm (V, capped at the face: cut the cap off) -> ", ok(FS_BAY_SKIN >= 2*body_lw && FS_DOME_SKIN >= 2*body_lw && bw - FS_O[1] >= servo_dome[1] + 0.5, "TOO THIN")));
  echo(str("cut servo horn (each side): hub ", servo_arm_w, " mm on the spline (screw), plate ", servo_arm[1], " mm from ", servo_shaft[1],
           " mm above the case top: cut it to the ", DR_NAME, "'s root profile less ", HS_SKIN, " mm skins - ", HS_H, " mm high at the hub, ", HS_H1, " mm at the arm's end ",
           servo_arm[0], " mm aft of the axis (the slot is 0.2 mm larger; nothing forward of the axis beyond the nose); the plate is square to the swept axis, so it is ",
           HS_IN[0], " mm inside the ", DR_NAME, "'s inboard end at the hub and ", HS_IN[1], " mm at the arm's end (the rest in the ", DR_S0,
           " mm end gap). The slot is open toward the inboard end (the horn slides in as the wing goes onto the spar rods, the ", DR_NAME,
           " at neutral) and forward through the nose; glue the horn in with epoxy after a dry fit -> ", ok(HS_H >= 1 && HS_H1 >= 0.6 && HS_IN[1] >= 0.2, "THIN")));
}

// coaxial drive: the servo shaft, the coupler and the rod on the hinge axis
module fs_co_report() {
  echo(str("fuselage servos, coaxial drive (servo ", servo_size, ", ", servo_mass, " g): lying flat in the cavity, output shaft ON the hinge axis, case ",
           fservo_case_aft ? "aft" : "ahead", " of the shaft, outboard face at |Y| ", fservo_y, " (X ", FS_O[0], ", Z ", FS_O[2],
           "), turned ", atan2(FS_EY[0], FS_EY[1]), " deg in plan to the swept axis; the servo turns the ", DR_NAME, " directly about its axis (1:1, +-",
           elevon_throw, " deg): no arm swing, crank or pushrod; clearance in the cavity: case ", fs_case_fit(), " mm, coupler (", coupler_d, " mm, any angle) ",
           fs_arm_fit(), " mm, rod ", fs_rod_fit(), " mm; gap between the servos ", fs_mid_gap(), " mm, to the joiner's rear sleeve ", fs_joiner_gap(), " mm -> ",
           ok(min(fs_case_fit(), fs_arm_fit(), fs_rod_fit()) >= 0.2 && fs_mid_gap() >= 1 && fs_joiner_gap() >= 0.5)));
  echo(str("servo_coupler (2, PLA, solid, printed standing on its rod end): ", coupler_d, " mm x ", CP_L, " mm on the axis (|Y| ", fs2a([0, CP_Y0, 0])[1], " .. ",
           fs2a([0, CP_Y1, 0])[1], ", ~", CP_M, " g): cut a stock double arm to +-", CP_STUB, " mm from the shaft (", CP_BW, " mm wide), screw it onto the spline and glue it into the coupler's pocket (",
           CP_PK, " mm deep, ", CP_SH, " mm recess for the screw head); the rod is glued ", coupler_rod, " mm into its blind bore (", torque_rod_d + 0.15, " mm)"));
  echo(str("torque rods (the servo shafts' extension): ", torque_rod_d, " mm spring steel, straight, ", FS_ROD_L, " mm each (", FS_ROD_M, " g): from the coupler on the axis through a ",
           tb_txt(), " and the ", flap_end_gap, " mm end gap, glued ", torque_len, " mm into the printed tube on the axis in the ", DR_NAME, "'s inboard end (bore ",
           torque_rod_d + spar_clearance, " mm)"));
  echo(str("servo_tray block: under each servo between a flat seat and the cavity floor", FS_TAB ? str(", lugs under the tabs (",
           servo_tabs[3], " mm pilot holes for the tab screws)") : "", ", ", FS_L, " x ", FS_W,
           " mm, ", min(fs_mh()), " .. ", max(fs_mh()), " mm high, ~", fs_mount_m(), " g (screwed to the floor: servo_tray; fit it with the servo, coupler and rod in place, the ",
           DR_NAME, " at neutral) -> ", ok(min(fs_mh()) >= 0.6, "TOO THIN")));
}


// ---------------------------------------------------------------------
//  Pushrod drive: the servo's height, the arm and pushrod, fits, the servo mount
// ---------------------------------------------------------------------
// the case hangs FP_GAP above the highest floor under it (plus the tabs' rails)
FP_GAP = 0.6;
FP_ZB = !FS_PR ? 0 : let(b = FP_BOX) max([for (i = [0:6], j = [0:4]) let(x = lerp(b[0][0], b[0][1], i/6), y = lerp(b[1][0], b[1][1], j/4))
                                    cav_floor(x, y)]) + FP_GAP;
FP_ZT = FP_ZB + FS_W;                                                       // case top
FP_SH = [fservo_x, fservo_yc, FP_ZT];                                       // shaft (at the case top)
FP_ZA = FP_ZT + FS_YA;                                                      // arm plane
FP_ARM = [fservo_x, fservo_yc + FP_AD*FS_R, FP_ZA];                         // arm tip (pushrod eye) at neutral
function fp_rod_pt(t) = FP_ARM + t*(FP_C - FP_ARM);
FP_RL = norm(FP_C - FP_ARM);                                                // pushrod length (eye to eye)
// tabs (servo_tabs): plates at both case ends, their underside FP_ZT - servo_tabs[2] - servo_tabs[1]
FP_TZ = FP_ZT - servo_tabs[2] - servo_tabs[1];
function fp_clr(p, r = 0) = min(cav_ceil(p[0], abs(p[1])) - p[2] - r, p[2] - cav_floor(p[0], abs(p[1])) - r, cav_a(p[0]) - abs(p[1]) - r);
// clearance: the case (and tabs), the arm swept over +-(throw + 3) with its hub, the crank, the rod, the pushrod
function fp_case_fit() = let(b = FP_BOX, xs = FS_TAB ? FP_TX : b[0])
  min([for (x = [xs[0], (xs[0] + xs[1])/2, xs[1]], y = [b[1][0], fservo_yc, b[1][1]], z = [FP_ZB, FP_ZT]) fp_clr([x, y, z])]);
function fp_arm_fit() = min(concat([for (a = [-FP_TH:3:FP_TH], dz = [-servo_arm[1]/2, servo_arm[1]/2])
                                      fp_clr(FP_SH + [FS_RT*sin(a), FP_AD*FS_RT*cos(a), FS_YA + dz])],
                                   [for (a = [0:45:315]) fp_clr(FP_SH + [servo_arm_w/2*cos(a), servo_arm_w/2*sin(a), FS_YA + servo_arm[1]/2])]));
function fp_crank_fit() = min([for (a = [-FP_TH:3:FP_TH], y = [-3, 0]) fs_clr([(FS_R + 1)*sin(a), y, (FS_R + 1)*cos(a)])]);
function fp_rod_fit() = min([for (k = [0:10]) let(y = lerp(0, (FS_YB - FS_O[1])/FS_EY[1], k/10)) fs_clr([0, y, 0], torque_rod_d/2)]);
function fp_push_fit() = min([for (i = [0:40]) let(p = fp_rod_pt(i/40), r = pushrod_d/2 + 0.5)
                               min(fp_clr(p, r), p[0] >= JOINER_X0 - 3 && p[0] <= JOINER_X1 + 3 ? p[2] - JOINER_T - r : 99)]);
function fp_joiner_gap() = JOINER_X0 - max(FP_BOX[0][1], FS_TAB ? FP_TX[1] : 0, fservo_x + FS_RT);
function fp_bot(x, y) = SS_ON ? min(cav_floor(x, y) + 0.2, ss_floor(x, y) + servo_slot_clear) : cav_floor(x, y) + 0.2;
FP_MTOP = FS_TAB ? FP_TZ : FP_ZB;
FP_MH = [for (xs = FP_RAILS, x = xs, y = concat(FP_MY, [FP_BOX[1][0]])) FP_MTOP - (cav_floor(x, y) + 0.2)];
FP_WEB_H = [for (x = [FP_TX[0], FP_BOX[0][0], FP_BOX[0][1], FP_TX[1]], y = FP_WEB) FP_MTOP - (cav_floor(x, y) + 0.2)];
function fp_mount_m() = 1.24*(sumv([for (xs = FP_RAILS) (xs[1] - xs[0])*(FP_MY[1] - FP_MY[0])])*max(0.5, sumv(FP_MH)/len(FP_MH))
                              + (FS_TAB ? (FP_BOX[0][1] - FP_BOX[0][0] + 0.6)*(FP_WEB[1] - FP_WEB[0])*sumv(FP_WEB_H)/len(FP_WEB_H) : 0))/1000*0.6;
module fp_mount_ac() let(b = FP_BOX, my = FP_MY) difference() {
  union() {
    // (the bottom follows the floor + the glue gap; with servo_slot it drops into the slot as a key, servo_slot_clear above its floor)
    for (xs = FP_RAILS) height_slab(xs[0], xs[1], my[0], my[1], 8, 6, function(x, y) FP_MTOP, function(x, y) fp_bot(x, y));
    if (FS_TAB) height_slab(FP_RAILS[0][1] - 0.5, FP_RAILS[1][0] + 0.5, FP_WEB[0], FP_WEB[1], 32, 2,
                            function(x, y) FP_MTOP, function(x, y) fp_bot(x, y));
  }
  if (FS_TAB) for (x = [FP_TX[0] + (servo_tabs[0] - servo_size[0])/4, FP_TX[1] - (servo_tabs[0] - servo_size[0])/4])
    translate([x, fservo_yc, FP_MTOP - 8]) cylinder(h = 10, d = servo_tabs[3], $fn = 16);
}
module fp_mount_print(k) let(b = FP_BOX) mirror([0, k, 0]) translate([-FP_RAILS[0][0], -FP_MY[0], FP_MTOP]) mirror([0, 0, 1]) fp_mount_ac();
module fp_servo_ac() let(b = FP_BOX) {
  color("DimGray") translate([b[0][0] + servo_clear/2, b[1][0], FP_ZB]) cube([servo_size[0], FS_T, FS_W]);
  if (FS_TAB) color("DimGray") translate([FP_TX[0], b[1][0], FP_TZ]) cube([servo_tabs[0], FS_T, servo_tabs[1]]);
  color("Silver") translate(FP_SH) cylinder(h = FS_YA, d = 4.8, $fn = 20);
  color("White") hull() for (k = [0, 1]) translate(FP_SH + [0, k*FP_AD*FS_R, FS_YA - servo_arm[1]/2])
    cylinder(h = servo_arm[1], d = k == 0 ? servo_arm_w : 3.5, $fn = 20);
}
module fp_parts(ex = 0) both_sides() {
  translate([0, 0, ex*40]) fp_servo_ac();
  translate([0, 0, ex*15]) color("SeaGreen") fp_mount_ac();
  translate([0, 0, ex*40]) color("Black") hull() for (p = [FP_ARM, FP_C]) translate(p) sphere(d = pushrod_d, $fn = 10);
  translate([0, ex*60, 0]) multmatrix(M_FS) fs_rod_local();
  translate(ex*30*FS_EY) fs_bush_ac();
}
module fp_report() {
  echo(str("fuselage servos, pushrod drive (servo ", servo_size, ", ", servo_mass, " g): upright side by side ahead of the joiner, shaft at X ", fservo_x,
           ", case |Y| ", fservo_yc - FS_T/2, " .. ", fservo_yc + FS_T/2, ", Z ", FP_ZB, " .. ", FP_ZT, FS_TAB ? ", hanging by the tabs on the mount's rails" : "",
           "; arms (", FS_R, " mm, ", fservo_arm_in ? "inboard" : "outboard", " at neutral) in Z ", FP_ZA, "; torque rods cranked up ", FS_R,
           " mm at |Y| ", FP_YA, " (X ", FS_O[0], "): 1:1, +-", elevon_throw, " deg; pushrods ", pushrod_d, " mm, ", FP_RL, " mm eye to eye; clearance: cases ",
           fp_case_fit(), " mm, arms ", fp_arm_fit(), ", cranks ", fp_crank_fit(), ", rods ", fp_rod_fit(), ", pushrods ", fp_push_fit(),
           " (cavity, joiner top), between the servos ", fp_servo_gap(), ", to the joiner ", fp_joiner_gap(), " mm -> ",
           ok(min(fp_case_fit(), fp_arm_fit(), fp_crank_fit(), fp_rod_fit(), fp_push_fit()) >= 0.2 && fp_servo_gap() >= 1 && fp_joiner_gap() >= 1)));
  echo(str("torque rods: ", torque_rod_d, " mm spring steel, ", FS_ROD_L, " mm each (", FS_ROD_M, " g): crank up at |Y| ", FS_O[1], ", on the hinge axis through a ",
           tb_txt(), " and the ", flap_end_gap,
           " mm end gap, glued ", torque_len, " mm into the printed tube on the axis in the ", DR_NAME, "'s inboard end (bore ", torque_rod_d + spar_clearance, " mm)"));
  echo(str("servo_mount (2, PLA, printed on the flat top): ", FS_TAB ? str("two rails under the servo's tabs (", servo_tabs[3], " mm pilot holes for the tab screws), joined by a ",
           FP_WEB[1] - FP_WEB[0], " mm web along the case's inboard side (|Y| ", FP_WEB[0], " .. ", FP_WEB[1], FP_WEB[0] == 0 ? ": the two mounts meet at the centre line, glue them together" : "",
           ", web ", min(FP_WEB_H), " .. ", max(FP_WEB_H), " mm high)") : "a block under the case",
           SS_ON ? str("; its underside keys ", servo_slot, " mm deep into the servo slot in ", SS_NOSE ? "body_nose" : "body_tail", "'s cavity floor (X ", SS_X[0], " .. ", SS_X[1],
                       ", |Y| <= ", SS_W, ", 45 deg ends, ", servo_slot_clear, " mm clearance): both mounts drop into it side by side, located in X and Y") : "",
           ", ", min(FP_MH), " .. ", max(FP_MH), " mm high (floor to the tabs), ~", fp_mount_m(), " g; glue it to the cavity floor with the servo screwed on and the pushrod connected -> ",
           ok(min(FP_MH) >= 0.6 && (!FS_TAB || FP_WEB[1] - FP_WEB[0] >= 1.2), "TOO THIN")));
}

// ---------------------------------------------------------------------
//  Servo trays (direct, coaxial, horn drive): PLA, screwed to body_tail's cavity floor (removable servos)
// ---------------------------------------------------------------------
//  servo_tray_screw = [pilot d, clearance d, ear thickness]: M2 self-tapping screws from above through the tray's ears into
//  blind sockets in the cavity floor - a pilot hole into the ribbed floor with two reinforcing ring slits round it (their
//  double walls fuse into a solid ring the thread bites into, as at hatch_tail's screws), its footprint capped at 45 deg
//  along X (the floor prints standing nose up: a hole along Z is horizontal in the print).
//    direct, coaxial: the servo_mount's block between the seat and the floor, with lips round the case's lower part (it drops
//      in from above and is located in plan), a tunnel under the seat for a cable tie round the case, and an ear at each case
//      end on the floor (screwed).
//    horn: the servo slides outboard along the axis into the pod's bay; the tray is a plug that follows it into the bay's
//      inboard part (the bay's section, 0.15 mm clearance; the gable ahead of the case stays free for the lead) and holds the
//      case against the end wall, with a foot on the floor under the bay's mouth. The two mouths face each other close to the
//      centre line, so both feet reach forward to one socket on the centre line ahead of the plugs, their ears stacked
//      (right: on the floor, left: on top of it): one screw through both. Fit the right tray first.
ST_ON  = FS && !FS_PR;
// beside a drop bay (fservo_side): the trays are glued to the floor, not screwed - they stand on the steep side of the belly pod, where the ribs
// round a socket would start in mid-air, and a screwdriver does not reach them beside the slot (the servos stay removable)
ST_SCR = ST_ON && !FS_SIDE;
ST_T   = servo_tray_screw[2];
ST_ER  = 3.5;                                                    // ear half size
ST_LIP = 1.2;                                                    // lip wall
ST_LH  = FS_HO ? 0 : max(0, min(3, FS_T/2 - 2.5));               // lip height above the seat (clear of the shaft and the rod)
ST_YI  = -FS_W - 0.15;                                           // the case's inboard face (local y) + clearance
// sockets: pilot depth (2 lines of skin left under it), ring slits, slit-free radius
ST_RP  = servo_tray_screw[0]/2;
ST_SD  = max(1.5, min(5, body_wall - 2*body_lw - 0.3));
ST_PI  = body_lw + 0.3;
ST_RR  = [for (k = [1:2]) ST_RP + k*ST_PI];
ST_RB  = ST_RP + 3*ST_PI + body_lw;
// ears (local x, y) and their floor points (aircraft, right side)
ST_XE  = FS_HO ? FS_X0 - ST_ER - 1 : 0;                                       // horn: ahead of the plug
ST_YE  = FS_HO ? -(FS_O[1] + ST_XE*FS_EX[1])/FS_EY[1] : 0;                   // ... on the centre line
ST_EARS = !ST_ON ? [] : FS_HO ? [[ST_XE, ST_YE]]
        : [[(FS_TAB ? FS_TX0 : FS_X0 - ST_LIP) - ST_ER - 0.5, -FS_W/2], [(FS_TAB ? FS_TX1 : FS_X1 + ST_LIP) + ST_ER + 0.5, -FS_W/2]];
function st_pt(q) = let(p = fs2a([q[0], q[1], 0])) [p[0], p[1], cav_floor(p[0], abs(p[1]))];
ST_PTS = [for (q = ST_EARS) st_pt(q)];
function st_fz(x, y) = fs_floor_z(x, y) + 0.2;                 // tray underside (local z): 0.2 mm over the floor
// fits: the ears' corners in the cavity (floor up to the ear's top), the horn feet on their own side of the centre line
function st_ear_fit() = min([for (q = ST_EARS, dx = [-1, 1], dy = [-1, 1]) let(x = q[0] + dx*ST_ER, y = q[1] + dy*ST_ER)
                              min(fs_clr([x, y, st_fz(x, y) + (FS_HO ? 2 : 1)*ST_T + 0.1]), fs_clr([x, y, st_fz(x, y) + 0.05]))]);
// (horn) plug: the bay's section less 0.15 mm, from the case's inboard face to 2 mm inboard of the mouth (into the foot)
ST_PX = [FS_X0 + 0.15, FS_X1 - 0.15];
ST_PZ = [-FS_BH + 0.15, FS_BH - 0.15];
// (its inboard end kept 0.25 mm off the centre line: the two plugs' inboard corners would meet there)
ST_PY = [max(FS_BY0 - 2, (0.25 - FS_O[1] - max(ST_PX[0]*FS_EX[1], ST_PX[1]*FS_EX[1]) - max(ST_PZ[0]*FS_EZ[1], ST_PZ[1]*FS_EZ[1]))/FS_EY[1]), -FS_W - 0.05];
ST_FT = ST_PZ[0] + 2;                                             // foot top under the plug (local z): 2 mm into its bottom
// direct / coaxial
module st_tray_rd() difference() {
  union() {
    servo_mount_local();
    height_slab(FS_X0 - ST_LIP, FS_X1 + ST_LIP, ST_YI - ST_LIP, 0, 10, 8, function(x, y) -FS_T/2, function(x, y) st_fz(x, y));
    if (ST_LH > 0) translate([0, 0, -FS_T/2 - 0.01]) difference() {
      translate([FS_X0 - ST_LIP, ST_YI - ST_LIP, 0]) cube([FS_L + 2*ST_LIP, -ST_YI + 2*ST_LIP, ST_LH + 0.01]);
      translate([FS_X0, ST_YI, -1]) cube([FS_L, -ST_YI + 0.01, ST_LH + 2]);
      if (FS_TAB) for (xs = [[FS_TX0 - 1, FS_X0 + 0.01], [FS_X1 - 0.01, FS_TX1 + 1]]) translate([xs[0], ST_YI - 1, -1]) cube([xs[1] - xs[0], -ST_YI + 3, ST_LH + 2]);
    }
    for (k = [0, 1]) let(q = ST_EARS[k], xa = k == 0 ? q[0] - ST_ER : (FS_TAB ? FS_TX1 : FS_X1 + ST_LIP) - 0.01,
                                       xb = k == 0 ? (FS_TAB ? FS_TX0 : FS_X0 - ST_LIP) + 0.01 : q[0] + ST_ER)
      height_slab(xa, xb, q[1] - ST_ER, q[1] + ST_ER, 4, 4, function(x, y) st_fz(x, y) + ST_T, function(x, y) st_fz(x, y));
  }
  if (ST_SCR) for (q = ST_EARS) translate([q[0], q[1], -50]) cylinder(d = servo_tray_screw[1], h = 100, $fn = 16);
  if (min(fs_mh()) >= 3.5) translate([FS_CX - 2, ST_YI - ST_LIP - 1, -FS_T/2 - 3]) cube([4, -ST_YI + ST_LIP + 3, 1.6]);   // cable tie
}
// horn: right (layer 0, its ear on the floor) / left (layer 1, its ear on top), both built on the right side
module st_tray_ho(layer) let(q = ST_EARS[0], e0 = function(x, y) st_fz(x, y) + layer*(ST_T + 0.1),
                             top = function(x, y) max(ST_FT, st_fz(x, y) + 2*ST_T + 0.1)) difference() {
  union() {
    multmatrix(M_FS) translate([ST_PX[0], ST_PY[0], ST_PZ[0]]) cube([ST_PX[1] - ST_PX[0], ST_PY[1] - ST_PY[0], ST_PZ[1] - ST_PZ[0]]);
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
// in place (aircraft): sg = 1 right, -1 left (mirrored)
module st_tray_ac(sg = 1) if (ST_ON) mirror([0, sg < 0 ? 1 : 0, 0]) if (FS_HO) st_tray_ho(sg < 0 ? 1 : 0); else multmatrix(M_FS) st_tray_rd();
// print: direct / coaxial on its inboard face; horn on the plug's aft face (support under the left tray's ear)
M_FSI = [[FS_EX[0], FS_EX[1], FS_EX[2], -FS_EX*FS_O], [FS_EY[0], FS_EY[1], FS_EY[2], -FS_EY*FS_O], [FS_EZ[0], FS_EZ[1], FS_EZ[2], -FS_EZ*FS_O], [0, 0, 0, 1]];
module st_tray_print(sg = 1) mirror([sg < 0 ? 1 : 0, 0, 0])
  if (FS_HO) translate([0, 0, ST_PX[1]]) rotate([0, 90, 0]) multmatrix(M_FSI) st_tray_ho(sg < 0 ? 1 : 0);
  else translate([0, 0, -(ST_YI - ST_LIP)]) rotate([90, 0, 0]) st_tray_rd();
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
// drop bay: the servos' mounts beside the slot (the payload falls between them). Plan gap of a point [X, |Y|] to the slot
// through the floor, the least of the mounts' footprints
function fs_slot_gap(p) = p[0] < DR_X0 ? DR_X0 - p[0] : p[0] > DR_X1 ? p[0] - DR_X1 : abs(p[1]) - dr_wi(p[0]);
FS_SLOT = !(FS && DR_ON) ? 99 : min([for (p = FS_PR ? [for (xs = FP_RAILS, u = [0:0.25:1], y = concat(FP_MY, FP_WEB)) [lerp(xs[0], xs[1], u), y]]
    : concat([for (q = ST_EARS, dx = [-1, 1], dy = [-1, 1]) fs2a([q[0] + dx*ST_ER, q[1] + dy*ST_ER, 0])],
             FS_HO ? [] : [for (u = [0:0.1:1], y = [ST_YI - ST_LIP, 0]) fs2a([lerp(FS_X0 - ST_LIP, FS_X1 + ST_LIP, u), y, 0])])) fs_slot_gap(p)]);
module fs_slot_report() if (FS && DR_ON)
  echo(str("fuselage servos beside the drop bay: ", FS_PR ? "servo_mounts" : "servo_trays", " ", FS_SLOT, " mm clear of the slot (the payload falls between them)",
           FS_SLOT >= 1 ? " -> OK" : " -> DOES NOT FIT: OVERLAPS THE SLOT (move the servos outboard: fservo_y)",
           "; glue them to the floor and reach the servos through the open door, without the payload"));
module st_report() if (ST_ON)
  echo(str("servo_tray (2, PLA, 20 % infill): ", FS_HO ? str("a plug in the bay behind each servo (", ST_PX[1] - ST_PX[0], " x ", ST_PZ[1] - ST_PZ[0], " mm, ", ST_PY[1] - ST_PY[0],
             " mm long, 0.15 mm clearance; the gable ahead of the case stays free for the lead) holding the case against the end wall, its foot on the floor; both feet reach to one M2 screw on the centre line at X ",
             ST_PTS[0][0], " (ears stacked: fit the right tray first, the left one's ear on top of it)")
           : str("the block under each servo (seat to floor) with ", ST_LH, " mm lips round the case (dropped in from above)", min(fs_mh()) >= 3.5 ? ", a cable-tie tunnel under the seat" : "",
                 ", two ears on the floor at the case ends (X ", [for (p = ST_PTS) p[0]], ", |Y| ", [for (p = ST_PTS) p[1]], ")"),
           !ST_SCR ? str("; glued to the cavity floor", drop_bay ? "" : " with the servos, before body_end closes the fuselage", "; ears ", ST_T, " mm, ear clearance in the cavity ", st_ear_fit(), " mm -> ", ok(st_ear_fit() >= 0, "TIGHT")) :
           str("; ", len(ST_PTS)*(FS_HO ? 1 : 2), " M2 x ", FS_HO ? 8 : 6, " self-tapping screws (clearance ", servo_tray_screw[1], " mm) into sockets in the cavity floor (pilot ", servo_tray_screw[0], " mm, ", ST_SD,
           " mm deep, 2 reinforcing ring slits); ears ", ST_T, " mm, ear clearance in the cavity ", st_ear_fit(), " mm -> ", ok(st_ear_fit() >= 0 && ST_SD >= 2, "TIGHT"))));
