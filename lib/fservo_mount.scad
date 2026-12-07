// =====================================================================
//  Fuselage servos in the cavity: heights, fits, servo mounts, torque rod bushing, report
// =====================================================================
//  The part of the fuselage servo drive that needs the fuselage cavity (lib/fuselage.scad: cav_floor,
//  cav_ceil, cav_a; lib/body.scad: the bushing's seat TB_*, the servo slot SS_*) and the spar joiner (JOINER_*).
//  Geometry of the drive itself: fservo.scad. Exploded drive view: exploded_drive.scad.
//  Each servo sits on a servo_mount glued to the cavity floor:
//    direct   a block between a flat seat (the servo's underside) and the floor, lugs under the tabs;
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
module fs_bush_ac() if (TB_ON) let(a = fs_ax(TB_OPEN ? TB_Y0 : TB_Y0 + TB_SKIN), b = fs_ax(TB_Y1)) color("Goldenrod")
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
// (the arm turns 1:1 with the elevon: +-(elevon_throw + 3) deg)
function fs_arm_fit()  = min([for (a = [-elevon_throw - 3:3:elevon_throw + 3], y = [FS_YA - servo_arm[1]/2, FS_YA + servo_arm[1]/2])
                              fs_clr([FS_AD*FS_RT*cos(a), y, FS_RT*sin(a)])]);
function fs_rod_fit()  = min([for (k = [0:10]) let(y = lerp(FS_Y1, (FS_YB - FS_O[1])/FS_EY[1], k/10)) fs_clr([0, y, 0], torque_rod_d/2)]);
// gap between the two servos at the centre line, and to the rear spar sleeve of the joiner (ahead of the case)
function fs_mid_gap()  = 2*min([for (x = [FS_X0, FS_X1], z = [-FS_T/2, FS_T/2]) fs2a([x, -FS_W, z])[1]]);
function fs_joiner_gap() = min([for (y = [-FS_W, -FS_W/2, FS_TY1], z = [-FS_T/2, FS_T/2]) let(p = fs2a([FS_TX0, y, z]))
                                 p[0] - (spar_pt_ac(1, p[1] - bw)[0] + (rear_spar_d + 4)/2)]);
// mount: seat (z = -T/2) down to the cavity floor + glue gap, over the case footprint (local z of the floor)
function fs_floor_z(x, y) = let(p = fs2a([x, y, 0])) (cav_floor(p[0], p[1]) - p[2])/FS_EZ[2];
function fs_mh() = [for (x = [FS_X0, FS_CX, FS_X1], y = [-FS_W, -FS_W/2, 0]) -FS_T/2 - (fs_floor_z(x, y) + 0.2)];   // block heights
function fs_mount_m() = FS_PR ? fp_mount_m() : 1.24*(FS_L*FS_W*max(0.5, sumv(fs_mh())/9)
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
module fs_parts(ex = 0) if (FS_PR) fp_parts(ex); else if (FS) both_sides() {
  multmatrix(M_FS) {
    translate([0, -ex*25, ex*40]) fs_servo_local();
    translate([0, -ex*25, -ex*20]) color("SeaGreen") servo_mount_local();
    translate([0, ex*60, 0]) fs_rod_local();
  }
  translate(ex*30*FS_EY) fs_bush_ac();
}

module fs_report() if (FS_PR) fp_report(); else if (FS) {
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
  echo(str("servo_mount (2, PLA): block under each servo between a flat seat and the cavity floor", FS_TAB ? str(", lugs under the tabs (",
           servo_tabs[3], " mm pilot holes for the tab screws), printed on its inboard face") : " (printed on the seat)", ", ", FS_L, " x ", FS_W,
           " mm, ", min(fs_mh()), " .. ", max(fs_mh()), " mm high, ~", fs_mount_m(), " g; glue it to the floor with the servo and rod in place -> ",
           ok(min(fs_mh()) >= 0.6, "TOO THIN")));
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
