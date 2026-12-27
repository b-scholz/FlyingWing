// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Parts: the wing part table and print_part() (every printable part in its print orientation)
// =====================================================================

// ---------------------------------------------------------------------
//  Wing parts of one side (all vase, printed on their inboard end): [name, inboard station, top station in
//  print (incl. the sleeve), section: "f" airfoil, "w" ending in the hinge face, "c" control surface]. The
//  design report's print checks, print_part() and tools/check_parts.py (PARTS echo) use this table.
// ---------------------------------------------------------------------
WING_PARTS = let(R = function(k) sec_face(k) ? "w" : "f") two_sec
  ? concat([["root", 0, s1 + SL_H, R(0)], ["outer", s2, winglet ? S + SL_H : S, "w"]],
           EL_TWO ? [["elevon", EL_S0, EL_SM + SL_H, "c"], ["elevon_tip", EL_SM, EL_S1, "c"]] : [["elevon", EL_S0, EL_S1, "c"]])
  : concat([["root", 0, s1 + SL_H, R(0)]], [for (k = [0:mid_count - 1]) [mid_name(k), mid_s(k), mid_s(k + 1) + SL_H, R(k + 1)]],
           [["flap", s2, s3 + SL_H, "w"], ["tip", s3, winglet ? S + SL_H : S, "w"], ["elevon", EL_S0, EL_SM + SL_H, "c"], ["elevon_tip", EL_SM, EL_S1, "c"]],
           [for (j = [0:FP_N - 1]) [fp_name(j), FP_J[j], FP_J[j + 1] + (j < FP_N - 1 ? SL_H : 0), "c"]]);
function wing_part(p) = [for (w = WING_PARTS) if (w[0] == p) w][0];
function is_wing_part(p) = !is_undef(wing_part(p));
// the section ring of a part kind at s
function part_ring(kind, s) = kind == "c" ? elevon_ring(s) : kind == "w" ? wing_ring(s) : foil_ring(s);
// every printable part of the design: [name, sided]
ALL_PARTS = concat([for (w = WING_PARTS) [w[0], true]],
                   winglet ? [["winglet_root", true], ["winglet", true]] : [],
                   FS ? concat([[FS_PR ? "servo_mount" : "servo_tray", true]], FS_CO ? [["servo_coupler", true]] : []) : [], WS ? [["servo_box", true], ["servo_cover", true], ["servo_horn", true]] : [],
                   [["hinges", false], ["body_nose", false], ["body_tail", false], ["body_end", false], ["hatch_nose", false], ["hatch_tail", false]],
                   drop_bay ? [["drop_door", false]] : [], cam_mount ? [["cam_mount", true]] : [],
                   motor ? [["motor_mount", false]] : [], fin ? [["fin", false]] : [], [["joiner", true], ["joiner_base", false]], len(JC_K) ? [["joiner_collar", true]] : []);

// the wing part p in the panel frame (left wing)
module wing_part_model(p) {
  if (p == "root") root_section();
  else if (p == "flap" || p == "outer") flap_section();
  else if (p == "tip") tip_section();
  else if (p == "elevon") { if (EL_TWO) elevon_in_section(); else elevon_single_section(); }
  else if (p == "elevon_tip") elevon_tip_section();
  else {
    for (k = [0:mid_count - 1]) if (p == mid_name(k)) mid_section(k);
    for (j = [0:max(0, FP_N - 1)]) if (flaperon && p == fp_name(j)) flaperon_part(j);
  }
}

// ---------------------------------------------------------------------
//  Print placement: the left part as modelled, the right one mirrored; the fuselage parts upright
// ---------------------------------------------------------------------
module chiral() { if (side == "right") mirror([1, 0, 0]) children(); else children(); }
// fuselage parts, both nose up (print Z = -X): body_nose on its joint face, body_tail on its base
module body_print(X0) multmatrix([[0, -1, 0, 0], [0, 0, 1, 0], [-1, 0, 0, X0], [0, 0, 0, 1]]) children();
// ... and tail up (print Z = X - X0): hatch_tail on its split face
module body_print_up(X0) multmatrix([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, -X0], [0, 0, 0, 1]]) children();

// ---------------------------------------------------------------------
//  Part selection: every printable part in its print orientation
// ---------------------------------------------------------------------
module print_part(p) {
  if      (p == "assembly")    assembly();
  else if (p == "exploded")    exploded();
  else if (p == "exploded_flap") exploded_flap();
  else if (is_wing_part(p))    let(w = wing_part(p)) chiral() translate([0, 0, -w[1]]) wing_part_model(p);   // on its inboard end
  else if (p == "hinges")      tpu_hinges_print();
  else if (p == "winglet_root" && winglet) chiral() translate([0, 0, -S]) winglet_root();   // on its root face (joint at S)
  else if (p == "winglet" && winglet) chiral() multmatrix(WL_MPR) winglet_part();         // on its flat tip, joint end up
  else if (p == "body_nose")   body_print(body_split) body_nose();
  else if (p == "body_tail")   body_print(tail_x) body_tail();
  else if (p == "hatch_nose")  body_print(hatch_split - 0.1) hatch_nose_ac();      // split face (aft end) down
  else if (p == "hatch_tail")  body_print_up(hatch_split + 0.1) hatch_tail_ac();   // split face (front end) down
  else if (p == "cam_mount" && cam_mount) chiral() translate([0, 0, CAM_Y1]) rotate([90, 0, 0]) cam_half();   // on its cheek
  else if (p == "drop_door" && drop_bay) body_print(DR_XS[1]) drop_door_ac();      // flat aft end down, front point up
  else if (p == "body_end")    body_print(CONE_X2) body_end();                    // round end (glider: the blunt tip's flat end) down, ledge up
  else if (p == "fin")         rotate([0, atan(FG_B), 0]) translate([-FIN_XLE, 0, -FG_A]) fin_ac();   // on its flat bottom plane
  else if (p == "motor_mount" && motor) translate([0, 0, mount_sleeve + mount_t]) rotate([180, 0, 0]) motor_mount_local();
  else if (p == "joiner")      translate([0, 0, JOINER_T]) rotate([180, 0, 0]) joiner_half(side == "left" ? -1 : 1);   // flat top down
  else if (p == "joiner_collar") joiner_collars_print(side == "left" ? -1 : 1);                                  // standing on the mouth faces
  else if (p == "joiner_base") translate([0, 0, JB_ZT]) rotate([180, 0, 0]) joiner_base();                      // flat top down
  else if (p == "servo_coupler" && FS_CO) chiral() servo_coupler_local();                // on its rod end, pocket up
  else if (p == "servo_mount" && FS_PR) fp_mount_print(side == "left" ? 1 : 0);   // flat top down
  else if (p == "servo_tray" && ST_ON) st_tray_print(side == "left" ? -1 : 1);   // direct / coaxial: inboard face down; horn: the plug's aft face down
  else if (p == "servo_box")   chiral() servo_box_local();
  else if (p == "servo_cover") chiral() translate([0, 0, servo_diag && servo_bulge > 0 ? SV_PZ1 : 0]) rotate([180, 0, 0]) servo_cover_local();   // pod: rim down
  else if (p == "servo_horn")  chiral() translate([0, 0, -(SV_YA - 0.8)]) rotate([90, 0, 0]) servo_horn_local();
}

