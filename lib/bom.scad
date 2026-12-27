// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Bill of materials: the bought parts of one aircraft (echo "BOM|item|qty|spec|use"; tools/make_report.py
//  renders them as a table). The printed parts are the part list (lib/parts.scad, PARTS).
// =====================================================================
function bom_mm(L, step = 5) = ceil(L/step)*step;               // cut length, rounded up
// carbon rod from the centre line (joiner) to its end, one per side
function bom_spar_len(i) = norm(spar_pt_ac(i, spar_end_s(i)) - joiner_p0(i));
module bom(item, qty, spec, use) echo(str("BOM|", item, "|", qty, "|", spec, "|", use));
module report_bom() {
  bom("carbon main spar", 2, str(main_spar_d, " mm (", main_spar_gpm, " g/m), ", bom_mm(bom_spar_len(0)), " mm each"), str("centre line to s = ", main_spar_end));
  bom("carbon rear spar", 2, str(rear_spar_d, " mm (", rear_spar_gpm, " g/m), ", bom_mm(bom_spar_len(1)), " mm each"), str("centre line to s = ", rear_spar_end));
  if (FS_HO) {
    bom("fuselage servo", 2, str(servo_size[0], " x ", servo_size[1], " x ", servo_size[2], " mm (SG90 class), ", servo_mass, " g, mounting tabs cut off"),
        str("in the servo bay of body_tail's pod, shaft on the hinge axis, case top against the end wall behind the root face"));
    bom("servo horn", 2, str("the servo's stock horn, cut to the elevon root: ", HS_H, " mm high at the hub, ", servo_arm[0], " mm arm, ", servo_arm[1], " mm thick"),
        str("on the spline (screw), glued into the slot in the ", DR_NAME, "'s inboard end"));
  }
  if (FS_RD) {
    bom("torque rod", 2, str(torque_rod_d, " mm spring steel wire, ", bom_mm(FS_ROD_L + 10), FS_CO ? " mm (straight)" : " mm (bent as in the drive view)"),
        str("fuselage servo -> ", DR_NAME, " (on the hinge axis, glued ", torque_len, " mm into its tube)"));
    if (TB_ON) bom("torque rod bushing", 2, str("brass tube ", torque_bush[0], " x ", torque_bush[1], " mm (inner), ", TB_L, " mm long"),
        TB_Y1 < bw - 0.01 ? str("glued into its seat in body_tail's side wall from the cavity side (drill the seat's ", TB_SKIN, " mm skin open with a ", torque_bush[0], " mm drill; before the tail cone goes on)")
                                     : "glued into the bearing bore of body_tail's side wall, flush with the root face");
    bom("fuselage servo", 2, str(servo_size[0], " x ", servo_size[1], " x ", servo_size[2], " mm, ", servo_mass, " g"), str("drives the ", DR_NAME, "s"));
    if (FS_PR) bom("pushrod", 2, str(pushrod_d, " mm steel wire, ", bom_mm(FP_RL + 12), " mm (", FP_RL, " mm eye to eye, Z-bends)"), "servo arm -> torque rod crank");
    if (ST_SCR) bom("servo tray screw", FS_HO ? 1 : 4, str("M2 x ", FS_HO ? 8 : 6, " self-tapping"), FS_HO ? "both servo_trays' stacked ears -> socket in body_tail's floor" : "servo_tray ears -> sockets in body_tail's floor");
    if (FS_TAB) bom("servo tab screw", 4, str("M", servo_tabs[3] + 0.4, " self-tapping (the servo's)"), "servo tabs -> servo_mount rails");
  }
  if (WS) {
    bom("wing servo", 2, str(servo_size[0], " x ", servo_size[1], " x ", servo_size[2], " mm, ", servo_mass, " g"), "in the flap section's bay, drives the elevon");
    bom("elevon pushrod", 2, str("1 mm steel wire, ", bom_mm(sv_pushrod() + 12), " mm (Z-bends)"), "servo arm -> servo_horn (middle hole)");
    if (servo_diag) bom("servo cover screw", 2*len(SV_SCR), "M2 x 8 countersunk self-tapping", "servo_cover -> tray posts");
    bom("servo extension lead", 2, str(bom_mm(servo_cell()[1] + bw + 100, 50), " mm"), "wing servo -> fuselage (cable corridor, side-wall bore)");
  }
  if (EL_PIN) bom("elevon joint pin", 2*(EL_N - 1), str(elevon_pin[0], " mm steel wire, ", 2*elevon_pin[1], " mm"),
      str(EL_N > 2 ? "joins the elevon parts" : "joins elevon and elevon_tip", " on the hinge axis (glued ", elevon_pin[1], " mm into each part's tube)"));
  bom("TPU hinge", 2*HS_N, "printed (part hinges, TPU 95A)", "control surfaces");
  for (j = [0, 1]) if (AR_ON && ar_on(j))
    bom(str("alignment rod (", ["nose / tail", "tail / cone"][j], " joint)"), 2, str(align_rod[0], " mm carbon or steel, ", AR_L[j][0] + AR_L[j][1] - 1, " mm"),
        str(["body_nose / body_tail", "body_tail / body_end"][j], " side-wall channels, glued into one part"));
  bom("fuselage joint screw", len(LG_SCREWS), "M2 x 12 self-tapping", "body_nose -> body_tail ledge");
  bom("joiner screw", len(JS_P), str("M2 x ", JS_L, " self-tapping"), "joiner halves -> joiner_base");
  if (cam_mount) {
    bom("FPV camera", 1, str(CAM_S, " mm class (", CAM_S, " x ", CAM_S, " x ", CAM_D, " mm, ", cam_mass, " g incl. lead), M2 side screws"), "cam_mount on hatch_nose");
    bom("camera screw", 2, "M2 x 5 (the camera's own)", "cam_mount cheeks");
  }
  if (drop_bay) {
    bom("drop door magnet", 4*len(DR_MAGS), str(hatch_magnet[0], " x ", hatch_magnet[1], " mm disc (mind the polarity)"), "drop door and seat");
    if (payload[0] > 0) bom("payload", 1, str(payload_size[0], " x ", payload_size[1], " mm, ", payload[0], " g (500 ml bottle)"),
        "drop bay: hangs from the release in a strap / net, rests on the door");
    bom("payload release", 1, "9 g servo with a release pin (or a commercial RC drop module) + strap", "cavity ceiling over the bay (on the joiner)");
  }
  bom("hatch magnet", 4*len(HT_MAGS), str(hatch_magnet[0], " x ", hatch_magnet[1], " mm disc (mind the polarity)"), "hatch_nose and seat");
  bom("hatch screw", 2*len(HT_SCR), str("M2 x ", HSC_L, " countersunk self-tapping"), str("hatch_tail -> sockets in the seat (drill the markers ", hatch_screw[1], " mm)"));
  if (motor) {
    bom("motor", 1, str(motor_kv, " kV, ", motor_mass, " g (incl. prop and adapter)"), "on motor_mount");
    bom("folding prop", 1, str(round(prop_d/25.4), " x ", prop_pitch, " in"), "pusher");
    bom("heat-set insert", 4, "M3", "motor_mount");
    bom("ESC", 1, str(esc_mass, " g"), "aft compartment");
  } else bom("BEC / switch", 1, str(esc_mass, " g"), "receiver and servo supply");
  bom("battery", 1, str(battery_cells, "S, ", battery_mass, " g, ", battery_size[0], " x ", battery_size[1], " x ", battery_size[2], " mm"), "battery bay");
  bom("receiver", 1, str(rx_mass, " g"), "aft compartment");
  if (fc_mass > 0) bom("flight controller", 1, str(fc_mass, " g"), "on the joiner plate");
  if (tail_ballast[0] > 0) bom("ballast", 1, str(tail_ballast[0], " g lead"), str(tail_ballast[1] < 0 ? "nose, X " : "tail cone, X ", tail_ballast[1]));
  bom("epoxy", 1, "30 min", "section joints, joiner, bushings, root faces");
}
