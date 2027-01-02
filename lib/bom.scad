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
  if (FS) {
    bom("fuselage servo", 2, str(FSV_SIZE[0], " x ", FSV_SIZE[1], " x ", FSV_SIZE[2], " mm (SG90 class), ", FSV_MASS, " g, with its mounting tabs and its two self-tapping screws"),
        str("screwed into servo_cradle in the bay of body_tail's pod, shaft on the hinge axis, case top against the end wall behind the root face"));
    bom("servo horn", 2, str("the servo's stock horn, cut to the ", DR_NAME, "'s root: ", HS_H, " mm high at the hub, ", FSV_ARM[0], " mm arm, ", FSV_ARM[1], " mm thick"),
        str("on the spline (screw), glued into the slot in the ", DR_NAME, "'s inboard end"));
    bom("servo cradle screw", 4, str("M2 x ", ST_L, " self-tapping"), str(ST_UP ? "servo_cradle's ear" : "servo_foot", " (two each side) -> sockets in body_tail's cavity ", ST_UP ? "ceiling" : "floor"));
  }
  if (WS) {
    bom("wing servo", 2, str(servo_size[0], " x ", servo_size[1], " x ", servo_size[2], " mm, ", servo_mass, " g"), "in the flap section's bay, drives the elevon");
    bom("elevon pushrod", 2, str("1 mm steel wire, ", bom_mm(sv_pushrod() + 12), " mm (Z-bends)"), "servo arm -> servo_horn (middle hole)");
    if (servo_diag) bom("servo cover screw", 2*len(SV_SCR), "M2 x 8 countersunk self-tapping", "servo_cover -> tray posts");
    bom("servo extension lead", 2, str(bom_mm(servo_cell()[1] + bw + 100, 50), " mm"), "wing servo -> fuselage (cable corridor, side-wall bore)");
  }
  if (!FREE) {
  if (EL_PIN) bom("elevon joint pin", 2*(EL_N - 1), str(elevon_pin[0], " mm steel wire, ", 2*elevon_pin[1], " mm"),
      str(EL_N > 2 ? "joins the elevon parts" : "joins elevon and elevon_tip", " on the hinge axis (glued ", elevon_pin[1], " mm into each part's tube)"));
  bom("TPU hinge", 2*HS_N, "printed (part hinges, TPU 95A)", "control surfaces");
  }
  for (j = AR_J) if (AR_ON && ar_on(j))
    bom(str("alignment rod (", [BM_ON ? "mid / tail" : "nose / tail", "tail / cone", "nose / mid"][j], " joint)"), 2, str(align_rod[0], " mm carbon or steel, ", AR_L[j][0] + AR_L[j][1] - 1, " mm"),
        str([BM_ON ? "body_mid / body_tail" : "body_nose / body_tail", "body_tail / body_end", "body_nose / body_mid"][j], " side-wall channels, glued into one part"));
  bom("fuselage joint screw", len(LG_SCREWS), "M2 x 12 self-tapping", BM_ON ? "body_nose -> body_mid ledge, body_mid -> body_tail ledge" : "body_nose -> body_tail ledge");
  bom("joiner screw", len(JS_P), str("M2 x ", JS_L, " self-tapping"), "joiner halves -> joiner_base");
  if (cam_mount) {
    bom("FPV camera", 1, str(CAM_S, " mm class (", CAM_S, " x ", CAM_S, " x ", CAM_D, " mm, ", cam_mass, " g incl. lead), M2 side screws"), "cam_mount on hatch_nose");
    bom("camera screw", 2, "M2 x 5 (the camera's own)", "cam_mount cheeks");
  }
  if (drop_bay) {
    bom("drop door magnet", 4*len(DR_MAGS), str(hatch_magnet[0], " x ", hatch_magnet[1], " mm disc (mind the polarity)"), "drop door and seat");
    if (payload[0] > 0) bom("payload", 1, str(payload_size[0], " x ", payload_size[1], " mm, ", payload[0], " g (500 ml bottle)"),
        "drop bay: hangs from the release in a strap / net, rests on the door");
    if (RL_ON) {
      bom("release servo", 1, str(RL_L, " x ", RL_H, " x ", RL_W, " mm (SG90 class), ", release_servo[5], " g, with its two self-tapping screws"), "release_mount, shaft up");
      bom("release wire", 1, str(release_wire, " mm spring steel (piano wire), ", bom_mm(RL_WIRE[1] - RL_WIRE[0] + 10), " mm"), "servo horn -> lugs, strap ring, drop_latch");
      bom("release mount screw", 5, "4 x M2 x 5, 1 x M2 x 16 self-tapping", "release_mount -> joiner_base (from below); the strap's fixed end");
      bom("payload strap", 1, str("12 mm webbing with hook-and-loop adjustment, ", bom_mm(PI*PL_D/2 + 2*(RL_ZW - PL_ZC) + 40, 10), " mm, a steel ring (inside d >= 5, up to 2.5 thick) on each end"), "round the payload, from the left lugs to the release wire");
    } else bom("payload release", 1, "your own (drop_release = false), e.g. a commercial RC drop module + strap", "cavity ceiling over the bay (on the joiner)");
  }
  bom("hatch magnet", 4*len(HT_MAGS), str(hatch_magnet[0], " x ", hatch_magnet[1], " mm disc (mind the polarity)"), "hatch_nose and seat");
  bom("hatch screw", 2*len(HT_SCR), str("M2 x ", HSC_L, " countersunk self-tapping"), str("hatch_tail -> sockets in the seat (drill the markers ", hatch_screw[1], " mm)"));
  if (motor) {
    bom("motor", 1, str(motor_kv, " kV, ", motor_mass, " g (incl. prop and adapter)"), "on motor_mount");
    bom("folding prop", 1, str(round(prop_d/25.4), " x ", prop_pitch, " in"), "pusher");
    bom("heat-set insert", 4, "M3", "motor_mount");
    bom("ESC", 1, str(esc_mass, " g"), "aft compartment");
  } else if (!FREE) bom("BEC / switch", 1, str(esc_mass, " g"), "receiver and servo supply");
  if (FREE && !motor) bom("trim ballast", 1, str(battery_mass, " g, at most ", battery_size[0], " x ", battery_size[1], " x ", battery_size[2], " mm (lead shot in a bag, steel)"),
      str("battery bay, near X ", round(X_BATT_BUILT), ": slide it until the CG lies on the CG marks"));
  else bom("battery", 1, str(battery_cells, "S, ", battery_mass, " g, ", battery_size[0], " x ", battery_size[1], " x ", battery_size[2], " mm"), "battery bay");
  if (FREE) { if (motor) bom("motor timer", 1, str(rx_mass, " g, stops the motor after the climb"), "aft compartment, drives the ESC"); }
  else bom("receiver", 1, str(rx_mass, " g"), "aft compartment");
  if (fc_mass > 0 && !FREE) bom("flight controller", 1, str(fc_mass, " g"), "on the joiner plate");
  if (tail_ballast[0] > 0) bom("ballast", 1, str(tail_ballast[0], " g lead"), str(tail_ballast[1] < 0 ? "nose, X " : "tail cone, X ", tail_ballast[1]));
  bom("epoxy", 1, "30 min", FREE ? str("section joints, joiner, ", v_tail ? "V-tail" : "fin", ", root faces") : str("section joints, joiner, servo horns, ", v_tail ? "V-tail" : "fin", ", root faces"));
}
