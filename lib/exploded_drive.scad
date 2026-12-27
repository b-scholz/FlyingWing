// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Exploded drive view (part = "exploded_flap" with servo_place = "fuselage")
// =====================================================================
//  The fuselage servo installation: direct drive (exploded_drive) or pushrod drive (exploded_pushrod).
//  Uses: fservo / fservo_mount (the parts), body, sections, controls, hinges, draw (labels).
// =====================================================================
// the control surface the torque rod drives (its inboard part)
module drive_surface_in() if (flaperon) flaperon_part(0); else elevon_in_section();

// ---------------------------------------------------------------------
//  Exploded drive view (part = "exploded_flap" with servo_place = "fuselage"): the left side from
//  above, the aft fuselage, root section and inboard elevon cut out, the servo lifted out of the
//  cavity and pulled forward with its mount, the torque rod pulled out of the elevon tube.
// ---------------------------------------------------------------------
module exploded_drive() if (FS_PR) exploded_pushrod(); else if (FS_HO) exploded_horn(); else {
  ex = explode;
  ks = 75*ex; km = 115*ex; kr = 30*ex;                                     // servo, mount (forward, out of the cut), rod (outboard)
  ke = 20*ex*EL_AFT;                                                         // elevon pulled off aft (panel)
  sc = 150;                                                                  // span shown (from the root face)
  color("Silver", 0.35) render() intersection() {
    body_tail($caps = false);
    translate([30, -bw - 1, -40]) cube([tail_x - 30 + 1, bw + 1, 80]);
  }
  multmatrix(M_LEFT) {
    color("WhiteSmoke", 0.5) render() intersection() { root_section(); translate([-500, -500, -1]) cube([1000, 1000, sc]); }
    translate(ke) color("RoyalBlue", 0.85) render() intersection() { drive_surface_in(); translate([-500, -500, -1]) cube([1000, 1000, sc]); }
    color("Ivory") for (i = [0:HS_N - 1]) if (hs_s(i) < sc) multmatrix(hs_frame(hs_s(i))) multmatrix(HS_SH) tpu_hinge(i);
  }
  mirror([0, 1, 0]) multmatrix(M_FS) {
    translate([-ks, 0, 0]) fs_servo_local();
    translate([-km, 0, 0]) color("SeaGreen") st_tray_rd();
    if (FS_CO) translate([0, kr/2, 0]) color("Orange") fs_coupler_place() servo_coupler_local();
    translate([0, kr, 0]) fs_rod_local();
    color("Gray") {
      dashed([FS_CX, -FS_W/2, 0], [FS_CX - ks, -FS_W/2, 0]);
      dashed([FS_CX, -FS_W/2, -FS_T/2 - 1], [FS_CX - km, -FS_W/2, -FS_T/2 - 1]);
      dashed([0, FS_YE, 0], [0, FS_YE + kr, 0]);
    }
  }
  mirror([0, 1, 0]) translate(kr/2*FS_EY) fs_bush_ac();
  let(o = [FS_O[0], -FS_O[1], FS_O[2]], r = fs_ax(bw), e = fs_ax(bw + DR_S0 + torque_len)) {
    label(str("SERVO ", servo_size[0], " x ", servo_size[1], " x ", servo_size[2], ", shaft ON the hinge axis (1:1", FS_CO ? ", drives the elevon directly)" : ")"), o + [-ks - 15, 14, 20], 4.5);
    if (FS_CO) label(str("servo_coupler ", coupler_d, " mm: arm stub glued in, rod glued ", coupler_rod, " mm in"), [o[0] + 10, -(FS_O[1] + kr/2 + CP_Y1 + 4), 26], 4.5);
    label("servo_tray: screwed to the cavity floor", o + [-km - 15, -12, 20], 4.5);
    label(str(torque_rod_d, FS_CO ? " mm straight rod on the axis, " : " mm torque rod: Z-bend in the arm, ", TB_ON ? str("brass bushing ", torque_bush[0], " x ", torque_bush[1], " x ", TB_L, " mm in the side wall,") : "bearing bore through the side wall,"), [r[0] + 75, -(bw + kr + 6), 20], 4.5);
    label(str("glued ", torque_len, " mm into the tube on the hinge axis in the ", DR_NAME), [r[0] + 75, -(bw + kr + 14), 20], 4.5);
    label(str("ELEVON (root -> tip, ", EL_N, " parts), ", HS_N, " flat hinges"), [xte(sc*0.85) + 45, -(bw + sc*0.85), 20], 5);
    label("ROOT SECTION (ends in the hinge face)", [xle(sc*0.85) - 10, -(bw + sc*0.97), 20], 5);
    label("FUSELAGE (aft part, cut)", [tail_x - 30, 8, 30], 5);
  }
}

// pushrod drive: the drive from above, the fuselage (from the battery bay aft) and the root sections transparent
module exploded_pushrod() {
  sc = 90;
  color("Silver", 0.3) render() intersection() {
    union() { body_nose(); body_tail($caps = false); }
    translate([FP_X0 - 30, -bw - 1, -40]) cube([tail_x - FP_X0 + 31, 2*bw + 2, 80]);
  }
  both_sides() multmatrix(M_LEFT) {
    color("WhiteSmoke", 0.45) render() intersection() { root_section(); translate([-500, -500, -1]) cube([1000, 1000, sc]); }
    color("RoyalBlue", 0.85) render() intersection() { drive_surface_in(); translate([-500, -500, -1]) cube([1000, 1000, sc]); }
  }
  color("DarkSlateGray", 0.8) joiner();
  fp_parts();
  label(str("2 x SERVO ", servo_size[0], " x ", servo_size[1], " x ", servo_size[2], " upright on servo_mount (rails + web)"), [FP_X0 - 10, bw + 40, 20], 5);
  label(str(pushrod_d, " mm pushrods, ", FS_R, " mm arms and cranks (1:1)"), [(FP_X0 + FS_O[0])/2, -bw - 30, 20], 5);
  label(str(torque_rod_d, " mm torque rods: crank, ", TB_ON ? str("brass bushing ", torque_bush[0], " x ", torque_bush[1], " x ", TB_L, " mm in the side wall") : "bearing bore in the side wall",
            ", glued into the ", DR_NAME), [FS_O[0] + 40, -bw - 50, 20], 5);
  label("spar joiner", [(JOINER_X0 + JOINER_X1)/2, bw + 15, 20], 5);
}

// horn drive: the servo pulled inboard out of its bay along the axis, the elevon (with the slot for the cut horn) pulled aft
module exploded_horn() {
  ex = explode;
  ks = 40*ex;                                                                // servo (inboard along the axis)
  ke = 20*ex*EL_AFT;                                                         // elevon pulled off aft (panel)
  sc = 150;                                                                  // span shown (from the root face)
  color("Silver", 0.35) render() intersection() {
    body_tail($caps = false);
    translate([30, -bw - 1, -40]) cube([tail_x - 30 + 1, bw + 1, 80]);
  }
  multmatrix(M_LEFT) {
    color("WhiteSmoke", 0.5) render() intersection() { root_section(); translate([-500, -500, -1]) cube([1000, 1000, sc]); }
    translate(ke) color("RoyalBlue", 0.85) render() intersection() { drive_surface_in(); translate([-500, -500, -1]) cube([1000, 1000, sc]); }
    color("Ivory") for (i = [0:HS_N - 1]) if (hs_s(i) < sc) multmatrix(hs_frame(hs_s(i))) multmatrix(HS_SH) tpu_hinge(i);
  }
  mirror([0, 1, 0]) multmatrix(M_FS) {
    translate([0, -ks, 0]) fs_servo_local();
    color("Gray") dashed([FS_CX, -FS_W/2, 0], [FS_CX, -FS_W/2 - ks, 0]);
  }
  let(o = [FS_O[0], -FS_O[1], FS_O[2]]) {
    label(str("SERVO ", servo_size[0], " x ", servo_size[1], " x ", servo_size[2], " (tabs cut off): slides outboard along the hinge axis into the pod's bay"), o + [-60, ks + 22, 20], 4.5);
    label(str("stock horn cut to ", round(HS_H*10)/10, " mm high, ", servo_arm[0], " mm arm: glued into the slot in the elevon's inboard end"), o + [10, -(bw - FS_O[1]) - 16, 26], 4.5);
    label("dome bore through the end wall (cap cut off)", o + [-40, -(bw - FS_O[1]) - 4, 30], 4.5);
    label(str("ELEVON (root -> tip, ", EL_N, " parts), ", HS_N, " flat hinges"), [xte(sc*0.85) + 45, -(bw + sc*0.85), 20], 5);
    label("ROOT SECTION (ends in the hinge face)", [xle(sc*0.85) - 10, -(bw + sc*0.97), 20], 5);
    label("FUSELAGE (aft part with the servo pods, cut)", [tail_x - 30, 8, 30], 5);
  }
}
