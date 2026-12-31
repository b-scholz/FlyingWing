// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Exploded drive view (part = "exploded_flap" with servo_place = "fuselage"): the fuselage servo's installation
// =====================================================================
//  Uses: fservo / fservo_mount (the parts), body, sections, controls, hinges, draw (labels).
// =====================================================================
// the control surface the servo drives (its inboard part)
module drive_surface_in() if (flaperon) flaperon_part(0); else if (EL_TWO) elevon_part(0); else elevon_single_section();
// the wing part at the fuselage
module wing_part_in() if (one_sec) flap_section(); else root_section();

// The left side from above, the aft fuselage, root section and inboard elevon cut out: the servo pulled inboard out of its bay along the axis, the elevon (with the slot for the cut horn) pulled aft
module exploded_drive() {
  ex = explode;
  ks = 40*ex;                                                                // servo (inboard along the axis)
  ke = 20*ex*EL_AFT;                                                         // elevon pulled off aft (panel)
  sc = 150;                                                                  // span shown (from the root face)
  color("Silver", 0.35) render() intersection() {
    body_tail($caps = false);
    translate([30, -bw - 1, -40]) cube([tail_x - 30 + 1, bw + 1, 80]);
  }
  multmatrix(M_LEFT) {
    color("WhiteSmoke", 0.5) render() intersection() { wing_part_in(); translate([-500, -500, -1]) cube([1000, 1000, sc]); }
    translate(ke) color("RoyalBlue", 0.85) render() intersection() { drive_surface_in(); translate([-500, -500, -1]) cube([1000, 1000, sc]); }
    color("Ivory") for (i = [0:HS_N - 1]) if (hs_s(i) < sc) multmatrix(hs_frame(hs_s(i))) multmatrix(HS_SH) tpu_hinge(i);
  }
  mirror([0, 1, 0]) multmatrix(M_FS) {
    translate([0, -ks, 0]) { fs_servo_local(); color("SeaGreen") st_cradle_local(); }
    if (!ST_UP) translate([0, -ks, 45*ex]) color("DarkOrange") st_foot_local();
    color("Gray") dashed([FS_CX, -FS_W/2, 0], [FS_CX, -FS_W/2 - ks, 0]);
  }
  let(o = [FS_O[0], -FS_O[1], FS_O[2]]) {
    label(str("SERVO ", FSV_SIZE[0], " x ", FSV_SIZE[1], " x ", FSV_SIZE[2], ": screwed into its cradle by its tabs; slides outboard along the hinge axis into the pod's bay", ST_UP ? "" : "; held by servo_foot, two screws under the hatch"), o + [-60, ks + 22, 20], 4.5);
    label(str("stock horn cut to ", round(HS_H*10)/10, " mm high, ", FSV_ARM[0], " mm arm: glued into the slot in the ", DR_NAME, "'s inboard end"), o + [10, -(bw - FS_O[1]) - 16, 26], 4.5);
    label("dome bore through the end wall (cap cut off)", o + [-40, -(bw - FS_O[1]) - 4, 30], 4.5);
    label(str(DR_NAME == "flaperon" ? str("FLAPERON (", FP_N, " parts), ") : EL_N > 1 ? str("ELEVON (root -> tip, ", EL_N, " parts), ") : "ELEVON (1 part), ", HS_N, " flat hinges"), [xte(sc*0.85) + 45, -(bw + sc*0.85), 20], 5);
    label(str(one_sec ? "WING" : "ROOT SECTION", " (ends in the hinge face)"), [xle(sc*0.85) - 10, -(bw + sc*0.97), 20], 5);
    label("FUSELAGE (aft part with the servo pods, cut)", [tail_x - 30, 8, 30], 5);
  }
}
