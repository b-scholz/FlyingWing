// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Exploded flap diagram (part = "exploded_flap"): the servo installation in the flap section
// =====================================================================

// ---------------------------------------------------------------------
//  Exploded flap diagram (part = "exploded_flap"): the left flap section seen
//  from below, the servo parts pulled out of the bay along the bay axis, the
//  horn and pushrod below the elevon, the three rods slid out of the inboard
//  end and the servo lead through the cable corridor. View frame: X = span
//  (outboard to the right), Y = forward (leading edge up), Z = out of the
//  lower surface toward the viewer.
// ---------------------------------------------------------------------
M_FLAPVIEW = [[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1]];
function fv(p) = [p[2], -p[0], -p[1]];                             // panel -> view
function sv_out(k) = -k*SV_EZ;                                     // explode out of the bay (panel)

module vlabel(txt, p, sz = 6, dx = 0, dy = 0)       // text in the view frame at view point p + [dx, dy]
  color("Black") translate([p[0] + dx, p[1] + dy, p[2] + 2])
    linear_extrude(0.5) text(txt, size = sz*label_scale, halign = "center", valign = "center");
module leader(p, dx, dy) color("Black") dashed([p[0] + dx, p[1] + dy - 3*sign(dy), p[2] + 2], p, 0.4, 2, 1.5);

// servo case + output shaft + arm (neutral, pointing out of the wing), local servo frame
module servo_with_arm() {
  color("DimGray") translate([-servo_size[0]/2, SV_BY - servo_size[1]/2, 0]) cube(servo_size);
  color("Silver") translate([SV_XS, SV_BY - servo_size[1]/2 + 0.01, SV_ZS]) rotate([90, 0, 0])
    cylinder(h = SV_BY - servo_size[1]/2 - SV_YA + servo_arm[1]/2, d = 5, $fn = 24);
  color("White") difference() {
    hull() {
      translate([SV_XS, SV_YA + servo_arm[1]/2, SV_ZS]) rotate([90, 0, 0]) cylinder(h = servo_arm[1], d = servo_arm_w, $fn = 24);
      translate([SV_XS, SV_YA + servo_arm[1]/2, SV_ZA]) rotate([90, 0, 0]) cylinder(h = servo_arm[1], d = 2*SV_ARM_TIP, $fn = 16);
    }
    translate([SV_XS, SV_YA, SV_ZA]) rotate([90, 0, 0]) cylinder(h = 5, d = 1.2, center = true, $fn = 12);
  }
}

// rods: [index, diameter, s from, s to, colour, label]
FV_SC = one_sec ? 2 : s2 - 25;                                    // the servo lead's inboard end
fv_row = 16;                                                     // label row spacing (view Y, mm)
FV_RODS = [[0, main_spar_d, s2 - 3, (two_sec ? main_spar_end : s3 + joint_len + 40), "DimGray", str(main_spar_d, " mm main spar (continuous root -> tip)")],
           [1, rear_spar_d, s2 - 3, rear_spar_end, "DimGray", str(rear_spar_d, " mm rear spar (continuous from the root)")]];
function fv_rod_shift(r, rs) = let(p0 = spar_axis_pt(r[0], r[2]), p1 = spar_axis_pt(r[0], r[3]), u = (p1 - p0)/norm(p1 - p0)) -rs*u/u[2];

// horn pad footprint (solid printed region of the elevon under the horn), panel frame
module fv_pad_zone()
  rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
    polygon([[hinge_x_mm(HP_S0) + HP_DA, HP_S0], [hinge_x_mm(HP_S0) + max(HP_DS) + HP_P/2, HP_S0],
             [hinge_x_mm(HP_S1) + max(HP_DS) + HP_P/2, HP_S1], [hinge_x_mm(HP_S1) + HP_DA, HP_S1]]);

module exploded_flap() if (FREE) exploded(); else if (!WS) exploded_drive(); else {
  ex = explode;
  kb = 40*ex; ks = 85*ex; kc = 130*ex; kp = 265*ex; ksc = 14*ex;   // box, servo, cover, linkage, screws
  rs = 260*ex;                                                       // rods slid out inboard
  ke = 30*ex*EL_AFT;                                                 // elevon pulled off aft
  zh = sv_lowx(SV_XH);
  arm_hole  = sv2p(SV_XS, SV_YA, SV_ZA);                            // assembled positions (panel)
  horn_hole = sv2p(SV_XH, SV_YA, zh - horn_holes[1]);
  ctr = sv2p(0, SV_BY, 0);
  multmatrix(M_FLAPVIEW) {
    // flap section transparent, elevon (separate part, pulled off aft) solid, hinges between
    color("LightSkyBlue", 0.45) render() flap_section();
    translate(ke) {
      color("RoyalBlue", 0.8) render() difference() { elevon_section(); if (horn_pad) fv_pad_zone(); }
      if (horn_pad) color("Orange", 0.9) render() intersection() { elevon_section(); fv_pad_zone(); }
    }
    translate(ke/2) color("Ivory") flat_hinges();
    color("Gray") for (i = [0:HS_N - 1]) let(o = hinge_pt(hs_s(i))) dashed(o - 8*EL_AFT, o + ke + 8*EL_AFT);
    translate(sv_out(kb)) multmatrix(M_SV) color("SeaGreen") servo_box_local();
    translate(sv_out(ks)) multmatrix(M_SV) servo_with_arm();
    translate(sv_out(kc)) multmatrix(M_SV) color("MediumSeaGreen") servo_cover_local();
    // M2 countersunk screws: plug -> tray posts
    if (servo_diag) {
      translate(sv_out(kc + ksc)) multmatrix(M_SV) color("Silver") for (q = SV_SCR) translate([q[0], q[1], -SV_ZI]) {
        cylinder(h = (cover_screw[3] - 2)/2, d1 = cover_screw[3], d2 = 2, $fn = 24);
        cylinder(h = 8, d = 2, $fn = 12);
      }
      color("Gray") for (q = SV_SCR) dashed(sv2p(q[0], q[1], 0), sv2p(q[0], q[1], -2) + sv_out(kc + ksc));
    }
    translate(sv_out(kp) + ke) multmatrix(M_SV) color("Red") servo_horn_local();
    // 1 mm pushrod with Z-bends (arm hole -> middle horn hole) at the linkage level
    translate(sv_out(kp)) color("Black") wire([arm_hole + 3*SV_EY, arm_hole, horn_hole + ke, horn_hole + ke - 3*SV_EY], 1.0);
    // assembly guide lines
    color("Gray") {
      dashed(sv2p(0, SV_BY, 4), sv2p(0, SV_BY, 4) + sv_out(kc));
      dashed(arm_hole + sv_out(ks), arm_hole + sv_out(kp));
      let(q = sv2p(SV_XW + 6, SV_YA + 3, sv_lowx(SV_XW + 6)) + ke) dashed(q, q + sv_out(kp));
    }
    // carbon rods slid out of the inboard end along their axes
    for (r = FV_RODS) let(p0 = spar_axis_pt(r[0], r[2]), p1 = spar_axis_pt(r[0], r[3]), sh = fv_rod_shift(r, rs)) {
      color(r[4]) cyl_between(p0 + sh, p1 + sh, r[1], $fn = 24);
      color("Gray") dashed(p1 + sh + 2*(p1 - p0)/norm(p1 - p0), p0);
    }
    // servo lead: from the exploded servo into the bay, through the cable corridor
    // (holes in the inboard bay walls and the ribs) out of the inboard end
    let(sc = SV_C[1], y0 = function(s) to3d([servo_chord_pos, fc(servo_chord_pos, s)], s)[1],
        lead = concat([sv2p(-servo_size[0]/2, SV_BY + servo_size[1]/2 - 3, 2) + sv_out(ks)],
                      [sv2p(0, SV_BY, 6)],
                      [for (i = [0:8]) let(s = lerp(sc - ribgrid/2, FV_SC, i/8)) [cable_x(s), y0(s), s]]))
      color("Orange") {
        wire(lead, 1.6);
        translate([cable_x(FV_SC) - 2, y0(FV_SC) - 1.5, FV_SC - 15]) cube([4, 3, 15]);
      }
  }
  // labels (view frame): servo stack in evenly spaced rows to the right, leaders to the parts
  lx = fv(ctr)[0] + 70; lz = kp + 30; ly0 = fv(ctr)[1] + 40;
  scr = sv2p(SV_SCR[len(SV_SCR) - 1][0], SV_SCR[len(SV_SCR) - 1][1], -2) + sv_out(kc + ksc);
  hng = hinge_pt(hs_s(HS_N - 1)) + ke/2;
  elv = [xte(hs_s(HS_N - 1)) - 6, hinge_pt(hs_s(HS_N - 1))[1], hs_s(HS_N - 1) + 15] + ke;
  rows = [[two_sec ? "8  elevon (1 vase part)" : EL_N > 2 ? str("8  elevon ... elevon_tip (", EL_N, " vase parts, sleeve joints at the wing joints)") : "8  elevon + elevon_tip (2 vase parts, sleeve joint at the flap / tip joint)", elv],
          [str("7  ", HS_N, " x printed TPU hinge (part hinges): glue into the slots of the wing and elevon"), hng],
          [str("6  ", len(SV_SCR), " x countersunk self-tapping screw", len(SV_SCR) > 1 ? "s" : "", ": cover -> tray post", len(SV_SCR) > 1 ? "s" : ""), scr],
          ["5  1 mm pushrod: Z-bends, arm hole -> middle horn hole", (arm_hole + horn_hole + ke)/2 + sv_out(kp)],
          ["4  servo_horn: glue onto the solid horn pad of the elevon", horn_hole + ke + sv_out(kp)],
          [servo_bulge > 0 ? "3  servo_cover: streamlined pod over the servo and arm, slides over the sleeve, screw to the tray"
                            : "3  servo_cover: flush plug with arm fairing, screw to the tray posts", ctr + sv_out(kc)],
          [str("2  servo ", servo_size[0], " x ", servo_size[1], " x ", servo_size[2], " mm, shaft + arm: place into the tray"), ctr + sv_out(ks)],
          ["1  servo_box (diamond sleeve + tray): glue into the bay", ctr + sv_out(kb)]];
  for (i = [0:len(rows) - 1]) let(v = fv(rows[i][1]), lp = [lx, ly0 - i*fv_row, lz]) {
    if (fv_legend) {
      color("Black") translate(lp + [2, 0, 0]) linear_extrude(0.5)
        text(rows[i][0], size = 5*label_scale, halign = "left", valign = "center");
      color("Black") dashed(lp, v, 0.4, 2, 1.5);
    }
    // number tag next to the part (also readable in a close-up without the legend)
    color("Navy") translate(v + [[0, -8, 3], [10, 0, 3], [8, 0, 3], [0, 8, 3], [-14, 0, 3], [32, 0, 3], [-24, 0, 3], [-32, 0, 3]][i]) linear_extrude(0.5)
      text(str(len(rows) - i), size = 7, halign = "center", valign = "center");
  }
  if (fv_legend) for (r = FV_RODS) let(v = fv(spar_axis_pt(r[0], r[2]) + fv_rod_shift(r, rs)))
    color("Black") translate(v + [-4, 0, 2]) linear_extrude(0.5)
      text(r[5], size = 5*label_scale, halign = "right", valign = "center");
  if (fv_legend) let(v = fv(spar_axis_pt(0, s2 - 3) + fv_rod_shift(FV_RODS[0], rs)))
    color("Black") translate(v + [-4, 45, 2]) linear_extrude(0.5)
      text(str(one_sec ? "WING" : "FLAP SECTION", " - left wing seen from below, leading edge up"), size = 8*label_scale, halign = "left", valign = "center");
  if (fv_legend) {
    let(sl = two_sec ? (EL_S0 + EL_S1)/2 : s3 - 40) vlabel("hinge face with slots", fv([face_x(sl) - 6, 0, sl]), 5);
    if (horn_pad)
      color("Black") translate(fv([hinge_x_mm(HP_S0) + HP_DB + 5, 0, HP_S0] + ke) + [0, 0, 2]) linear_extrude(0.5)
        text("solid horn pad", size = 4.5*label_scale, halign = "left", valign = "center");
    vlabel(str(two_sec ? "ELEVON (1 part, " : str("ELEVON (", EL_N, elevon_root ? " parts, root -> tip, " : " parts into the tip, "), HS_N, " flat hinges, +-", elevon_throw, " deg)"),
           fv([xte(s2 + (s3 - s2)/2) + 24, 0, s2 + (s3 - s2)/2] + ke), 6);
    vlabel(two_sec ? "servo lead -> cable corridor -> root" : "servo lead -> cable corridor -> mid -> root", fv([cable_x(FV_SC), 0, FV_SC - 5]), 5, -40, 9);
  }
}
