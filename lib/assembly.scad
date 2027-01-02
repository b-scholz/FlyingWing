// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Assembly view (part = "assembly") and exploded view (part = "exploded")
// =====================================================================
//  Every part in the aircraft frame: the left wing through M_LEFT (lib/planform.scad), the right one
//  mirrored; the fuselage, joiner, fin / motor mount as modelled. Labels: lib/draw.scad.
// =====================================================================

// printed TPU flat hinges in their slots: 0.3 mm short of each slot
// bottom, trimmed from 25 mm where a slot is shallower (report: hinge lengths)
module flat_hinges()
  for (i = [0:1:HS_N - 1])
    multmatrix(hs_frame(hs_s(i))) multmatrix(HS_SH)
      tpu_hinge(i);

module left_wing() {
  multmatrix(M_LEFT) {
    color("WhiteSmoke")   root_section();
    color("Gainsboro")    mid_sections();
    color("LightSkyBlue") flap_section();
    color("RoyalBlue")    elevon_section();
    color("MediumPurple") flaperon_section();
    color("Ivory")        flat_hinges();
    color("WhiteSmoke")   tip_section();
    color("Gainsboro")    winglet_root();
    color("SteelBlue")    winglet_part();
    if (WS) servo_parts();
  }
}
module servo_parts(ex = 0) multmatrix(M_SV) {
  translate([0, 0, ex*30]) color("SeaGreen") servo_box_local();
  translate([0, 0, ex*10]) color("DimGray") translate([-servo_size[0]/2, SV_BY - servo_size[1]/2, 0]) cube(servo_size);
  translate([0, 0, -ex*15]) color("SeaGreen") servo_cover_local();
  translate([0, 0, -ex*30]) color("Red") servo_horn_local();
}

// ---------------------------------------------------------------------
//  Exploded view
// ---------------------------------------------------------------------


function spar_dir_left() = let(a = spar_pt_ac(0, 0), b = spar_pt_ac(0, 400),
  d = (b - a)/(b[1] - a[1])) [d[0], -1, d[2]];          // per mm outward (left)

module exploded_left() {
  d  = spar_dir_left();
  e  = two_sec ? explode*[80, 0, 160, 0] : explode*[80, 160, 160 + 80*MIDN, 240 + 80*MIDN];   // root, mid, flap (outer), tip offsets
  lz = 25;
  sm = s2 + (s3 - s2)/2;                                // label station of the flap / outer section
  if (!one_sec) translate(e[0]*d) {
    multmatrix(M_LEFT) color("Silver") root_section();
    label("ROOT", [xle(s1/2) + 80, -(bw + s1/2), lz]);
  }
  for (k = [0:1:MIDN - 1]) translate((e[1] + k*80*explode)*d) {
    multmatrix(M_LEFT) color("Gainsboro") mid_section(k);
    let(sm = mid_s(k) + mid_len/2) label(MIDN > 1 ? str("MID ", k + 1) : "MID", [xle(sm) + 80, -(bw + sm), lz]);
  }
  // flaperon parts: pulled aft off their sections, each with its section
  if (flaperon) for (j = [0:FP_N - 1]) translate((j == 0 ? e[0] : e[1] + (j - 1)*80*explode)*d) {
    multmatrix(M_LEFT) translate(explode*70*EL_AFT) color("MediumPurple") flaperon_part(j);
    if (j == 0) let(sm = FP_J[0] + 60) label(str("FLAPERON (", FP_N, " parts, fuselage servo)"), [xte(sm) + explode*70 + 40, -(bw + sm), lz], 10);
  }
  translate(e[2]*d) {
    multmatrix(M_LEFT) {
      color("LightSkyBlue") flap_section(); if (WS) servo_parts(explode);
      if (!FREE) translate(explode*35*EL_AFT) color("DarkViolet") flat_hinges();
      translate(explode*70*EL_AFT) color("RoyalBlue") elevon_section();
    }
    label(str(one_sec ? "WING (1 part)" : two_sec ? "OUTER SECTION" : "FLAP SECTION", WS ? " + servo" : "", two_sec && !winglet ? " + tip" : ""), [xle(sm) + 15, -(bw + sm), lz]);
    if (!FREE) label(str(HS_N, " TPU hinges"), [xte(sm) + explode*35 - 25, -(bw + sm), lz], 9);
    if (!FREE) label(EL_TWO ? str("ELEVON (", EL_N, " parts", elevon_root ? ", root -> tip)" : ", into the tip)", flaperon ? ", wing servo" : "") : "ELEVON (1 part)", [xte(sm) + explode*70 + 25, -(bw + sm), lz], 10);
  }
  if (winglet) {
    translate((e[2] + explode*60)*d) multmatrix(M_LEFT) color("Gainsboro") winglet_root();
    translate((e[2] + explode*120)*d + [0, 0, explode*50]) multmatrix(M_LEFT) color("SteelBlue") winglet_part();
    label("WINGLET: root (on the rods) + winglet, 2 vase parts", [WL_X1 + 60, -(bw + S + (e[2] + explode*120)*abs(d[1])) , lz + 60], 11);
  }
  if (!two_sec) translate(e[3]*d) {
    multmatrix(M_LEFT) color("LightSteelBlue") tip_section();
    label("ELLIPTIC TIP (closed, no winglet)", [xle(s3 + tip_len/2) + 60, -(bw + s3 + tip_len/2), lz], 12);
  }
  color("Black") for (sp = [[0, main_spar_d], [1, rear_spar_d]])
    let(q = spar_pt_ac(sp[0], 0), p = spar_pt_ac(sp[0], spar_end_s(sp[0])), dd = (p - q)/(p[1] - q[1]))
      mirror([0, 1, 0]) cyl_between(q - bw*dd, p + e[2]*[dd[0], 1, dd[2]], sp[1]);
}

module motor_prop(ex = 0) {
  color("Gold") translate([CONE_X1 + mount_t + ex*90, 0, THR_Z]) rotate([0, 90, 0]) cylinder(h = 28, d = 28);
  color("Gold", 0.35) translate([CONE_X1 + mount_t + 32 + ex*130, 0, THR_Z]) rotate([0, 90, 0]) cylinder(h = 2, d = prop_d);
}

module exploded() {
  ex = explode;
  exploded_left();
  mirror([0, 1, 0]) let($labels = false) exploded_left();
  label(str("carbon spars: ", main_spar_d, " mm main, ", rear_spar_d, " mm rear", FREE ? "; free flight: no control surfaces" : str("; elevons (", EL_N, EL_TWO ? " parts" : " part",
            elevon_root ? ", root -> tip" : ", into the tip", ") on ", HS_N, " printed TPU hinges each",
            flaperon ? str("; flaperons (", FP_N, " parts) from the root: fuselage servos; elevons: wing servos")
            : FS ? "; servos in the fuselage on the hinge axes" : "")), [-40, 560, 30], 11);
  bo = [BM_ON ? -ex*190 : -ex*110, ex*40]; bm = -ex*75;                                    // body_nose / body_tail pulled apart along X
  translate([bo[0], 0, 0]) color("LightGray") body_nose();
  translate([bo[1], 0, 0]) color("Silver") body_tail($caps = false);
  if (BM_ON) translate([bm, 0, 0]) color("Gainsboro") body_mid();
  translate([bo[0], 0, ex*90]) { color("Red") hatch_ac(); if (cam_mount) { color("DimGray") cam_mount_ac(); color("Black") cam_model(); } }
  if (drop_bay) translate([bo[1], 0, -ex*90]) {
    color("Orange") drop_door_ac(); label("DROP DOOR (payload bay)", [DR_X0, -150, -20], 11);
    color("SeaGreen") { drop_latch_ac(); translate([0, 0, ex*60]) release_mount_ac(); }
    translate([0, 0, ex*60]) release_model();
    if (RL_ON) label("PAYLOAD RELEASE: servo + mount under the joiner's base, latch on the door", [DR_X0, -190, ex*60 - 40], 11);
  }
  label("ACCESS HATCH (2 parts)", [bo[0] - 60, -150, ex*90 + 20], 11);
  translate([bo[1] + ex*40, 0, 0]) color("Gainsboro") body_end();
  translate([bo[1] + ex*40, 0, ex*70]) color("SteelBlue") fin_ac();
  if (v_tail) translate([bo[1] + ex*40, 0, ex*70]) { color("SlateGray") vtail_mount_ac(); translate([0, 0, ex*40]) color("SteelBlue") vtail_ac(ex*50); }
  if (motor) translate([bo[1] + ex*80, 0, 0]) color("DimGray") motor_mount_ac();
  if (motor) translate([bo[1] + ex*40, 0, 0]) motor_prop(ex);
  translate([bo[1], 0, ex*60]) color("DarkSlateGray") {
    joiner();
  }
  // alignment rods: half way between the parts they join, pulled out beside the fuselage so they show
  color("Black") { ar_rods(0, ((BM_ON ? bm : bo[0]) + bo[1])/2, ex*40, 3); if (BM_ON) ar_rods(2, (bo[0] + bm)/2, ex*40, 3); ar_rods(1, bo[1] + ex*20, ex*40, 3); }
  if (AR_ON && (ar_on(0) || ar_on(1)))
    label(str(2*sumv([for (j = AR_J) ar_on(j) ? 1 : 0]), " x ", align_rod[0], " mm ALIGNMENT RODS (side-wall channels across the fuselage joints)"),
          [(bo[0] + bo[1])/2 + body_split - 70, -(bw + ex*40 + 20), 20], 10);
  translate([bo[1], 0, ex*60]) fs_parts(ex);
  if (FS) label(str("2 SERVOS in the pods' bays, shafts on the hinge axes, cut horns in the ", DR_NAME, "s"), [60 + bo[1] + 40, 120, ex*100 + 30], 10);
  label(str("FUSELAGE: ", BM_ON ? 3 : 2, " upright vase parts, constant ribbed wall around the cavity (NOSE: battery hatch, TAIL: joint ledge, spar channels)"), [-270 + bo[0], 0, 20], 11);
  label(str("electronics cavity: battery, flight computer + Rx, ESC; ", len(LG_SCREWS), " x M2 into the ledge", BM_ON ? "s" : ""), [-305 + bo[0], 0, 20], 11);
  label(motor ? "TAIL CONE (vase) + MOTOR MOUNT + MOTOR + PROP" : "TAIL CONE (vase, closed blunt tail tip)", [CONE_X1 + bo[1] + ex*80 + 40, -230, 20], 12);
  if (fin) label("FIN (vase, glued into its groove)", [FIN_XLE + bo[1] + ex*40, -60, FIN_Z0 + fin_h + ex*70 + 15], 10);
  if (v_tail) label("V-TAIL (2 vase panels in the printed mount, its tab glued into the tail end)", [FIN_XLE + bo[1] + ex*40, -60 - VEE_L2 - ex*50, VEE_Z + ex*150 + 15], 10);
  label(str("PRANDTL ELLIPTIC FLYING WING ", span/1000, " m  -  exploded view"), [640, 660, 0], 22);
  label(str("SPAR JOINER (3 PLA parts through the hatch: halves + ", JB_FLOOR ? "floor base" : "base under the sleeves", ", glued + ", len(JS_P), " x M2)"), [60 + bo[1], 120, ex*60 + 30], 10);
}

module assembly() {
  left_wing();
  mirror([0, 1, 0]) left_wing();
  color("Gainsboro") { body_nose(); body_mid(); }
  color("Silver") body_tail($caps = false);
  color("Red", 0.6) hatch_ac();
  if (drop_bay) { color("Orange", 0.7) drop_door_ac(); color("SkyBlue", 0.5) payload_model(); color("SeaGreen") { release_mount_ac(); drop_latch_ac(); } release_model(); }
  if (cam_mount) { color("DimGray") cam_mount_ac(); color("Black") cam_model(); }
  color("Gainsboro") body_end();
  color("SteelBlue") { fin_ac(); vtail_ac(); }
  color("SlateGray") vtail_mount_ac();
  if (motor) { color("DimGray") motor_mount_ac(); motor_prop(); }
  fs_parts();
  color("Black") {
    joiner();
    for (j = [0, 1]) ar_rods(j);                            // the alignment rods (inside the side walls)
    both_sides() {
      let(p = spar_pt_ac(0, main_spar_end), q = spar_pt_ac(0, 0),
          dir = (p - q)/(p[1] - q[1])) cyl_between(q - bw*dir, p, main_spar_d);
      let(p = spar_pt_ac(1, rear_spar_end), q = spar_pt_ac(1, 0),
          dir = (p - q)/(p[1] - q[1])) cyl_between(q - bw*dir, p, rear_spar_d);
    }
  }
}

