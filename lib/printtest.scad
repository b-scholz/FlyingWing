// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Print test geometry (generic: no aircraft design involved)
// =====================================================================
//  The parameters come from printtest/printtest.scad (pt_*). Every test part is built like a wing section,
//  so it tests what the vase parts of any design need: a single skin, rib webs made by pt_slit slits (the
//  perimeter folds in: two lines that must fuse), rod tubes (an annular slit around the bore, vertical slits
//  to both skins) and the mid bridge band that keeps every layer one loop.
//    test_tower        temperature tower: one band per pt_temps entry (bottom up), the test section, a 0.4 mm
//                      groove between the bands. Per band: skin thickness (foaming), rib fusion, crush
//                      strength and how the skin cracks (along a layer = poor layer adhesion)
//    test_coupon       the test section at one extrusion width (-D pt_line_width=...; one STL per pt_lws):
//                      flow and layer height are set per coupon in the slicer
//    test_fit_d<d>     a comb of bores for a rod of d mm (one per pt_rods) at pt_clearances -> spar_clearance
//    test_slits        rib slits of pt_slits widths: does the slicer keep them (gap closing radius), do the two
//                      lines fuse -> slit_w
//    test_overhang     a plain section whose aft wall leans pt_angles per band -> how far a foamed wall leans
//    test_beam_l<L>    bending-shear test: a round tube of one skin (pt_beam_d: diameter of the line's centre), L mm free
//                      between its two end fittings; printed standing, so bending pulls across the layers as in the wing
//    rig_root, rig_bar the fittings (PLA, normal print): a tongue to clamp to the table and a crossbar for the weights,
//                      each with a spigot glued pt_beam_glue mm deep into the tube -> E, G, st_z, tau of the FEM
//  All test_* pieces print in spiral vase mode, standing on their flat bottom (0 bottom layers).
// =====================================================================

PT_W = pt_section[0]; PT_T = pt_section[1]; PT_R = min(6, PT_T/2 - 0.5);
PT_XM = -PT_W/2 + 11;                                  // first (larger) rod: the leading-edge side
PT_XR = PT_W/2 - 13;                                   // second rod
PT_BIG = 200;
function pt_tube_r(d, clr) = d/2 + clr/2 + pt_line_width + pt_tube_slit/2;
assert(2*pt_tube_r(pt_section_rods[0], pt_clearance) + 2*pt_line_width + 1 < PT_T,
       "pt_section_rods[0] too large for the test section (pt_section[1])");

module pt_outline(w = PT_W, t = PT_T, r = PT_R) offset(r = r) square([w - 2*r, t - 2*r], center = true);
// rod tube: annular slit (centre radius pt_tube_r, as the wing's spar tubes) + vertical slits through both skins, both
// pt_tube_slit wide (the wing's tube_slit_w)
module pt_tube(x, d, clr = pt_clearance) let(r = pt_tube_r(d, clr)) translate([x, 0]) {
  difference() { circle(r = r + pt_tube_slit/2, $fn = 64); circle(r = r - pt_tube_slit/2, $fn = 64); }
  translate([-pt_tube_slit/2, -PT_BIG/2]) square([pt_tube_slit, PT_BIG]);
}
// diagonal rib webs (an X of slits, like the wing's grid) centred at x
module pt_ribs(x, t = PT_T, w = pt_slit) translate([x, 0]) for (a = [45, -45]) rotate(a) square([w, 2*t], center = true);
module pt_band() square([PT_BIG, pt_bridge], center = true);
// the test section: skin, ribs, both rod tubes; slits stop at the mid band
module pt_section() difference() {
  pt_outline();
  difference() {
    union() { pt_tube(PT_XM, pt_section_rods[0]); pt_tube(PT_XR, pt_section_rods[1]); pt_ribs((PT_XM + PT_XR)/2); }
    pt_band();
  }
}

// temperature tower: bands bottom up, a 0.4 mm deep, 0.6 mm groove between them (3 layers of 0.2)
module test_tower() difference() {
  linear_extrude(height = len(pt_temps)*pt_band_h) pt_section();
  for (k = [1:len(pt_temps) - 1]) translate([0, 0, k*pt_band_h - 0.3])
    linear_extrude(height = 0.6) difference() { offset(delta = 2) pt_outline(); offset(delta = -0.4) pt_outline(); }
}
module test_coupon() linear_extrude(height = pt_coupon_h) pt_section();

// fit comb for a rod of d mm: one bore per clearance, each tube slit to both skins, the band through all
function pt_fit_p(d) = 4 + d + 2*pt_line_width;                   // bore pitch
function pt_fit_w(d) = len(pt_clearances)*pt_fit_p(d) + 6;
module test_fit(d) let(t = max(8, d + 5), W = pt_fit_w(d))
  linear_extrude(height = 15) difference() {
    pt_outline(W, t, min(3, t/2 - 0.5));
    difference() {
      union() for (i = [0:len(pt_clearances) - 1]) pt_tube(-W/2 + 3 + (i + 0.5)*pt_fit_p(d), d, pt_clearances[i]);
      pt_band();
    }
  }
function pt_fit_name(d) = str("test_fit_d", d);

// slit test: pairs of rib slits (from both skins to the band) of each width, 8 mm apart, widest at +X
PT_SL_W = len(pt_slits)*8 + 8;
module test_slits() linear_extrude(height = 15) difference() {
  pt_outline(PT_SL_W, 14, 5);
  difference() {
    for (i = [0:len(pt_slits) - 1]) translate([-PT_SL_W/2 + 8 + i*8 - pt_slits[i]/2, -PT_BIG/2]) square([pt_slits[i], PT_BIG]);
    pt_band();
  }
}

// overhang test: a plain 30 x 14 section; its aft wall leans pt_angles[k] in band k (the section shifts aft)
function pt_ox(z) = let(k = floor(z/pt_band_h), u = z - k*pt_band_h)
  sumv([for (i = [0:len(pt_angles) - 1]) i < k ? pt_band_h*tan(pt_angles[i]) : i == k ? u*tan(pt_angles[i]) : 0]);
module test_overhang() let(n = len(pt_angles)) for (k = [0:n - 1]) hull()
  for (z = [k*pt_band_h, (k + 1)*pt_band_h + (k == n - 1 ? 0 : 0.01)])
    translate([pt_ox(z), 0, z]) linear_extrude(height = 0.01) pt_outline(30, 14, 5);

// bending-shear test: the tube (vase: the outer perimeter's centre line runs at pt_beam_d) and its fittings
function pt_beam_name(L) = str("test_beam_l", L);
PT_SPIGOT = pt_beam_d - pt_line_width - pt_beam_gap;              // spigot diameter: the tube's bore less the glue gap
module test_beam(L) cylinder(d = pt_beam_d + pt_line_width, h = L + 2*pt_beam_glue, $fn = 96);
module rig_spigot(z) translate([0, 0, z]) {
  cylinder(d = PT_SPIGOT, h = pt_beam_glue - 1, $fn = 96);
  translate([0, 0, pt_beam_glue - 1]) cylinder(d1 = PT_SPIGOT, d2 = PT_SPIGOT - 1.5, h = 1, $fn = 96);
}
// tongue on the tube's axis (clamped flat on the table, the tube past its edge), printed standing on its end
module rig_root() {
  translate([-pt_rig_tongue[0]/2, -pt_rig_tongue[1]/2, 0]) cube(pt_rig_tongue);
  rig_spigot(pt_rig_tongue[2]);
}
// crossbar square to the tube: V-notches for the thread at the centre and at +-pt_beam_arm, in both long edges
module rig_bar() {
  difference() {
    translate([-pt_beam_arm - 8, -pt_rig_bar[0]/2, 0]) cube([2*pt_beam_arm + 16, pt_rig_bar[0], pt_rig_bar[1]]);
    for (x = [-pt_beam_arm, 0, pt_beam_arm], y = [-1, 1]) translate([x, y*pt_rig_bar[0]/2, -1]) rotate(45)
      translate([-1.5, -1.5, 0]) cube([3, 3, pt_rig_bar[1] + 2]);
  }
  rig_spigot(pt_rig_bar[1]);
}

// every test part by name (pt_parts(): the list of names)
function pt_parts() = concat(["test_tower", "test_coupon", "test_slits", "test_overhang"], [for (d = pt_rods) pt_fit_name(d)],
                             [for (L = pt_beam_l) pt_beam_name(L)], ["rig_root", "rig_bar"]);
module print_test_part(p) {
  if (p == "test_tower") test_tower();
  else if (p == "test_coupon") test_coupon();
  else if (p == "test_slits") test_slits();
  else if (p == "test_overhang") test_overhang();
  else if (p == "rig_root") rig_root();
  else if (p == "rig_bar") rig_bar();
  else {
    for (d = pt_rods) if (p == pt_fit_name(d)) test_fit(d);
    for (L = pt_beam_l) if (p == pt_beam_name(L)) test_beam(L);
  }
}
