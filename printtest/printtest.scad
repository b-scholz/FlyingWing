// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Print test: slicer settings for the vase parts of every design (LW-PLA / PLA)
// =====================================================================
//  Generic: the test parts do not depend on an aircraft design. They find the nozzle temperature, flow,
//  extrusion width and layer height, the rod bore clearance, the narrowest slit and the overhang limit;
//  tools/print_test.py turns the measurements into the parameters every design file uses (line_width,
//  bridge_h, rho_wing, spar_clearance, slit_w, rib_taper_angle). The bending-shear test (test_beam_*, rig_*)
//  measures the LW-PLA constants of the FEM (printtest/material.json). Instructions: docs/print-test.md.
//
//      make printtest          STLs in printtest/stl/, printtest/README.md (band table), measurements.csv
//      make printtest-eval     printtest/results.md from the filled-in measurements.csv
//
//  One part by hand: openscad -D 'part="test_tower"' -o test_tower.stl printtest/printtest.scad
// =====================================================================

/* [Part] */
part = "test_tower";   // [test_tower, test_coupon, test_slits, test_overhang, test_fit_d2, test_fit_d4, test_beam_l60, test_beam_l160, rig_root, rig_bar]

/* [Nominal settings (the tower, fit combs, slits and overhang print with these)] */
pt_line_width = 0.45;   // extrusion width (the coupons: one STL per pt_lws, -D pt_line_width=...)
pt_bridge     = 0.9;    // mid band height (>= 2 x pt_line_width; the coupons: 2 x their width)
pt_slit       = 0.05;   // construction slit width (rib webs)
pt_tube_slit  = 0.02;   // the rod tubes' slits (round the tube, the webs to the skins): the wing's tube_slit_w
pt_clearance  = 0.3;    // rod bore clearance of the test section's tubes

/* [Temperature tower] */
pt_temps      = [270, 260, 250, 240, 230, 220, 210];  // bands, bottom up (LW-PLA foams more when hotter; eSUN LW-PLA up
                        // to 270 C; plain PLA: e.g. [230, 220, 210, 200, 190, 180])
pt_band_h     = 10;     // height of a tower band (and of an overhang band)

/* [Test section] */
pt_section    = [56, 18];   // length x thickness (a small wing section: skin, rib webs, two rod tubes)
pt_section_rods = [4, 2];   // the rods of its two tubes (mm)
pt_coupon_h   = 25;     // height of the line-width coupons
pt_lws        = [0.40, 0.45, 0.50, 0.55, 0.60];   // extrusion widths of the coupons (wing: line_width, fuselage: body_lw)

/* [Fit, slits, overhang] */
pt_rods       = [1.5, 2, 3, 4, 5, 6, 8, 10];      // one fit comb per rod diameter (print the ones your designs use)
pt_clearances = [0.1, 0.2, 0.3, 0.4, 0.5];       // bore clearances of every comb, left to right
pt_slits      = [0.02, 0.05, 0.1, 0.15, 0.2];    // rib slit widths of the slit test
pt_angles     = [30, 40, 45, 50];                // overhang test: wall lean per band (deg from vertical)

/* [Bending-shear test] */
pt_beam_d     = 16;     // tube diameter at the line's centre (one skin of pt_line_width)
pt_beam_l     = [60, 160];  // free lengths between the fittings (two: the difference removes the clamp's give)
pt_beam_glue  = 12;     // glued overlap on each fitting's spigot
pt_beam_gap   = 0.3;    // glue gap on the diameter
pt_beam_arm   = 100;    // the crossbar's outer notches (mm from the tube's axis)
pt_rig_bar    = [16, 8];       // crossbar: height x thickness (along the tube)
pt_rig_tongue = [30, 16, 60];  // clamping tongue: width x thickness x length

$fn = 40;

include <../lib/util.scad>
include <../lib/printtest.scad>
print_test_part(part);
echo(str("PTJSON ", [pt_temps, pt_band_h, pt_coupon_h, pt_lws, pt_clearances, pt_slits, pt_angles, pt_line_width, pt_slit,
                     pt_bridge, pt_clearance, pt_rods, pt_section_rods, pt_parts(),
                     pt_beam_d, pt_beam_l, pt_beam_glue, pt_beam_arm, pt_rig_bar[1]]));
