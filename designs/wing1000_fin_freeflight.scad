// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Design "wing1000_fin_freeflight": the 1 m glider wing1000_fin for free flight - no remote control
// =====================================================================
//  No elevons, hinges, servos, receiver or battery: the wing sections keep their plain trailing edge. The spars, joiner, hatches,
//  fuselage and fin are those of wing1000_fin. Nothing can trim it in the air: the washout sets the static margin at which it flies
//  hands off (report: "free flight"), and a trim ballast in the battery bay, reached through the hatch, puts the CG on the CG marks.
// =====================================================================
include <wing1000_fin.scad>

servo_place   = "none";     // free flight
wing_sections = 2;          // (repeated: the Makefile reads these from the design file)
elevon_root   = false;
motor         = false;
fin           = true;
washout       = 12.9;       // zero-trim static margin 10 % (report: "needs washout")
battery_mass  = 8;          // the trim ballast (g): lead shot in a bag or steel, slid along the battery bay to trim it
battery_size  = [15, 15, 8];
battery_len   = 15;
