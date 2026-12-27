// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Straight spar axes
// =====================================================================

// ---------------------------------------------------------------------
//  Global straight spar axes (one straight carbon rod across all sections)
// ---------------------------------------------------------------------
function spar_end_s(i)  = [main_spar_end, rear_spar_end][i];
// (main: from main_spar_root_pos at the root to main_spar_pos at its end; main_spar_pos is also the planform's reference
// line and twist axis, which a root position of its own leaves unchanged)
function spar_f_ends(i) = i == 0 ? [main_spar_root_pos < 0 ? main_spar_pos : main_spar_root_pos, main_spar_pos]
                                 : [rear_spar_root_pos, rear_spar_end_pos];
// the spar fractions refer to the base chord (without the root fairing), so the rods stay where they were
function spar_fa(f, s)  = (xle_b(s) + chord_b(s)*f/100 - xle(s))/chord(s)*100;
function spar_p0(i)     = let(f = spar_fa(spar_f_ends(i)[0], 0)) to3d([f, fc(f, 0)], 0);
// (winglet: a rod ending beyond the tip station S, in the winglet stub, is the straight line through its root point and
// its point at S, extended)
function spar_se(i)     = min(spar_end_s(i), S);
function spar_p1(i)     = let(se = spar_se(i), f = spar_fa(spar_f_ends(i)[1], se)) to3d([f, fc(f, se)], se);
// (i = 2: the elevon hinge axis, for the torque rod tube of servo_place = "fuselage")
function spar_axis_pt(i, s) = i == 2 ? hinge_pt(s) :
  let(p0 = spar_p0(i), p1 = spar_p1(i), t = s / spar_se(i))
  [lerp(p0[0], p1[0], t), lerp(p0[1], p1[1], t), s];
// spar axis point at station s in the aircraft frame (right side)
function spar_pt_ac(i, s) = let(p = spar_axis_pt(i, s)) [p[0], bw + s, p[1] + wing_z];   // right side


function spar_chord_f(i, s) = (spar_axis_pt(i, s)[0] - xle(s))/chord(s)*100;
