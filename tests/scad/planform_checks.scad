// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// Invariants of the planform (lib/planform.scad) and the lifting line (lib/estimate.scad) for whatever design is
// loaded before this file (tests/scad/test_planform_*.scad include a design, set part = "none", then this file).
// The checks hold for every design; those that need a plain planform test the design's switches first.

plain_chord = len(chord_stations) == 0;
plain_twist = !LS_ON && len(twist_stations) == 0 && len(elastic_twist) == 0;
dx = 1e-4;
d_ds = function(f, s) (f(s + dx) - f(s - dx))/(2*dx);
grid = [for (i = [0:40]) i*S/40];

// --- stations and span fraction
check_near("eta_span: root face at bw / (span/2), tip at 1", [eta_span(0), eta_span(S)], [ETA0, 1], 1e-12);
check("af_seg: t in [0, 1], segment index in range", len([for (s = grid) let(q = af_seg(s))
      if (q[0] < 0 || q[0] > AF_N - 2 || q[1] < 0 || q[1] > 1) 1]) == 0, [for (s = grid) af_seg(s)]);
check_near("af_blend: at the first station the first airfoil's alpha0", af_blend(airfoils[0][0]*S, function(i) airfoils[i][2][2]),
           airfoils[0][2][2], 1e-9);
check_near("af_blend: at the last station the last airfoil's alpha0", af_blend(S, function(i) airfoils[i][2][2]),
           airfoils[AF_N - 1][2][2], 1e-9);

// --- chord
if (plain_chord) check_near("chord_b(0) = root_chord (no chord_stations)", chord_b(0), root_chord, 1e-9);
check("chord > 0 along the panel", min([for (s = grid) chord(s)]) > 0, min([for (s = grid) chord(s)]), "> 0");
if (plain_chord) check("elliptic chord falls monotonically", len([for (i = [1:len(grid) - 1])
      if (chord_ell(grid[i]) > chord_ell(grid[i - 1]) + 1e-9) 1]) == 0, [for (s = grid) chord_ell(s)]);
check_near("chord = xte - xle", [for (s = grid) chord(s)], [for (s = grid) xte(s) - xle(s)], 1e-9);

// --- spar line and the root fairing
s_lin = max(0, S - TCAP - 1);
check_near("the main spar line is straight at the sweep angle (outside the tip cap)", x_ax(s_lin) - x_ax(0),
           s_lin*tan(sweep), 1e-9);
check_near("x_c4 = x_ax without sweep_stations", len(sweep_stations) == 0 ? x_c4(S/2) - x_ax(S/2) : 0, 0, 1e-9);
if (root_fillet > 0) {
  check_near("fairing: LE back on the base wing at root_fillet", xle(root_fillet + 1) - xle_b(root_fillet + 1), 0, 1e-9);
  check_near("fairing: TE stays on the base TE at the root face", xte(0), xte_b(0), 1e-9);
  check_near("fairing: LE slope at the root face = body_root_slope", -d_ds(function(s) xle(s), dx), -body_root_slope, 0.05);
  check_near("fairing: LE C1 where it meets the wing", d_ds(function(s) xle(s), root_fillet), d_ds(function(s) xle_b(s), root_fillet), 1e-3);
}
check("planform slopes printable (|dx/ds| <= 1, the vase-print limit)", PF_SLOPE[0] <= 1 + 1e-9 && PF_SLOPE[1] <= 1 + 1e-9, PF_SLOPE, "<= 1");

// --- twist (nose-down +, about the main spar)
check_near("no twist at the root", twist_fl(0), 0, 1e-9);
if (plain_twist) check_near("twist at the tip = washout (Prandtl polynomial)", twist(S), washout, 1e-6);

// --- sections
xs = [for (i = [0:50]) 2*i];
for (s = [0, S/3, 2*S/3]) check(str("upper surface above lower (s = ", s, ")"), min([for (x = xs) yu(x, s) - yl(x, s)]) >= 0,
                                min([for (x = xs) yu(x, s) - yl(x, s)]), ">= 0");
tmax = max([for (x = [0:0.5:100]) thick(x, 0)])/chord(0)*100;
check_near("root section thickness = the root airfoil's t/c x root_thickness_scale",
           tmax, polar_root[0]*root_thickness_scale, 0.03*polar_root[0] + 2*te_thickness/chord(0)*100);

// --- areas and the lifting line
AREA_FINE = 2*sumv([for (i = [0:399]) let(s = (i + 0.5)*S/400) chord(s)*S/400]) + AREA_BODY;
check_rel("wing area: the 32-strip sum matches a fine integration", AREA, AREA_FINE, 0.005);
check_near("aspect ratio = span^2 / area", AR, span*span/AREA, 1e-9);
check_near("Gaussian elimination solves the lifting-line system", LL_M*LL_AA, LL_RA, 1e-9);
a0 = LL_A2;  hb = a0/(PI*AR);
check_rel("3D lift slope close to Helmbold's for the aspect ratio", LL_CLA, a0/(sqrt(1 + hb*hb) + hb), 0.06);
check_near("CL at the design incidence = cl_design", PI*AR*(LL_AT[0] + LL_ALPHA*LL_AA[0]), cl_design, 1e-9);
check("span efficiency in (0, 1]", ll_e(cl_design) > 0 && ll_e(cl_design) <= 1 + 1e-9, ll_e(cl_design), "(0, 1]");
check_near("load weights: elliptic and bell are 1 at the centre, 0 at the tip", [w_np(0), w_bell(0), w_bell(1)], [1, 1, 0], 1e-12);
