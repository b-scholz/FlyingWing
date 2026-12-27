// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Drawing helpers for the assembly, exploded and installation views (no airframe geometry)
// =====================================================================
//  Uses: util (cyl_between). Parameters: label_rot, label_scale (design file), $labels (view switch).
// =====================================================================

// text lying flat in XY at p, turned by label_rot (the view's camera turn), scaled by label_scale
module label(txt, p, sz = 16)
  if ($labels) color("Black") translate(p) rotate([0, 0, label_rot])
    linear_extrude(1) text(txt, size = sz*label_scale, halign = "center", valign = "center");
// dashed line p0 -> p1 (rod diameter d): explosion paths, leaders
module dashed(p0, p1, d = 0.6, dash = 3, gap = 2.5) {
  L = norm(p1 - p0); n = floor(L/(dash + gap)); u = (p1 - p0)/L;
  for (i = [0:n]) let(a = i*(dash + gap), b = min(L, a + dash)) if (b > a) cyl_between(p0 + a*u, p0 + b*u, d, $fn = 8);
}
// a bent wire (pushrod, torque rod, servo lead) through the points pts, diameter d
module wire(pts, d) for (i = [0:len(pts) - 2]) hull() for (p = [pts[i], pts[i + 1]]) translate(p) sphere(d = d, $fn = 10);
