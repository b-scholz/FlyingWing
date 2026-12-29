// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Payload in the drop bay (lib/dropbay.scad): its model, its fit under the joiner and through the slot,
//  the door's mass estimate
// =====================================================================
//  Uses: dropbay, fuselage (cav_ceil, cav_a, b_ye), joiners (joiner_p0, joiner_d, JOINER_T).
// =====================================================================
// ---- the payload (payload = [mass g, X of its centre], payload_size = [length, diameter]: a bottle lying along X) on the
// door's plug, and its fit: clearance to the cavity ceiling / the joiner over its length, to the cavity sides at its
// mid height, and the slot's full-width length it must drop through
PL_L = payload_size[0]; PL_D = payload_size[1];
PL_NL = len(payload_size) > 2 ? payload_size[2] : 0;        // neck (shoulder + cap) length at the front, its diameter
PL_ND = len(payload_size) > 3 ? payload_size[3] : PL_D;
PL_X = [payload[1] - PL_L/2, payload[1] + PL_L/2];
// bottle radius at X: the neck at the front (cos^2 shoulder from the cap to the body), the body behind it
function pl_r(X) = let(u = X - PL_X[0]) u < 0 || u > PL_L ? 0 : u >= PL_NL ? PL_D/2
  : PL_ND/2 + (PL_D - PL_ND)/2*pow(sin(90*clamp01((u - 0.4*PL_NL)/(0.6*PL_NL))), 2);
PL_ZB = DR_ON ? max([for (k = [0:10]) dr_floor(lerp(PL_X[0], PL_X[1], k/10), 0)]) + drop_clear + 1 : 0;   // resting on the plug
PL_ZC = PL_ZB + PL_D/2;
// joiner underside at X (sleeves round the rods and the ribs under the plate), 1e3 where there is none
function jn_low(X) = min(concat([1e3], [for (i = [0, 1]) let(p = joiner_p0(i), d = joiner_d(i)) if (abs(X - p[0]) <= (d + 4)/2) p[2] - (d + 4)/2],
                                X >= joiner_p0(0)[0] && X <= joiner_p0(1)[0] ? [JOINER_T - joiner_plate - joiner_rib_h] : [],
                                drop_bay && X >= JB_X[0] && X <= JB_X[1] ? [JB_Z0] : []));   // (joiner_base hanging under the sleeves)
// [ceiling / joiner clearance over the top, side clearance at mid height, slot length margin, slot width margin over the
// bottle's profile] (the slot must pass the bottle where it lies, its neck in the slot's narrowing front)
PL_FIT = DR_ON && payload[0] > 0 ? let(xs = [for (k = [0:40]) lerp(PL_X[0], PL_X[1], k/40)],
    top = min([for (X = xs) min(cav_ceil(X, 0), jn_low(X)) - (PL_ZC + pl_r(X))]),
    side = min([for (X = xs) cav_a(X) - pl_r(X)]))
  [top, side, min(PL_X[0] - DR_X0, DR_X1 - PL_X[1]), min([for (X = xs) dr_wi(X) - drop_clear - pl_r(X)])] : [0, 0, 0, 0];
module payload_model() if (DR_ON && payload[0] > 0)
  rotate_extrude_x() polygon(concat([[PL_X[0], 0]], [for (k = [0:40]) let(X = lerp(PL_X[0], PL_X[1], k/40)) [X, max(0.5, pl_r(X))]], [[PL_X[1], 0]]));
module rotate_extrude_x() translate([0, 0, PL_ZC]) rotate([0, 90, 0]) rotate_extrude($fn = 48) mirror([1, -1]) children();   // (polygon [X, r] -> [r, X], X along the axis)
// mass of the door (vase: shell + rib webs, as the hatches) + the pivot plate
DR_EST = !DR_ON ? [0, 0] : let(n = 30, dx = (DR_XS[1] - DR_XS[0])/n,
    m = [for (j = [0:n - 1]) let(X = DR_XS[0] + (j + 0.5)*dx, r = dr_ring(X))
           [X, (perim(r)*body_lw + area2d(r)*2*sqrt(2)/ribgrid*2*body_lw)*dx*rho_body/1000]],
    pl = 2*sumv([for (j = [0:9]) dk_w(lerp(DK_X1, DK_X0, (j + 0.5)/10))])*drop_hook[0]/10*drop_hook[1]*rho_body/1000,
    ms = sumv([for (e = m) e[1]]) + pl)
  [ms, (sumv([for (e = m) e[0]*e[1]]) + pl*(DK_X1 + DK_X0)/2)/ms];
