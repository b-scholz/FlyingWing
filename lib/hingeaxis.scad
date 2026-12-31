// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Hinge axis, hinge face and control-surface nose, the control surfaces (elevon, flaperon)
// =====================================================================

// Elevon hinge axis: a straight 3D line, in plan through hinge_pos at the flap section's inboard
// end (s2) and at hinge_axis_s in the tip, in height where the hinges have the most room between the
// skins (HAX_B below), so it stays inside the thin, twisted tip. The flat hinges lie on it, so they are collinear and the elevon turns freely.
// elevon_root: the axis and the elevon start at the root face (s = 0) instead; the root section then
// ends in the hinge face too and the elevon is one part per wing section, joined at the wing joints
// flaperon: a second control surface on the same straight axis, from the root face to the flap section (s2); the
// elevon then runs from s2 into the tip as without it. The hinge face starts at the root face (like elevon_root), the
// root and mid sections end in it, and the flaperon is up to mid_count + 1 vase parts joined by sleeves at the wing joints.
HS2  = HF_ROOT ? 0 : s2;                         // inboard axis station = inboard end of the hinge face
// (elevon_root / flaperon: the inboard axis point is at the end of the root fairing, where the chord is the plain
// wing's, and the axis is extended straight to the root face)
HA0  = HF_ROOT ? root_fillet : s2;
HAC0 = to3d([hinge_pos, fc(hinge_pos, HA0)], HA0);                          // the camber points there
HAC1 = to3d([hinge_pos, fc(hinge_pos, hinge_axis_s)], hinge_axis_s);
HINGE_X0 = HAC0[0];
HINGE_X1 = HAC1[0];
HAX_L = hinge_axis_s - HA0;                      // span between the two axis points
function hinge_x_mm(s) = lerp(HINGE_X0, HINGE_X1, (s - HA0)/HAX_L);
function hinge_pt(s)   = let(t = (s - HA0)/HAX_L) [lerp(HAX0[0], HAX1[0], t), lerp(HAX0[1], HAX1[1], t), s];
// (the same of the line through the two camber points: it sets where the elevon ends)
function hinge_skin_c(s) = let(x = hinge_x_mm(s), y = lerp(HAC0[1], HAC1[1], (s - HA0)/HAX_L)) min(surf_pt(x, s, 1)[1] - y, y - surf_pt(x, s, -1)[1]);
// smallest distance from the axis to the upper / lower skin at s
function hinge_skin(s) = let(x = hinge_x_mm(s), y = hinge_pt(s)[1]) min(surf_pt(x, s, 1)[1] - y, y - surf_pt(x, s, -1)[1]);
// inverse of to3d: panel [x, y] at station s -> normalised [x %, y %]
function from3d(p, s) =
  let(c  = chord(s), th = twist(s),
      fp = piv_f(s), px = xle(s) + c*fp/100, py = c*fc(fp, s)/100,
      dx = (p[0] - px)*cos(th) + (p[1] - py)*sin(th), dy = -(p[0] - px)*sin(th) + (p[1] - py)*cos(th))
  [(dx + px - xle(s))*100/c, (dy + py)*100/c];

// Hinge gap, sealed over the whole throw: the flap section ends in a CONCAVE hinge face and the
// elevon in a CONVEX nose, both surfaces of revolution about the straight hinge axis (radius
// face_r = el_r + hinge_gap and el_r). Turning the elevon about the axis keeps the radial gap
// constant, so the slot stays hinge_gap wide and the surface stays closed at every deflection.
// The nose radius covers the section at the axis (el_r >= h + elevon_nose_clear, h = farther
// skin from the axis) and keeps the elevon skin clear of the face's lips at +-elevon_throw
// (a skin point at radius >= face_r stays clear while face_r cos(throw/2) > h).
// (HAX_U: hinge axis direction, panel frame)
// distance of a panel point p = [x, y] at station s from the axis
function hx_dist(p, s) = let(a = hinge_pt(s), v = [p[0] - a[0], p[1] - a[1], 0], w = v*HAX_U) sqrt(max(0, v*v - w*w));
// in-plane radius (station plane) of the surface of revolution of radius R at polar angle phi
// about the axis point (phi = 180: straight forward); the swept axis stretches the circle in x
function hx_rho(R, phi) = R/sqrt(1 - pow(HAX_U[0]*cos(phi) + HAX_U[1]*sin(phi), 2));
// farther skin from the axis at s (at least 0.5 mm)
function hinge_h(s) = let(x = hinge_x_mm(s), y = hinge_pt(s)[1])
  max(0.5, surf_pt(x, s, 1)[1] - y, y - surf_pt(x, s, -1)[1]);
function el_r(s)   = let(h = hinge_h(s)) max(h + elevon_nose_clear, h/cos(elevon_throw/2) + elevon_nose_clear - hinge_gap);
function face_r(s) = el_r(s) + hinge_gap;
// forward-most points (on the hinge plane) of the concave face and of the convex nose
function face_x(s)    = hinge_x_mm(s) - hx_rho(face_r(s), 180);
function el_nose_x(s) = hinge_x_mm(s) - hx_rho(el_r(s), 180);
// x % where a surface y(f) (normalised) at s first comes within R of the axis, searching aft from
// 2R + 4 mm ahead of the axis; the axis x % itself if it never does (axis outside the section)
function hx_junction(s, R, yf, k) =
  let(fa = min(100, x2f(hinge_x_mm(s), s, k)), f0 = max(0.2, fa - mm2n(2*R + 4, s)),
      g = function(f) hx_dist(to3d([f, yf(f)], s), s) - R)
  g(fa) >= 0 ? fa : g(f0) <= 0 ? f0 : bisect(g, f0, fa, false, 20);
// 2 NW - 1 points (normalised) of the arc of radius R about the axis from panel point pa to pb
// across the front of the axis; scaled to end exactly at pa / pb (where these lie off the circle,
// e.g. the axis left the section, the arc blends between them)
function hx_ang(p, a) = let(t = atan2(p[1] - a[1], p[0] - a[0])) t < 0 ? t + 360 : t;
function hx_arc(s, R, pa, pb) =
  let(a = hinge_pt(s), ta = hx_ang(pa, a), tb = hx_ang(pb, a),
      ka = norm([pa[0] - a[0], pa[1] - a[1]])/hx_rho(R, ta), kb = norm([pb[0] - a[0], pb[1] - a[1]])/hx_rho(R, tb))
  [for (j = [1:2*NW - 1]) let(t = j/(2*NW), ph = lerp(ta, tb, t), r = hx_rho(R, ph)*lerp(ka, kb, t))
     from3d([a[0] + r*cos(ph), a[1] + r*sin(ph)], s)];

// Flap section (wing side): the airfoil ends in the concave hinge face (radius face_r).
function wing_ring(s) =
  let(R = face_r(s),
      fu = hx_junction(s, R, function(f) yu(f, s), 1), fl = hx_junction(s, R, function(f) yl(f, s), -1))
  concat([for (i = [N:-1:0]) let(x = fu*XS[i]/100) [x, yu(x, s)]],
         [for (i = [1:N])    let(x = fl*XS[i]/100) [x, yl(x, s)]],
         hx_arc(s, R, to3d([fl, yl(fl, s)], s), to3d([fu, yu(fu, s)], s)));

// Elevon (separate part): from its convex nose (radius el_r about the hinge axis) to the TE.
// The elevon runs on the straight hinge axis from the flap section into the tip section
// and ends where its chord (TE - axis) is elevon_tip_chord or the skin around the axis is
// thinner than elevon_end_skin, whichever comes first; outboard of it nothing lies
// aft of the hinge face, so its end is free. Vase prints joined by sleeves (EL_J below).
EL_S0 = FP_ALL ? s2 + flap_end_gap/2 : flaperon ? s2 + flap_end_gap : HS2 + flap_end_gap;      // inboard end (flaperon: the gap between the two
                                                                   // surfaces is flap_end_gap, centred on s2)
// flaperon: inboard end, outboard end and the part joints (the wing joints s1 .. mid_s(mid_count - 1))
FP_S0 = flap_end_gap;
FP_S1 = FP_ALL ? s2 - flap_end_gap/2 : FP_SE - flap_end_gap;
FP_J  = flaperon ? concat([FP_S0], [for (k = [0:1:FP_NS - 2]) mid_s(k)], [FP_S1]) : [];
// a hinge face (control surface aft of it) at station s: from HS2 on, except the plain sections between a short
// flaperon and the flap section
function has_face(s) = !FREE && s >= HS2 && (!flaperon || s <= FP_SE || s >= s2);
// does wing section k (0 = root, 1 .. mid_count = the mid sections) end in the hinge face
function sec_face(k) = has_face(k == 0 ? s1/2 : (mid_s(k - 1) + mid_s(k))/2);
FP_N  = max(0, len(FP_J) - 1);                                     // flaperon parts
function fp_name(j) = j == 0 ? "flaperon" : str("flaperon", j + 1);
// the closing outboard end of the control surface at s (flaperon or elevon)
function cs_end(s) = flaperon && s < s2 ? FP_S1 : EL_S1;
// (winglet: the elevon runs to the winglet joint at S, ending flap_end_gap short of the winglet_root's face)
EL_S1 = winglet ? S - flap_end_gap
      : bisect(function(s) min(xte(s) - hinge_x_mm(s) - elevon_tip_chord, hinge_skin_c(s) - elevon_end_skin), two_sec ? s2 : s3, S - 1, false, 18);   // outboard end
// the elevon's parts EL_J[j] .. EL_J[j + 1]: one (2 sections), two (elevon | elevon_tip: joint at s3, or at s1 with 2
// sections and elevon_root), or with elevon_root on 4 sections one per wing section (elevon, elevon2, ..., elevon_tip:
// joints at the wing joints - in two parts the outer one would be taller than the printer)
EL_J  = !EL_TWO ? [EL_S0, EL_S1] : concat([EL_S0], elevon_root ? (two_sec ? [s1] : WJ) : [s3], [EL_S1]);
EL_N  = len(EL_J) - 1;                                             // elevon parts
EL_JS = [for (j = [1:1:EL_N - 1]) EL_J[j]];                        // their joints
function el_name(j) = j == 0 ? "elevon" : j == EL_N - 1 ? "elevon_tip" : str("elevon", j + 1);

// Height of the hinge axis. A twisted, cambered wing's camber line at hinge_pos is a curve in 3D: the line through its two ends
// runs up to 2 mm beside it in between, and on a small wing the hinge slots then come out through the elevon's skin - no lip
// left to glue the hinge to. So the axis is the straight line with the most room to the nearer skin where the hinges lie.
// HAS: about those stations (as given, else near the ends of each part: HS_AUTO, lib/hinges.scad, which needs the axis);
// HAQ: [span fraction, lowest upper skin, highest lower skin] over each slot, from the flex zone to 4.5 mm behind the axis,
// and with HAX_END of extra room at the surfaces' ends, where no hinge is
HAX_END = 1.4;
function ha_ends(J) = [for (j = [0:1:len(J) - 2]) let(m = min(hinge_slot[0]/2 + 20, 0.25*(J[j + 1] - J[j]))) each [J[j] + m, J[j + 1] - m]];
// HA_OUT: the outermost station where the section is still thick enough for a hinge slot with a lip on both sides (HA_SEAT):
// hinges placed automatically stay inside it - the thin end beyond has no hinge, and does not pull the axis toward it either
HA_SEAT = hinge_slot[2] + 2*1.2*line_width + 0.6;
HA_OUT = let(e = EL_S1 - elevon_cap, a = (EL_J[EL_N - 1] + e)/2, w = hinge_slot[0]/2,
             ok = [for (k = [0:40]) let(s = lerp(a, e, k/40), r = ha_room(s + w, 0, min(hinge_slot[1], 4.5))) if (s + w <= EL_S1 && r[1] - r[2] >= HA_SEAT) s])
  len(ok) ? max(ok) : a;
HAS = concat(len(hinge_stations) ? [for (f = hinge_stations) lerp(EL_S0, EL_S1 - elevon_cap, f)] : [for (s = ha_ends(EL_J)) min(s, HA_OUT)],
             !flaperon ? [] : len(flaperon_hinge_stations) ? [for (f = flaperon_hinge_stations) lerp(FP_S0, FP_S1 - elevon_cap, f)] : ha_ends(FP_J));
function ha_room(s, e, d) = let(q = [for (m = [0:4]) let(x = hinge_x_mm(s) + lerp(-hinge_tpu[2]/2, d, m/4)) [surf_pt(x, s, 1)[1], surf_pt(x, s, -1)[1]]])
  [(s - HA0)/HAX_L, min([for (a = q) a[0]]) + e, max([for (a = q) a[1]]) - e];
HAQ = concat([for (s = HAS, k = [-1, 0, 1]) ha_room(s + k*hinge_slot[0]/2, 0, min(hinge_slot[1], 4.5))],
             [for (s = [flaperon ? FP_S0 : EL_S0, EL_S1 - elevon_cap]) ha_room(s, HAX_END, 0)]);
// for a slope b (mm over HAX_L): [the room to the nearer skin, the line's height at HA0]
// (fuselage servos: their shafts lie on the axis, and the pod, its bay and the cavity round them leave no room to move it)
HAX_FS = servo_place == "fuselage" ? 0.09 : 1000;
function hax_fit(b) = let(u = min([for (q = HAQ) q[1] - b*q[0]]), l = max([for (q = HAQ) q[2] - b*q[0]]),
                          c = HAC0[1] + (b - HAC1[1] + HAC0[1])*HA0/HAX_L,             // (as high at the root face as the camber points' line)
                          h = max(c - HAX_FS, min(c + HAX_FS, (u + l)/2))) [min(u - h, h - l), h];
function hax_slope(lo, hi, it = 28) = it == 0 ? (lo + hi)/2 :            // (the room is concave in the slope)
  let(a = lerp(lo, hi, 0.4), b = lerp(lo, hi, 0.6)) hax_fit(a)[0] < hax_fit(b)[0] ? hax_slope(a, hi, it - 1) : hax_slope(lo, b, it - 1);
HAX_B = hax_slope(HAC1[1] - HAC0[1] - 20, HAC1[1] - HAC0[1] + 20);
HAX0 = [HINGE_X0, hax_fit(HAX_B)[1], HA0];
HAX1 = [HINGE_X1, hax_fit(HAX_B)[1] + HAX_B, hinge_axis_s];
HAX_U = unit(HAX1 - HAX0);
function el_axis(s) = from3d([hinge_x_mm(s), hinge_pt(s)[1]], s);  // axis point, normalised
// largest in-plane nose / face extent ahead of the axis over a span range (rib-free zones)
function hx_ext(fr, sa, sb) = max([for (k = [0:24]) hx_rho(fr(lerp(sa, sb, k/24)), 180)]);
// front of the elevon's lower skin clear of the face at full throw (horn flange front): as far
// behind the axis as a 5 deg steeper line than the throw from the axis gap to the lower skin
function el_horn_x(s) = hinge_x_mm(s) + hinge_gap/2 + (hinge_pt(s)[1] - surf_pt(hinge_x_mm(s), s, -1)[1])*tan(elevon_throw + 5);
// the outboard end closes over elevon_cap: thickness scales to the camber line
function el_k(s) = let(e = cs_end(s), u = clamp01((s - (e - elevon_cap))/elevon_cap)) 0.04 + 0.96*(1 - u*u);
// elevon section eroded by d (normalised inset dn): eroded airfoil cut by the nose arc of el_r - d
// (erosion of an intersection = intersection of the erosions)
function el_eroded_ring(s, d) =
  let(dn = mm2n(d, s), r = el_r(s) - d,
      xu = hx_junction(s, r, function(f) yu_in(f, s, dn), 1), xl = hx_junction(s, r, function(f) yl_in(f, s, dn), -1),
      xe = find_x1(s, dn, max(xu, xl), 99.8, mm2n(line_width + 0.1, s)),
      cl = function(x, u, l) let(m = (u + l)/2) [max(m + 1e-4, u), min(m - 1e-4, l)])
  concat([for (i = [N:-1:0]) let(x = xu + (xe - xu)*(1 - cos(90*i/N))) [x, cl(x, yu_in(x, s, dn), yl_in(x, s, dn))[0]]],
         hx_arc(s, r, to3d([xu, yu_in(xu, s, dn)], s), to3d([xl, yl_in(xl, s, dn)], s)),
         [for (i = [0:N])    let(x = xl + (xe - xl)*(1 - cos(90*i/N))) [x, cl(x, yu_in(x, s, dn), yl_in(x, s, dn))[1]]]);
function elevon_ring(s) =
  let(k = el_k(s), r = el_r(s),
      xu = hx_junction(s, r, function(f) yu(f, s), 1), xl = hx_junction(s, r, function(f) yl(f, s), -1),
      sc = function(x, y) [x, fc(x, s) + k*(y - fc(x, s))])
  concat([for (i = [N:-1:0]) let(x = xu + (100 - xu)*(1 - cos(90*i/N))) sc(x, yu(x, s))],
         [for (q = hx_arc(s, r, to3d([xu, yu(xu, s)], s), to3d([xl, yl(xl, s)], s))) sc(q[0], q[1])],
         [for (i = [0:N])    let(x = xl + (100 - xl)*(1 - cos(90*i/N))) sc(x, yl(x, s))]);

// elevon hinges: aft direction across the hinge axis (planform) and the axis direction
EL_AFT = unit([HAX_L, 0, -(HINGE_X1 - HINGE_X0)]);
EL_HD  = unit([HINGE_X1 - HINGE_X0, 0, HAX_L]);
// largest extent of the hinge face ahead of the axis (rib-free zone of the hinge-face sections, lightening holes)
FACE_EXT = hx_ext(function(s) face_r(s), HS2, S - TCAP);
// elevon: no ribs in the convex nose, a web EL_LEW + hinge_gap/2 behind the axis
EL_LEW = 3;
