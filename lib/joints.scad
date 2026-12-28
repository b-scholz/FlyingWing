// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Flush sleeve joints between vase parts (airfoil erosion, C sleeve, inset neck)
// =====================================================================

// ---------------------------------------------------------------------
//  Flush sleeve joints (no spacers). Above the joint plane sj the lower
//  section's skin continues for joint_len as a C-shaped sleeve: 2 fused vase
//  lines (SL_W), outer surface = the airfoil, no ribs inside, open at x_t
//  (near the TE where the inset neck would get too thin, or 3 mm ahead of the
//  hinge face). The upper section's bottom end (neck) is inset by SL_D =
//  SL_W + joint_gap ahead of x_t + joint_gap over joint_len and widens back
//  at 45 deg; it slides into the sleeve so the outside is flush. Ribs, spar
//  tubes and nose spokes of both sections start / end at sj and butt against
//  each other, so nothing starts in mid-air. Glue: 30 min epoxy (lap shear
//  over the whole skin loop + the butted ribs and tubes).
// ---------------------------------------------------------------------
// airfoil eroded by d (exact Minkowski erosion), clamped where it pinches at the TE
function eroded_ring(s, d) =
  let(dn = mm2n(d, s),
      xc = find_x1(s, dn, 30, 99.8, mm2n(line_width + 0.1, s)),
      x0 = find_x0(s, dn, dn, xc*0.5),
      xm = [for (i = [0:N]) x0 + (xc - x0)*(1 - cos(90*i/N))])
  concat(
    [for (i = [N:-1:1]) let(u = yu_in(xm[i], s, dn), l = yl_in(xm[i], s, dn), m = (u + l)/2) [xm[i], max(m + 1e-4, u)]],
    [[x0, (yu_in(x0, s, dn) + yl_in(x0, s, dn))/2]],
    [for (i = [1:N])    let(u = yu_in(xm[i], s, dn), l = yl_in(xm[i], s, dn), m = (u + l)/2) [xm[i], min(m - 1e-4, l)]]
  );
SL_W = 2*line_width;                    // sleeve wall: 2 fused vase lines
SL_D = SL_W + joint_gap;                // neck inset
SL_H = joint_len + SL_D;                // sleeve height above the joint plane (incl. the 45 deg flare)
// neck inset at s for the joint at sj: constant over joint_len, then back to 0 at 45 deg
function sl_n(s, sj) = s <= sj + joint_len ? SL_D : max(0, SL_D - (s - sj - joint_len));
// aft end of the sleeve (panel x): where the inset neck gets too thin, at a hinge face 3 mm ahead of it if that comes first
function sl_xn(s) = let(f = find_x1(s, mm2n(SL_D, s), 30, 99.8, mm2n(1.0, s))) to3d([f, fc(f, s)], s)[0];
function sl_xt(s, kind) = kind == "face" ? min(face_x(s) - 3, sl_xn(s)) : sl_xn(s);
// the joint kind of each joint plane: open at the TE (root -> mid) or ahead of the hinge face
// ("face" where either section at the joint ends in the hinge face: the sleeve and neck stop 3 mm ahead of it)
function sl_kind(sj) = has_face(sj - 0.5) || has_face(sj + 0.5) ? "face" : "te";
// joint profile: [outer ring(s), eroded ring(s, d), aft end x_t(s)]
function wing_joint(sj) = let(kind = sl_kind(sj))
  [function(s) foil_ring(s), function(s, d) eroded_ring(s, d), function(s) sl_xt(s, kind)];
// elevon: open aft where the inset elevon would keep < 1 mm inside
function el_xt(s) = let(a = el_axis(s), f = find_x1(s, mm2n(SL_D, s), a[0] + 5, 99.8, mm2n(1.0, s))) to3d([f, fc(f, s)], s)[0];
EL_JOINT = [function(s) elevon_ring(s), function(s, d) el_eroded_ring(s, d), function(s) el_xt(s)];
module sl_box(sj, XT, dx, lo, hi)
  rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
    polygon([[-1000, sj + lo], [XT(sj) + dx, sj + lo],
             [XT(sj + SL_H) + dx, sj + SL_H + hi], [-1000, sj + SL_H + hi]]);
function sl_ss(sj, pre = 0) = concat(pre > 0 ? [sj - pre] : [], [for (i = [0:8]) lerp(sj, sj + joint_len, i/8)],
                                     [for (i = [1:6]) sj + joint_len + SL_D*i/6], pre > 0 ? [sj + SL_H + pre] : []);
module sl_eroded(ss, sj, off, ER) loft([for (s = ss) ring3d(ER(s, max(0.02, sl_n(s, sj) - off)), s)]);
// C sleeve on top of the lower part (sj = its top station; J = joint profile, default: wing)
module sleeve_band(sj, J = undef) let(J = is_undef(J) ? wing_joint(sj) : J)
  intersection() {
    // ends where the chamfered top gets thinner than one line
    sl_box(sj, J[2], 0, 0, -(SL_D - joint_gap - line_width) - joint_gap);
    difference() {
      loft([for (s = sl_ss(sj)) ring3d(J[0](s), s)]);
      sl_eroded(sl_ss(sj, 0.5), sj, joint_gap, J[1]);
    }
  }
// material removed from the upper part's bottom end (sj = its bottom station)
module neck_cut(sj, J = undef) let(J = is_undef(J) ? wing_joint(sj) : J)
  intersection() {
    sl_box(sj, J[2], joint_gap, -1, 0);
    difference() {
      translate([-1000, -1000, sj - 1]) cube([2000, 2000, SL_H + 1]);
      sl_eroded(sl_ss(sj, 1), sj, 0, J[1]);
    }
  }
// keeps the children below the span station z (rib / spoke slits end at the joint plane)
module below(z, on = true) if (on) intersection() { children(); translate([-1000, -1000, -1000]) cube([2000, 2000, 1000 + z]); } else children();

