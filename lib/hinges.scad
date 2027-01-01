// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Elevon hinges: printed TPU flat hinges in slots in the flap section's
//  hinge face and in the elevon's LE, on the straight hinge axis
// =====================================================================

// ---------------------------------------------------------------------
//  Each hinge sits in a slot hinge_slot[2] thick on the hinge axis: from the
//  flap section's concave hinge face forward and from the elevon's convex nose
//  aft (to hinge_slot[1] behind the axis). The TPU flex zone lies on the axis,
//  inside the elevon nose: the nose is relieved by a fan (+-HS_TM about the
//  axis) so it turns around the fixed wing-side leaf, and the elevon pivots
//  about the centre of its nose arc (constant gap). Around each slot the part
//  is printed solid (vase mode): the rib slits are removed and replaced by
//  vertical webs parallel to the hinge axis, one double line (HS_P) apart, from
//  both skins to 2 lines short of the slot (or fan), so their lines fuse. At the
//  print bottom of each zone the webs grow from the skins at rib_taper_angle;
//  the slot itself starts once the zone is solid.
// ---------------------------------------------------------------------
HS_P = 2*line_width + slit_w;                     // web pitch
HS_W = hinge_slot[0];
HS_T = hinge_slot[2];
// (hinge_stations = [], flaperon_hinge_stations = []: two per part, near its ends: HS_AUTO, HS_AUTOF). HS_FREE / HS_FREEF: where
// slot zones may lie in each elevon / flaperon part - clear of the servo's horn at the driven end, the
// joint pins and sleeves and the closing end; HS_AP: the wing servo's horn pad and bay, between them no hinge
HS_AZ = HS_W/2 + (hinge_slot[1] + 8)*abs(HAX_U[0]);                // half a slot zone (hs_span, with some margin)
HS_AP = WS ? [HP_S0, max(HP_S1, SV_CC[1] + servo_size[0]/2 + 2)] : [0, 0];
HS_DR = FS ? max(8, FSV_ARM[1] + FSV_ARM[0]*abs(HAX_U[0]) + 5) : 8;  // the driven end: the horn's slot + 3 mm
HS_FREE = [for (j = [0:EL_N - 1]) [EL_J[j] + (j > 0 ? elevon_pin[1] + 3 : flaperon ? 8 : HS_DR),
                                   j == EL_N - 1 ? min(EL_S1 - elevon_cap - 4, HA_OUT + HS_AZ + 2) : EL_J[j + 1] - elevon_pin[1] - 3]];
HS_FREEF = !flaperon ? [] : [for (j = [0:FP_N - 1]) [FP_J[j] + (j > 0 ? SL_H + 1 : HS_DR), FP_J[j + 1] - (j == FP_N - 1 ? elevon_cap + 4 : 3)]];
function hs_auto(free, ap, m = 9) = [for (j = [0:1:len(free) - 1]) let(f = free[j], l0 = f[0] + HS_AZ + (j > 0 ? m : 9), h = f[1] - HS_AZ - 2, w = h - l0,
                                                 l = ap[1] > f[0] && ap[0] < f[1] ? max(l0, ap[1] + HS_AZ + 9) : l0)
                               each l > l0 ? [l, max(h, l + 2*HS_AZ + 11)] : [l0 + 0.1*w, l0 + 0.9*w]];
HS_AUTO = hs_auto(HS_FREE, HS_AP);
HS_AUTOF = hs_auto(HS_FREEF, [0, 0], 2);
// joints inside a control surface: the part below reaches SL_H beyond them as a sleeve with the hinge face on it; a slot zone there cuts it apart
HS_JS = [for (sj = WJ) if ((sj > EL_S0 + 5 && sj < EL_S1 - 5) || (flaperon && sj > FP_S0 + 5 && sj < FP_S1 - 5)) sj];
function hs_on_joint(i) = let(z = hs_span(i)) len([for (sj = HS_JS) if (z[0] < sj + SL_H && z[3] > sj - 1) 1]) > 0;
// hinge centre stations: the flaperon's (flaperon_hinge_stations, fractions of its span), then the elevon's
HS_SS = FREE ? [] : concat(!flaperon ? [] : len(flaperon_hinge_stations) ? [for (f = flaperon_hinge_stations) lerp(FP_S0, FP_S1 - elevon_cap, f)] : HS_AUTOF,
               len(hinge_stations) ? [for (f = hinge_stations) lerp(EL_S0, EL_S1 - elevon_cap, f)] : HS_AUTO);
HS_N = len(HS_SS);
HS_TM = elevon_throw + 3;                         // half angle of the fan relief in the elevon nose
function hs_s(i) = HS_SS[i];
// opening of the slot (panel X: face / nose front) and the direction into the material
function hs_ref(side, s) = side == "wing" ? face_x(s) : el_nose_x(s);
function hs_dir(side) = side == "wing" ? -1 : 1;
// deep end of a slot D deep: measured from the face (wing) or from the axis (elevon)
function hs_deep(side, s, D) = side == "wing" ? face_x(s) - D : hinge_x_mm(s) + D;
// half thickness of the cut (slot, fan) at panel offset dx from the axis (elevon: the fan ahead of it)
function hs_half(side, dx) = HS_T/2 + (side == "elevon" ? max(0, -dx*HS_AF[0])*tan(HS_TM) : 0);
// slot depth: wing side up to hinge_slot[1], but the zone (2 web pitches beyond the slot)
// stays 1 mm clear of the rear spar tube
HS_RT = tube_r(rear_spar_d) + tube_slit_w/2 + line_width;                     // rear tube outer radius
// both sides: at least 2 lines (HS_P) of material between the slot and either skin at its deep end
// (on the flap section measured from the inset skin of its bottom end, see neck_cut)
function hs_skin_ok(side, i, D) =
  let(sc = hs_s(i))
  min([for (k = [0:6]) let(s = lerp(sc - HS_W/2 - 2.5, sc + HS_W/2 + 2.5, k/6), x = hs_deep(side, s, D),
                          yp = hinge_pt(s)[1])
         min(surf_pt(x, s, 1)[1] - (yp + HS_T/2), (yp - HS_T/2) - surf_pt(x, s, -1)[1])
           - (side == "wing" && x < sl_xt(s, "face") + joint_gap ? hs_neck(s) : 0)]) - HS_P;
// inset of the wing's bottom ends (flap at s2, tip at s3) at station s
// (every wing joint with a hinge face: the section above it starts with the inset neck)
function hs_neck(s) = max(concat([0], [for (sj = WJ) if (sl_kind(sj) == "face" && sj < S && s >= sj && s <= sj + SL_H) sl_n(s, sj)]));
function hs_depth_skin(side, i) =
  let(d = hs_skin_ok(side, i, hinge_slot[1]) >= 0 ? hinge_slot[1] : bisect(function(D) hs_skin_ok(side, i, D), 1, hinge_slot[1], false, 16))
  // (a thin wing: rather a lip of one line than a leaf too short for its glue holes)
  d >= HS_DMIN ? d : max(d, hs_skin_ok(side, i, HS_DMIN) + HS_LIP >= 0 ? HS_DMIN : bisect(function(D) hs_skin_ok(side, i, D) + HS_LIP, 1, HS_DMIN, false, 16));
HS_DMIN = min(hinge_slot[1], hinge_tpu[2]/2 + 1.5 + hinge_tpu[3] + 1.5 + 0.6);  // depth behind the axis for one row of glue holes
HS_LIP = HS_P - 1.2*line_width;
HS_NOTCH = 0.02;                                  // a web with no room beside a thin lip: a nick this deep in the skin (deeper, the lip is thinner than its line)
function hs_depth(side, i) =
  let(ds = hs_depth_skin(side, i))
  side == "elevon" ? ds :
  let(sc = hs_s(i), ss = [for (k = [0:6]) lerp(sc - HS_W/2 - 8, sc + HS_W/2 + 2, k/6)])
  min(concat([ds],
             [for (s = ss) if (s <= rear_spar_end + 2) face_x(s) - spar_axis_pt(1, s)[0] - HS_RT - 1 - 2*HS_P - slit_w],
             // (beside the wing servo's bay, a diamond: the zone's webs would cut the bay's roof and floor into islands)
             [max(1, hs_bay(i))]));
// room for slot i's depth between the wing servo's bay (a diamond, bay_hd()) and the hinge face, with the zone's webs (99: not beside it)
// (over the zone's whole span, hs_span: the webs start growing in below the slot, by the hinge's sweep and their taper - looked at
// from a fixed 8 mm below it, webs of a long wing's hinge cut the bay's roof from its rear wall; and at the bay's widest station)
function hs_bay(i) = !WS ? 99 : let(c = servo_cell(), hd = bay_hd(), z = hs_span(i))
  min([99, for (s = concat([for (k = [0:6]) lerp(z[0], z[3], k/6)], [min(max(c[1], z[0]), z[3])])) if (abs(s - c[1]) < hd) face_x(s) - (c[0] + hd - abs(s - c[1])) - 2*HS_P - slit_w]);
// webs: from the opening to one beyond the slot end
function hs_nweb(side, i) = ceil((hs_depth(side, i) + (side == "wing" ? 0 : hinge_x_mm(hs_s(i)) - el_nose_x(hs_s(i))))/HS_P) + 1;
HS_TAPER = (4 + 0.5)/tan(rib_taper_angle);                               // webs grow in over this span
// the slots are rectangles in the hinge frame (HS_W along the axis, depth across it), so in
// span they reach HS_SW beyond +-HS_W/2 at their deep end (hinge sweep)
EL_RMAX = hx_ext(function(s) face_r(s), flaperon ? FP_S0 : EL_S0, EL_S1);                  // largest face extent ahead of the axis
HS_SW = (hinge_slot[1] + EL_RMAX)*abs(HINGE_X1 - HINGE_X0)/norm([HINGE_X1 - HINGE_X0, HAX_L]) + 0.3;
// [zone start, solid from, -, zone end] along the span
function hs_span(i) = let(sc = hs_s(i)) [sc - HS_W/2 - HS_SW - 1 - HS_TAPER, sc - HS_W/2 - HS_SW, sc + HS_W/2, sc + HS_W/2 + HS_SW + 1];
// hinge frame at station s: x across the axis (aft, in plan), y up, z along the 3D hinge axis
HS_AX = unit(hinge_pt(s3) - hinge_pt(s2));
HS_AF = unit(cross([0, 1, 0], HS_AX));
// shear in the hinge frame that turns the spanwise ends of slots and hinges chordwise (panel x):
// the local direction (1, 0, HS_K) maps to a panel vector without a span component
HS_K  = -HS_AF[2]/HS_AX[2];
HS_SH = [[1, 0, 0, 0], [0, 1, 0, 0], [HS_K, 0, 1, 0], [0, 0, 0, 1]];
// (the slots': their thickness too without a span component - else a slot's floor, tilted by the axis' slope, opens as a hair along
// one side first)
HS_SHS = [[1, 0, 0, 0], [0, 1, 0, 0], [HS_K, -cross(HS_AX, HS_AF)[2]/HS_AX[2], 1, 0], [0, 0, 0, 1]];
function hs_frame(s) = let(o = hinge_pt(s), u = HS_AF, v = cross(HS_AX, HS_AF), w = HS_AX)
  [[u[0], v[0], w[0], o[0]], [u[1], v[1], w[1], o[1]], [u[2], v[2], w[2], o[2]], [0, 0, 0, 1]];
// flat hinge length across the axis: as long as both slots allow (0.3 mm short of each slot bottom)
function hs_len(i) = face_r(hs_s(i)) + hs_depth("wing", i) + hs_depth("elevon", i) - 0.6;
HS_LW = HS_W - 0.5;                               // hinge width along the axis
// glue key holes across the leaf width: up to 3 in a row, 1.5 mm from the edges
HS_NZ = max(1, min(3, floor((HS_LW - 3 - hinge_tpu[3])/(hinge_tpu[3] + 1.5)) + 1));
function hs_zs() = HS_NZ == 1 ? [0] : [for (k = [0:HS_NZ - 1]) (k - (HS_NZ - 1)/2)*(HS_LW - 3 - hinge_tpu[3])/(HS_NZ - 1)];
function hs_x0(i) = -(face_r(hs_s(i)) + hs_depth("wing", i) - 0.3);   // wing-side end (hinge frame x)

// ---------------------------------------------------------------------
//  TPU flat hinge i in the hinge frame (x across the axis, aft; y up; z along
//  the axis): a leaf hinge_tpu[0] thick, thinned from the top to hinge_tpu[1]
//  over hinge_tpu[2] centred on the axis (the flex zone spans the hinge gap),
//  with glue key holes through both leaves where they are glued in (adhesive
//  rivets: TPU bonds poorly, so the glue locks it mechanically): in the wing
//  slot ahead of the face and in the elevon slot behind the fan. Printed flat,
//  groove up.
// ---------------------------------------------------------------------
function hs_holes(i) =
  let(T = hinge_tpu, r = T[3]/2, x0 = hs_x0(i), x1 = x0 + hs_len(i), fw = face_r(hs_s(i)) + 1.5 + r, f = T[2]/2 + 1.5 + r, p = T[3] + 2.5)
  concat([for (x = [-fw: -p: x0 + 1.5 + r]) x], [for (x = [f: p: x1 - 1.5 - r]) x]);
module tpu_hinge(i) {
  T = hinge_tpu; x0 = hs_x0(i); L = hs_len(i);
  difference() {
    translate([x0, -T[0]/2, -HS_LW/2]) cube([L, T[0], HS_LW]);
    translate([-T[2]/2, -T[0]/2 + T[1], -HS_LW]) cube([T[2], T[0], 2*HS_LW]);
    for (x = hs_holes(i), z = hs_zs())
      translate([x, 0, z]) rotate([90, 0, 0]) cylinder(d = T[3], h = 2*T[0], center = true, $fn = 16);
  }
}
// all hinges of one wing laid flat for printing (groove up); parallelograms (HS_SH) like their slots
module tpu_hinges_print()
  for (i = [0:1:HS_N - 1])
    translate([-hs_x0(i), i*(HS_LW + 4 + abs(HS_K)*25) + HS_LW/2, hinge_tpu[0]/2]) rotate([90, 0, 0]) multmatrix(HS_SH) tpu_hinge(i);
function hs_mass() = hinge_density/1000*sumv([for (i = [0:1:HS_N - 1])
  hs_len(i)*HS_LW*hinge_tpu[0] - hinge_tpu[2]*HS_LW*(hinge_tpu[0] - hinge_tpu[1])
  - len(hs_holes(i))*HS_NZ*PI*pow(hinge_tpu[3]/2, 2)*hinge_tpu[0]]);

// rib-free zone around every slot (subtracted from the rib slits)
// (wing side: the forward edge is a wall_stop - lib/planform.scad - widening toward the camber line, so a rib that leaves
// the zone as the layers go up starts at the skins instead of beside the last web at its full depth; and above the zone's
// end - the print goes up the span - it runs on inside a hat taper, so the ribs that come back there grow in from the
// skins at rib_taper_angle)
module hinge_slot_zones(side)
  for (i = [0:1:HS_N - 1]) let(sp = hs_span(i), d = hs_dir(side), b = (hs_nweb(side, i) + 1)*HS_P + slit_w,
                             se = sp[3] + (thick(30, sp[3])/2 + 2)/tan(rib_taper_angle) + 1)
    if (side == "wing") {
      intersection() {
        rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
          polygon([[hs_ref(side, sp[0]) + 1, sp[0]], [hs_ref(side, sp[0]) - b - 30, sp[0]],
                   [hs_ref(side, sp[3]) - b - 30, sp[3]], [hs_ref(side, sp[3]) + 1, sp[3]]]);
        wall_stop(function(s) hs_ref(side, s) - b, sp[0], sp[3], 0.01, side = 1);
      }
      intersection() {
        rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
          polygon([[hs_ref(side, sp[3] - 1) + 1, sp[3] - 1], [hs_ref(side, sp[3] - 1) - b - 30, sp[3] - 1],
                   [hs_ref(side, se) - b - 30, se], [hs_ref(side, se) + 1, se]]);
        wall_stop(function(s) hs_ref(side, s) - b, sp[3] - 1, se, 0.01, side = 1);
        hat_taper(sp[3]);
      }
    }
    else { rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
      polygon([[hs_ref(side, sp[0]) - d, sp[0]], [hs_ref(side, sp[0]) + d*b, sp[0]],
               [hs_ref(side, sp[3]) + d*b, sp[3]], [hs_ref(side, sp[3]) - d, sp[3]]]);
      wall_stop(function(s) hs_ref(side, s) + b, sp[0], sp[3], 0.01, side = -1);           // (its aft edge: as the wing side's forward one)
      zone_hat(function(s) hs_ref(side, s) - d, function(s) hs_ref(side, s) + d*b, sp[3]);
    }

// span station where slot i starts (its sheared low end runs chordwise at constant s)
function hs_s0(i) = (hinge_pt(hs_s(i)) - HS_W/2*HS_AX)[2];
// webs + slot (subtracted from the part)
module hinge_slot_cuts(side, n = 16)
  for (i = [0:1:HS_N - 1]) let(sp = hs_span(i), d = hs_dir(side), D = hs_depth(side, i)) {
    // webs from the upper (k = 1) and lower (k = -1) skin to 2 lines short of the slot
    // (elevon: below the slot's start HS_S0 they run on to a camber bridge on the slot plane, so the slot opens into the webs'
    // fused lines - stopped short of it there too, they would leave a hollow band its first layer's walls span unsupported)
    for (j = [1:hs_nweb(side, i)], k = [1, -1]) let(
        s0 = hs_s0(i), br = side != "wing" && s0 > sp[0] && s0 < sp[3],
        ss = qsort(concat([for (m = [0:n]) let(s = lerp(sp[0], sp[3], m/n)) if (!br || abs(s - s0 + 0.2) > 0.3) s], br ? [s0 - 0.35, s0 - 0.12] : [])),
        rows = [for (s = ss) let(x = hs_ref(side, s) + d*j*HS_P, sk = surf_pt(x, s, k)[1],
                                 lim = hinge_pt(s)[1] + k*(br && s < s0 - 0.2 ? bridge_h/2
                                                                         : hs_half(side, x - hinge_x_mm(s)) + 1.6*line_width + slit_w/2),
                                 e = k > 0 ? max(lim, sk - 0.3 - (s - sp[0])*tan(rib_taper_angle))
                                           : min(lim, sk + 0.3 + (s - sp[0])*tan(rib_taper_angle)))
                  [x, sk + k, k > 0 ? min(e, sk - HS_NOTCH) : max(e, sk + HS_NOTCH), s]])
      if (max([for (q = rows) k*(q[1] - k - q[2])]) >= 0.4)
        loft([for (q = rows) let(a = min(q[1], q[2]), b = max(q[1], q[2]))
                [[q[0] - slit_w/2, a, q[3]], [q[0] + slit_w/2, a, q[3]], [q[0] + slit_w/2, b, q[3]], [q[0] - slit_w/2, b, q[3]]]]);
    // the slot: a rectangle in the hinge frame, open at the hinge face / nose (sheared so its
    // spanwise ends run chordwise: no closed pocket in any print layer); in the elevon plus the
    // fan relief ahead of the axis (the fixed wing-side leaf turned by up to +-HS_TM)
    let(sc = hs_s(i), R = face_r(sc), r = el_r(sc), F = r + hinge_gap) {
      multmatrix(hs_frame(sc)) multmatrix(HS_SHS) {
        if (side == "wing") translate([-(R + D), -HS_T/2, -HS_W/2]) cube([D + hinge_gap/2, HS_T, HS_W]);
        else translate([-F, -HS_T/2, -HS_W/2]) cube([F + D, HS_T, HS_W]);
      }
      if (side != "wing") {
        hs_el_cut(sc, F, D, [0, 0]);
        // where the slot or its fan comes within 2 lines of a skin (an axis near a flat skin, a thin nose) the cut goes
        // on through it: the sliver of skin left there would be thinner than a line - a separate loop in those layers
        // (each side by itself: grown on the thick side too, the cut would leave a crack inside that lip)
        // (a lip that is too thin only ahead of the axis, beside the fan, is cut there alone: the leaf behind it keeps both lips)
        if (hs_thin(i)) difference() {
          let(aft = hs_gap(i, 0, 0) < line_width)
            hs_el_cut(sc, F, aft ? D : 0, [for (k = [1, -1]) hs_gap(i, k) < line_width ? 2*line_width : 0]);
          hs_fan_room(sp[0] - 1, sp[3] + 1);
        }
      }
    }
  }
// the least material between the elevon's slot (+ fan) and either skin, from half the nose radius ahead of the axis to the
// slot's deep end (closer to the nose the fan opens through the nose's front anyway); side 1: upper, -1: lower skin, 0: the
// less of both; from 0: only behind the axis; thin: less than a line
function hs_gap(i, side = 0, from = undef) = let(sc = hs_s(i), D = hs_depth("elevon", i))
  min([for (k = [0:4], m = [0:8]) let(s = lerp(sc - HS_W/2, sc + HS_W/2, k/4), dx = lerp(from == 0 ? 0 : -el_r(s)/2, D, m/8),
                                     x = hinge_x_mm(s) + dx, yp = hinge_pt(s)[1], h = hs_half("elevon", dx))
         min(side < 0 ? 99 : surf_pt(x, s, 1)[1] - (yp + h), side > 0 ? 99 : (yp - h) - surf_pt(x, s, -1)[1])]);
function hs_thin(i) = hs_gap(i) < line_width;
// the elevon's fan relief (grown by g = [up, down] across the slot plane)
module hs_el_cut(sc, F, D, g) multmatrix(hs_frame(sc)) multmatrix(HS_SHS) translate([0, 0, -HS_W/2]) linear_extrude(height = HS_W)
  polygon([[D, -HS_T/2 - g[1]], [D, HS_T/2 + g[0]], [0, HS_T/2 + g[0]], [-F, HS_T/2 + g[0] + F*tan(HS_TM)], [-F, -HS_T/2 - g[1] - F*tan(HS_TM)], [0, -HS_T/2 - g[1]]]);
module hs_fan_room(sa, sb) let(n = max(2, ceil((sb - sa)/3)))
  loft([for (i = [0:n]) let(s = lerp(sa, sb, i/n)) ring3d(el_eroded_ring(s, 2*line_width), s)]);
// how the hinges sit (lib/report.scad: hinge seats; web/src/wizard.js): [least lip beside a hinge in the elevon, least leaf
// depth in the elevon, least leaf depth in the wing] (mm), and what they need
HS_SEAT = FREE ? [99, 99, 99] : [min([for (i = [0:1:HS_N - 1]) hs_gap(i, 0, 0)]), min([for (i = [0:1:HS_N - 1]) hs_depth("elevon", i)]), min([for (i = [0:1:HS_N - 1]) hs_depth("wing", i)])];
HS_NEED = [line_width, 2.5, 2.5];
