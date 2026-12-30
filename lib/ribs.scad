// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Rib grid, spar channels and tubes, slits, hat tapers (vase-mode construction)
// =====================================================================

// ---------------------------------------------------------------------
//  Rib grid (planform x/s plane, extruded through the thickness)
// ---------------------------------------------------------------------
module diag_lines(xmin, xmax, z0, z1, origin, g = ribgrid) {
  K = ceil((abs(xmax - origin[0]) + abs(xmin - origin[0]) +
            abs(z1 - origin[1]) + abs(z0 - origin[1]))/g) + 1;
  L = 2*K*g;
  translate(origin) for (k = [-K:K]) {
    rotate( 45) translate([-L, k*g/sqrt(2) - slit_w/2]) square([2*L, slit_w]);
    rotate(-45) translate([-L, k*g/sqrt(2) - slit_w/2]) square([2*L, slit_w]);
  }
}

// Spar channel = [x at za, x at zb, za, zb, rib-free half width, "tube",
//                 rod axis point at za, at zb, tube slit radius, spar index i, tube_z_end]
// Note: "tube" channels do NOT cut a 2D slot in slits2d; instead tube_rib_cutter
// replicates the tube + two vertical slits expanded by tube_rib_gap and subtracts it
// from the 3D rib grid so ribs bond directly to the spar tube and its webs.
// The tube's own slits (round the tube, the two webs) are tube_slit_w wide, narrower than the rib slits, so its
// double walls fuse; the ribs end tube_rib_gap (line_width + 0.3) short of it, so their end lines overlap the tube's.
function tube_r(d) = d/2 + spar_clearance/2 + line_width + tube_slit_w/2;
// smallest section depth left around each spar tube along its rod (mm; >= 0: the straight rod stays inside the wing
// everywhere, also where chord_stations / sweep_stations bend the planform): [main, rear]
SPAR_CLR = [for (i = [0, 1]) let(od = 2*(tube_r([main_spar_d, rear_spar_d][i]) + tube_slit_w/2 + line_width))
  min([for (k = [0:20]) let(s = spar_se(i)*k/20, f = spar_chord_f(i, s))
         f <= 0 || f >= 100 ? -99 : thick(f, s) - (od + 2*line_width + 0.5)])];
function channel(i, d, s0, s1, tube_end = undef, free = false) =
  let(za = s0 - 3, zb = s1 + 3,
      zt = is_undef(tube_end) ? zb : min(zb, tube_end),
      pa = spar_axis_pt(i, za), pb = spar_axis_pt(i, zb), pt = spar_axis_pt(i, zt))
  [pa[0], pb[0], za, zb, tube_r(d) + tube_slit_w/2 + line_width + 3, "tube", pa, pt, tube_r(d), i, zt, free];

// ---------------------------------------------------------------------
//  Staggered rib joints (rib_stagger): the camber-line band, where the webs from the upper and the lower skin meet,
//  moves up and down by stg_a on alternate layers (a staircase loft, util.scad: stair_rings), so the web ends of a
//  layer sit on the opposite web of the layer below and the joints overlap instead of stacking into one butt seam.
//  stg_a: rib_stagger x half the local profile thickness, at most what leaves both webs 2 lines long. At every tube channel
//  (spar tubes, hinge-axis tubes) the band bridges the tube's ring slit on both sides: within 2 lines + 1 mm of the tube it
//  moves by stg_tube_a only (the bridges slide up and down the ring's sides, staggered too, but stay on the ring: at most
//  0.6 of the ring radius - half the bridge, less the axis' offset from the camber line), blending 1:1 into the ribs' value.
// ---------------------------------------------------------------------
function stg_tube_a(c, s, x) = let(t = clamp01((s - c[2])/max(1e-6, c[10] - c[2])), ay = lerp(c[6][1], c[7][1], t),
                                   cy = to3d([x, fc(x, s)], s)[1])
  max(0, 0.6*c[8] - bridge_h/2 - abs(ay - cy));
function stg_a(x, s, chs) = rib_stagger <= 0 || x <= 0 || x >= 100 ? 0 :
  let(t = thick(x, s), xm = xle(s) + chord(s)*x/100,
      lim = min(concat([99], [for (c = chs) if (c[5] == "tube")
                 let(ax = lerp(c[6][0], c[7][0], clamp01((s - c[2])/max(1e-6, c[10] - c[2]))))
                 max(stg_tube_a(c, s, x), abs(xm - ax) - (c[8] + 2*line_width + 1))])))
  max(0, min(rib_stagger*t/2, (t - bridge_h)/2 - 2*line_width, lim));
// the band ring at s moved by sg*stg_a
function band_ring_st(s, sg, chs) = let(h = mm2n(bridge_h/2, s)) concat(
  [for (i = [N:-1:0]) let(x = XB[i]) [x, fc(x, s) + sg*mm2n(stg_a(x, s, chs), s) + h]],
  [for (i = [0:N])    let(x = XB[i]) [x, fc(x, s) + sg*mm2n(stg_a(x, s, chs), s) - h]]);
// the band from sa to sb of a part printed on its station s0; ahead of the nose box's aft wall (nose_ribs: the ribs run on
// through the box) there is none: there the ribs end on the forward spoke (lib/nosebox.scad: nose_rib_zone). Toward the
// leading edge the camber line dips below that spoke, and a band there would cut the piece of slit between the two off
// from both skins: a closed void that starts in mid-air.
module stg_band(s0, sa, sb, chs, nose_ribs = false)
  if (!nose_ribs) stg_band_full(s0, sa, sb, chs);
  else difference() {
    stg_band_full(s0, sa, sb, chs);
    let(n = 32, zs = [for (i = [0:n]) lerp(sa - 1, sb + 1, i/n)])
      rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
        polygon(concat([for (z = zs) [xle(z) - 20, z]], [for (i = [n:-1:0]) [nose_x_mm(zs[i]), zs[i]]]));
  }
module stg_band_full(s0, sa, sb, chs) if (rib_stagger <= 0) loft([for (i = [0:16]) let(s = lerp(sa, sb, i/16)) ring3d(band_ring(s), s)]);
  else let(nc = max(2, ceil((sb - sa)/2.5)), cs = [for (j = [0:nc]) lerp(sa, sb, j/nc)],
           P = [for (s = cs) ring3d(band_ring_st(s, 1, chs), s)], M = [for (s = cs) ring3d(band_ring_st(s, -1, chs), s)])
    loft(stair_rings(cs, P, M, s0, 1));

// ---------------------------------------------------------------------
//  Spar hole (spar_style = "sparhole")
// ---------------------------------------------------------------------
function sparhole_ring(s, rng) =
  let(k  = mm2n(sparhole_distance, s), M = 12,
      xs = [for (i = [0:M]) lerp(rng[0], rng[1], i/M)],
      lx = rng[0], ly = fc(lx, s), lr = max(0.1, (yu(lx, s) - yl(lx, s))/2 - k),
      rx = rng[1], ry = fc(rx, s), rr = max(0.1, (yu(rx, s) - yl(rx, s))/2 - k))
  concat(
    [for (i = [M:-1:0]) [xs[i], yu(xs[i], s) - k]],
    [for (t = [90 + 15 : 15 : 270 - 15]) [lx + lr*cos(t), ly + lr*sin(t)]],
    [for (i = [0:M])    [xs[i], yl(xs[i], s) + k]],
    [for (t = [-90 + 15 : 15 : 90 - 15]) [rx + rr*cos(t), ry + rr*sin(t)]]);

function spar_channel(i, s0, s1, tube_end = undef) =
  let(rng = sparholes[i], d = [main_spar_d, rear_spar_d][i])
  spar_style == "tube" ? channel(i, d, s0, s1, tube_end) :
  let(za = s0 - 3, zb = min(s1 + 3, is_undef(tube_end) ? s1 + 3 : tube_end), c = chord(s0),
      hz = (rng[1] - rng[0])/2*c/100 + thick(rng[0], s0)/2 + 2)
  [spar_axis_pt(i, za)[0], spar_axis_pt(i, zb)[0], za, zb, hz, "sparhole", rng];

// Outer contour of a spar tube + its two vertical skin-connecting slits,
// expanded uniformly by `gap` (gap = 0 for the tube slit itself, gap = tube_rib_gap
// for cutting the rib grid so internal ribs connect directly to tube & webs).
module tube_contour(p0, p1, r, gap = 0) {
  cyl_between(p0, p1, 2*(r + gap) + tube_slit_w, $fn = 64);
  rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
    polygon([[p0[0] - tube_slit_w/2 - gap, p0[2]], [p0[0] + tube_slit_w/2 + gap, p0[2]],
             [p1[0] + tube_slit_w/2 + gap, p1[2]], [p1[0] - tube_slit_w/2 - gap, p1[2]]]);
}

module tube_slits(c) {
  dir = (c[7] - c[6])/norm(c[7] - c[6]);
  // (from the channel's flat start c[2] on: the ring's end is square to the swept axis, so below c[2] it would begin as a
  // loose arc before the skin slits reach it - a tube starting inside a part, e.g. the elevon joint pin)
  // (... and up to its flat end c[10], where the webs end: a rod ending inside a part would leave the leading arc loose above)
  intersection() {
    difference() {
      tube_contour(c[6], c[7], c[8], 0);
      cyl_between(c[6] - dir, c[7] + dir, 2*c[8] - tube_slit_w, $fn = 64);
    }
    translate([-2000, -2000, c[2]]) cube([4000, 4000, c[10] - c[2]]);
  }
}

module tube_rib_cutter(c, gap = tube_rib_gap) {
  // the tube (r + gap) and its webs: gap at the skins, widening toward the tube (lib/planform.scad wall_stop), so a rib
  // leaving a web starts at the skin instead of standing beside the web at full depth in its first layer
  cyl_between(c[6], c[7], 2*(c[8] + gap) + tube_slit_w, $fn = 64);
  wall_stop(function(s) spar_axis_pt(c[9], s)[0], c[2], c[10], gap + tube_slit_w/2, function(s) spar_axis_pt(c[9], s)[1]);
  // If the spar tube stops inside this section (c[10] < c[3]), cap the cutter
  // with a hat taper so ribs above the spar end grow smoothly from both skins.
  if (c[10] < c[3] - 0.1) {
    sp_i = c[9]; zt = c[10];
    t_max = thick(spar_chord_f(sp_i, zt), zt)/2 + 2;
    z_cap = zt + t_max/tan(rib_taper_angle) + 1;
    // the cutter cylinder's end cap is square to the swept axis, so on its aft side it
    // ends up to (r + gap)*tan(sweep) before zt: the cap must start below that
    r_cap = c[8] + gap + tube_slit_w;
    intersection() {
      tube_contour(spar_axis_pt(sp_i, zt - r_cap - 1), spar_axis_pt(sp_i, z_cap), c[8], gap);
      hat_taper(zt, pre = r_cap + 1);
    }
  }
}

module band_poly(c, off, hw)
  polygon([[c[0] + off - hw, c[2]], [c[0] + off + hw, c[2]],
           [c[1] + off + hw, c[3]], [c[1] + off - hw, c[3]]]);

module slits2d(xmin, xmax, z0, z1, origin, channels) {
  difference() {
    union() {
      intersection() {
        translate([xmin, z0 - 1]) square([xmax - xmin, z1 - z0 + 2]);
        diag_lines(xmin, xmax, z0 - 1, z1 + 1, origin);
      }
      for (c = channels, sg = [-1, 1]) if (c[5] == "webs") band_poly(c, sg*c[4], slit_w/2);
    }
    for (c = channels) if (c[5] == "webs") {
      if (len(c) < 7) band_poly(c, 0, c[4] - slit_w/2);     // rib-free between the two webs
      else web_zone(c);                                    // (ribs_hinge) ... narrowed to c[6](s) .. c[7](s)
    }
  }
}
// rib-free zone of a "webs" channel c between its webs, narrowed (where given) to start at c[6](s) (the wing: a bridge
// ahead of the local hinge face) and to end at c[7](s) (the elevon: behind its local nose)
module web_zone(c, n = 32) {
  zs = [for (i = [0:n]) lerp(c[2], c[3], i/n)];
  xa = function(z) lerp(c[0], c[1], (z - c[2])/(c[3] - c[2]));
  f  = function(z) let(w = xa(z) - c[4] + slit_w/2) is_function(c[6]) ? max(w, c[6](z)) : w;
  a  = function(z) let(w = xa(z) + c[4] - slit_w/2) len(c) > 7 && is_function(c[7]) ? min(w, c[7](z)) : w;
  polygon(concat([for (z = zs) [min(a(z) - 0.1, f(z)), z]], [for (i = [n:-1:0]) [a(zs[i]), zs[i]]]));
}

// ---------------------------------------------------------------------
//  Hat-shaped taper for internal ribs, spar tubes, and bulkhead webs
// ---------------------------------------------------------------------
function hat_core_ring(s, z0) =
  let(xc = 102,
      xs = [for (i = [0:N]) -2 + (xc + 2)*i/N],
      d_mm = max(0, s - z0)*tan(rib_taper_angle),
      dn = mm2n(d_mm, s))
  concat(
    // (0.01 mm either side of the camber line where the taper has closed: coincident edges would make the loft a
    //  zero-thickness sheet there, which the staggered band no longer covers -> non-manifold slits)
    [for (i = [N:-1:0]) let(x = xs[i]) [x, max(fc(x, s) + 0.01, yu(x, s) - dn)]],
    [for (i = [0:N])    let(x = xs[i]) [x, min(fc(x, s) - 0.01, yl(x, s) + dn)]]
  );

// pre: the untapered (full-section) part below z0 starts at z0 - pre
module hat_taper(z0, steps = 20, pre = 0.5) {
  t_max = thick(30, z0)/2 + 2;
  z1 = z0 + t_max/tan(rib_taper_angle);
  ss = concat(pre > 0.5 ? [z0 - pre] : [], [for (i = [0:steps]) lerp(z0 - 0.5, z1, i/steps)]);
  loft([for (s = ss) ring3d(hat_core_ring(s, z0), s)]);
}

// the end of a rib-free zone xa(s) .. xb(s) that stops at station z0 inside a part: it runs on above inside a hat taper, so the ribs that come
// back there grow in from the skins instead of standing over the zone at full height in one layer
module zone_hat(xa, xb, z0) {
  z1 = z0 + (thick(30, z0)/2 + 2)/tan(rib_taper_angle);
  intersection() {
    rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
      polygon([[xa(z0 - 0.4), z0 - 0.4], [xb(z0 - 0.4), z0 - 0.4], [xb(z1), z1], [xa(z1), z1]]);
    hat_taper(z0);
  }
}

module slits3d(xmin, xmax, z0, z1, origin, channels, nose_stop = false)
  difference() {
    union() {
      difference() {
        rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
          slits2d(xmin, xmax, z0, z1, origin, channels);
        if (nose_stop) { if (RIBS_NOSE) nose_rib_zone(z0 - 5, z1 + 5); else nose_rib_stop(z0 - 5, z1 + 5); }
        for (c = channels) if (c[5] == "tube") tube_rib_cutter(c);
        // (ribs_hinge: the stop a bridge ahead of the hinge face, widening toward the camber line: wall_stop)
        for (c = channels) if (c[5] == "webs" && len(c) > 6 && is_function(c[6]))
          wall_stop(function(z) c[6](z) + bridge_h, c[2], c[3], bridge_h, side = 1);
        // (... and behind the elevon's convex nose, widening likewise: a rib leaving the nose in a deep elevon would start over nothing)
        for (c = channels) if (c[5] == "webs" && len(c) > 7 && is_function(c[7]))
          wall_stop(function(z) c[7](z) - bridge_h, c[2], c[3], bridge_h, side = -1);
      }
      for (c = channels) if (c[5] == "tube") tube_slits(c);
    }
    for (c = channels) if (c[5] == "sparhole")
      let(ss = [for (i = [0:12]) lerp(c[2], c[3], i/12)])
        loft([for (s = ss) ring3d(sparhole_ring(s, c[6]), s)]);
  }

