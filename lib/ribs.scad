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
  difference() {
    tube_contour(c[6], c[7], c[8], 0);
    cyl_between(c[6] - dir, c[7] + dir, 2*c[8] - tube_slit_w, $fn = 64);
  }
}

module tube_rib_cutter(c, gap = tube_rib_gap) {
  tube_contour(c[6], c[7], c[8], gap);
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
    for (c = channels) if (c[5] == "webs") band_poly(c, 0, c[4] - slit_w/2);
  }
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
    [for (i = [N:-1:0]) let(x = xs[i]) [x, max(fc(x, s), yu(x, s) - dn)]],
    [for (i = [0:N])    let(x = xs[i]) [x, min(fc(x, s), yl(x, s) + dn)]]
  );

// pre: the untapered (full-section) part below z0 starts at z0 - pre
module hat_taper(z0, steps = 20, pre = 0.5) {
  t_max = thick(30, z0)/2 + 2;
  z1 = z0 + t_max/tan(rib_taper_angle);
  ss = concat(pre > 0.5 ? [z0 - pre] : [], [for (i = [0:steps]) lerp(z0 - 0.5, z1, i/steps)]);
  loft([for (s = ss) ring3d(hat_core_ring(s, z0), s)]);
}

module slits3d(xmin, xmax, z0, z1, origin, channels, nose_stop = false)
  difference() {
    union() {
      difference() {
        rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
          slits2d(xmin, xmax, z0, z1, origin, channels);
        if (nose_stop) nose_rib_stop(z0 - 5, z1 + 5);
        for (c = channels) if (c[5] == "tube") tube_rib_cutter(c);
      }
      for (c = channels) if (c[5] == "tube") tube_slits(c);
    }
    for (c = channels) if (c[5] == "sparhole")
      let(ss = [for (i = [0:12]) lerp(c[2], c[3], i/12)])
        loft([for (s = ss) ring3d(sparhole_ring(s, c[6]), s)]);
  }

