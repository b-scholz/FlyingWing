// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Crash-resistant nose box (star of spokes)
// =====================================================================

// ---------------------------------------------------------------------
//  Nose box: crash-resistant leading edge. A star of nose_spokes slits
//  radiates from a hub on the camber line at nose_box_pos % chord out
//  through the skin. Each slit prints as a double-wall spoke from the skin
//  to the hub; the spoke tips sit (bridge_h + slit_w) apart so their lines
//  fuse into one hub, while the slits never touch, so every layer stays a
//  single vase loop. The up/down spokes form the aft wall where the
//  diagonal ribs stop. The star is turned against the local twist so the
//  aft wall stands upright in the print, parallel to the rib slits (an
//  oblique stop line would leave isolated rib-slit fragments = holes). On impact the spokes buckle and spread the load
//  over the whole nose instead of a single skin layer.
// ---------------------------------------------------------------------
NOSE_DA = 180/(nose_spokes - 1);                                     // spoke spacing (deg)
NOSE_RH = (bridge_h + slit_w)/(2*sin(NOSE_DA/2));                    // hub radius (mm)
function nose_hub(s) = [nose_box_pos, fc(nose_box_pos, s)];
function nose_x_mm(s) = to3d(nose_hub(s), s)[0];
// one spoke slit (normalised ring) at angle a, from r0 (mm, from the hub centre) out past the skin
function spoke_ring(s, a, r0 = NOSE_RH, sw = slit_w) =
  let(c = nose_hub(s), u = [cos(a), sin(a)], v = [-sin(a), cos(a)],
      w = mm2n(sw, s)/2, r1 = 40)
  [c + mm2n(r0, s)*u - w*v, c + r1*u - w*v, c + r1*u + w*v, c + mm2n(r0, s)*u + w*v];
// Staggered aft wall (rib_stagger > 0): the up and the down spoke (the aft wall) meet in a gap (bridge_h + slit_w) that
// moves +-nose_a along the wall on alternate layers (a staircase, util.scad: stair_rings), so their web ends overlap layer
// over layer instead of butting at the same point. The inner spokes stay put (they lie across the wall's direction: moved,
// they would stand on nothing in the layer below) and end NOSE_RI from the hub, (bridge_h + slit_w) clear of the wall's slit:
// their lines butt into the side of the wall, which is continuous there in every layer.
function nose_a(s) = rib_stagger <= 0 ? 0 : let(t = thick(nose_box_pos, s)) max(0, min(rib_stagger*t/2, (t - bridge_h)/2 - 2*line_width));
NOSE_RI = rib_stagger <= 0 ? NOSE_RH : (bridge_h + slit_w)/sin(NOSE_DA) + slit_w/2;
module nose_star(z0, z1, steps = 16, bed = undef) {
  ss = [for (i = [0:steps]) lerp(z0 - 1, z1 + 1, i/steps)];
  g = (bridge_h + slit_w)/2;
  for (k = [0:nose_spokes - 1]) let(wall = k == 0 || k == nose_spokes - 1, sg = k == 0 ? 1 : -1)
    if (rib_stagger <= 0 || !wall) loft([for (s = ss) ring3d(spoke_ring(s, 90 + k*NOSE_DA - twist(s), wall ? NOSE_RH : NOSE_RI), s)]);
    else let(nc = max(2, ceil((z1 - z0 + 2)/2.5)), cs = [for (j = [0:nc]) lerp(z0 - 1, z1 + 1, j/nc)],
             // up spoke (k = 0): its end g + d along the wall; down spoke: g - d (d = +-nose_a: the gap's offset, upward)
             R = function(d) [for (s = cs) ring3d(spoke_ring(s, 90 + k*NOSE_DA - twist(s), g + sg*d*nose_a(s)), s)])
      loft(stair_rings(cs, R(1), R(-1), is_undef(bed) ? z0 : bed, 1));
}
// ribs_nose: the diagonal ribs run on through the box. Each rib slit is upright in the print (a line across the profile
// in every layer), like the aft wall: it stops a bridge short of the wall on either side, and of the forward spoke (which
// lies along the camber line, where the ribs' bridge is anyway), so its two pieces still open to the upper and the lower
// skin - one vase loop per layer. With more spokes an inclined one would cut a rib slit off from the skin: 3 only.
RIBS_NOSE = nose_box && ribs_nose && nose_spokes == 3;
module nose_rib_zone(z0, z1, n = 32) {
  zs = [for (i = [0:n]) lerp(z0, z1, i/n)];
  e = slit_w/2 + bridge_h;
  // (a bridge either side of the wall at the skins, widening toward the hub: lib/planform.scad wall_stop)
  wall_stop(function(z) nose_x_mm(z), z0, z1, e, function(z) to3d(nose_hub(z), z)[1]);
  loft([for (z = zs) ring3d(spoke_ring(z, 180 - twist(z), 0, slit_w + 2*bridge_h), z)]);
  // nor closer to the LE than a bridge + 2 lines (+ an inset neck's 2 lines + joint_gap, = SL_D): there a rib slit runs along the steep nose skin
  // and the strip between them breaks off
  rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
    polygon(concat([for (z = zs) [xle(z) - 20, z]],
                   [for (i = [n:-1:0]) [max(xle(zs[i]) + bridge_h + 4*line_width + joint_gap, nose_spoke_x(zs[i])), zs[i]]]));
}
// where the forward spoke leaves the nose (it is level in the print, the nose droops with the twist and the camber: it comes out
// through the upper skin a little behind the leading edge): x of the first point with a line between it and either skin, also in
// a joint's neck (inset by 2 lines + joint_gap, = SL_D). Ahead of it a rib would run from skin to skin and cut the nose tip off.
function nose_spoke_x(z) = let(y = to3d(nose_hub(z), z)[1])
  bisect(function(x) min(skin3d(x, z, 1) - y, y - skin3d(x, z, -1)) - 3*line_width - joint_gap, xle(z) + 0.2, nose_x_mm(z), true);
// removes the diagonal rib slits in front of the upright nose box aft wall
// (+ slit_w/2 + bridge_h, so the rib ends fuse with the wall)
module nose_rib_stop(z0, z1, n = 32)
  wall_stop(function(z) nose_x_mm(z), z0, z1, slit_w/2 + bridge_h, function(z) to3d(nose_hub(z), z)[1], side = -1);
