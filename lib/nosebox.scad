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
// one spoke slit (normalised ring) at angle a, from the hub circle out past the skin
function spoke_ring(s, a) =
  let(c = nose_hub(s), u = [cos(a), sin(a)], v = [-sin(a), cos(a)],
      w = mm2n(slit_w, s)/2, r0 = mm2n(NOSE_RH, s), r1 = 40)
  [c + r0*u - w*v, c + r1*u - w*v, c + r1*u + w*v, c + r0*u + w*v];
module nose_star(z0, z1, steps = 16) {
  ss = [for (i = [0:steps]) lerp(z0 - 1, z1 + 1, i/steps)];
  for (k = [0:nose_spokes - 1])
    loft([for (s = ss) ring3d(spoke_ring(s, 90 + k*NOSE_DA - twist(s)), s)]);
}
// removes the diagonal rib slits in front of the upright nose box aft wall
// (+ slit_w/2 + bridge_h, so the rib ends fuse with the wall)
module nose_rib_stop(z0, z1, n = 32) {
  zs = [for (i = [0:n]) lerp(z0, z1, i/n)];
  rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
    polygon(concat([[-1000, z0]], [for (z = zs) [nose_x_mm(z) + slit_w/2 + bridge_h, z]], [[-1000, z1]]));
}
