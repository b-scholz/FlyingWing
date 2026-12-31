// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Winglets (winglet = true): stub, C1 bend, winglet; two vase parts per side
// =====================================================================
//  The wing does not close at the tip station S: it ends in a flush sleeve joint (the outer section's
//  C sleeve, as at the other wing joints), and the planform, twist and thickness run on smoothly beyond S
//  (lib/planform.scad). Along a path of length l from S (panel frame, left wing; y up, z outboard):
//    0 .. WL_L0       stub: the wing itself, continued straight (the spar rods run on into it and end here)
//    WL_L0 .. WL_L1   first arc (radius winglet_r) turning the section up by WL_AL (half the bend)
//    WL_L1 .. WL_L2   short straight: the joint between the two parts lies at WL_L1 (flush sleeve joint)
//    WL_L2 .. WL_L3   second arc, the rest of the bend: WL_PHI = 90 - winglet_cant in all
//    WL_L3 .. WL_L4   the straight winglet (winglet_h), swept and tapered, ending in a flat tip
//  Over WL_L0 .. WL_L3 the section blends C1-smoothly (cubic Hermite in l, matching the wing's slopes at the
//  stub end and the winglet's at WL_L3) in chord, LE position and twist (-> toe) and from the wing airfoil to
//  NACA 00xx (winglet_t): the wing's upper surface becomes the winglet's inboard face. Each section lies in
//  the plane normal to the path (chord along X, thickness along the path normal).
//  Print: winglet_root (stub + first arc + the sleeve) stands on its root face (the joint at S, bottom
//  layers 0, like the other inset section ends); winglet (second arc + winglet) stands on its flat tip
//  (bottom layers >= 3) with the joint end up, so neither part overhangs by more than half the bend.
// =====================================================================

WL_PHI = 90 - winglet_cant;                            // bend angle (deg)
WL_AL  = WL_PHI/2;                                     // part joint: after half the bend
WL_R   = winglet_r;
WL_L0  = winglet_stub;
WL_L1  = WL_L0 + WL_R*WL_AL*PI/180;                    // joint plane (end of the first arc)
WL_LJ  = SL_H + 3;                                     // straight around the joint: sleeve / neck + 3 mm
WL_L2  = WL_L1 + WL_LJ;
WL_L3  = WL_L2 + WL_R*(WL_PHI - WL_AL)*PI/180;         // end of the bend
WL_L4  = WL_L3 + winglet_h;                            // tip
WL_SE  = S + WL_L0;                                    // stub end station

// path: bend angle (deg) and reference point [panel y, panel z] at l
function wl_th(l) = l <= WL_L0 ? 0 : l <= WL_L1 ? (l - WL_L0)/WL_R*180/PI : l <= WL_L2 ? WL_AL
                  : l <= WL_L3 ? WL_AL + (l - WL_L2)/WL_R*180/PI : WL_PHI;
WL_P1 = [WL_R - WL_R*cos(WL_AL), S + WL_L0 + WL_R*sin(WL_AL)];
WL_TA = [sin(WL_AL), cos(WL_AL)];
WL_P2 = WL_P1 + WL_LJ*WL_TA;
WL_C2 = WL_P2 + WL_R*[cos(WL_AL), -sin(WL_AL)];
WL_P3 = WL_C2 + WL_R*[-cos(WL_PHI), sin(WL_PHI)];
WL_TW = [sin(WL_PHI), cos(WL_PHI)];                    // winglet direction
function wl_p(l) = l <= WL_L0 ? [0, S + l]
  : l <= WL_L1 ? let(t = wl_th(l)) [WL_R - WL_R*cos(t), S + WL_L0 + WL_R*sin(t)]
  : l <= WL_L2 ? WL_P1 + (l - WL_L1)*WL_TA
  : l <= WL_L3 ? let(t = wl_th(l)) WL_C2 + WL_R*[-cos(t), sin(t)]
  : WL_P3 + (l - WL_L3)*WL_TW;

// section parameters: chord, LE X, twist (wing washout -> winglet toe-out), airfoil blend weight
WL_D   = WL_L3 - WL_L0;
function wl_dif(f, s, h = 0.5) = (f(s + h) - f(s - h))/(2*h);
WL_C0  = chord(WL_SE);  WL_DC0 = wl_dif(function(s) chord(s), WL_SE);
WL_X0  = xle(WL_SE);    WL_DX0 = wl_dif(function(s) xle(s), WL_SE);
WL_T0  = twist(WL_SE);  WL_DT0 = wl_dif(function(s) twist(s), WL_SE);
WL_FP  = piv_f(WL_SE);                                 // twist pivot (% chord), kept through the blend
WL_X1  = WL_X0 + WL_C0 + winglet_te_dx - winglet_chord[0];   // winglet root LE (TE at the stub end's TE + te_dx)
WL_DC1 = (winglet_chord[1] - winglet_chord[0])/winglet_h;
WL_DX1 = tan(winglet_sweep);
function wl_u(l)  = clamp01((l - WL_L0)/WL_D);
function wl_c(l)  = l <= WL_L0 ? chord(S + l) : l <= WL_L3 ? herm(WL_C0, winglet_chord[0], WL_DC1*WL_D, wl_u(l), WL_DC0*WL_D)
                  : winglet_chord[0] + WL_DC1*(l - WL_L3);
function wl_xl(l) = l <= WL_L0 ? xle(S + l) : l <= WL_L3 ? herm(WL_X0, WL_X1, WL_DX1*WL_D, wl_u(l), WL_DX0*WL_D)
                  : WL_X1 + WL_DX1*(l - WL_L3);
function wl_tw(l) = l <= WL_L0 ? twist(S + l) : l <= WL_L3 ? herm(WL_T0, winglet_toe, 0, wl_u(l), WL_DT0*WL_D) : winglet_toe;
function wl_w(l)  = l <= WL_L0 ? 0 : l <= WL_L3 ? herm(0, 1, 0, wl_u(l), 0) : 1;

// blended airfoil (% chord): the stub end's wing section -> NACA 00xx with the same TE thickness in mm
function wl_ny(x) = let(u = clamp01(x/100)) 500*winglet_t*(0.2969*sqrt(u) - 0.1260*u - 0.3516*u*u + 0.2843*u*u*u - 0.1036*u*u*u*u);
function wl_te(x, l) = te_thickness/2*100/wl_c(l)*clamp01(x/100);
function wl_bu(x, l) = let(w = wl_w(l)) (1 - w)*yu(x, WL_SE) + w*(wl_ny(x) + wl_te(x, l));
function wl_bl(x, l) = let(w = wl_w(l)) (1 - w)*yl(x, WL_SE) - w*(wl_ny(x) + wl_te(x, l));
function wl_ring_n(l) = l <= WL_L0 ? foil_ring(S + l) :
  concat([for (i = [N:-1:0]) [XS[i], wl_bu(XS[i], l)]], [for (i = [1:N]) [XS[i], wl_bl(XS[i], l)]]);
// normalised section point -> in-plane [u (= X), v (along the path normal)]; the stub is the wing (to3d)
function wl_uv(p, l) = l <= WL_L0 ? let(q = to3d(p, S + l)) [q[0], q[1]] :
  let(c = wl_c(l), th = wl_tw(l), xl = wl_xl(l),
      px = xl + c*WL_FP/100, py = c*(wl_bu(WL_FP, l) + wl_bl(WL_FP, l))/200,
      dx = xl + c*p[0]/100 - px, dy = c*p[1]/100 - py)
  [px + dx*cos(th) - dy*sin(th), py + dx*sin(th) + dy*cos(th)];
// in-plane point -> panel frame (the normal turns from +y, the wing's upper side, to inboard)
function wl_3d(q, l) = let(P = wl_p(l), t = wl_th(l)) [q[0], P[0] + q[1]*cos(t), P[1] - q[1]*sin(t)];
function wl_ring3(r, l) = [for (p = r) wl_3d(wl_uv(p, l), l)];

// loft stations: dense in the arcs
function wl_seq(a, b, n) = [for (i = [0:n]) lerp(a, b, i/n)];
function wl_stations(a, b) = [for (l = concat(wl_seq(WL_L0 - 0.5, WL_L0, 1), wl_seq(WL_L0, WL_L1, 12), wl_seq(WL_L1, WL_L2, 4),
                                             wl_seq(WL_L2, WL_L3, 12), wl_seq(WL_L3, WL_L4, 12))) if (l >= a - 1e-6 && l <= b + 1e-6) l];
function wl_uniq(v) = [for (i = [0:len(v) - 1]) if (i == 0 || v[i] > v[i - 1] + 1e-6) v[i]];
module wl_loft(a, b) loft([for (l = wl_uniq(wl_stations(a, b))) wl_ring3(wl_ring_n(l), l)]);

// ---------------------------------------------------------------------
//  Joint winglet_root | winglet at WL_L1 (in the straight WL_L1 .. WL_L2): flush C sleeve on winglet_root,
//  inset neck on winglet, as the wing joints (sleeve 2 lines, joint_gap, joint_len + 45 deg flare), ahead of the
//  C's open end (WL_UO). Aft of it the joint is a butt joint at the end of the sleeve's full-thickness part
//  instead (WL_L1 + joint_len, below its chamfer): there winglet_root carries the full section up to it. The joint plane is tilted by half the bend in either part's
//  print, so a full section aft of an inset neck would stand up ~0.5 mm above it and print as a separate
//  island in the top layers of the winglet; this way the tops of both parts are single loops.
// ---------------------------------------------------------------------
// eroded blended section (exact Minkowski erosion in the section plane, % chord), clamped where it pinches
function wl_bu_in(x, l, dn) = min([for (q = ERODE_A) let(xt = x - dn*q[0]) if (xt >= 0 && xt <= 100) wl_bu(xt, l) - dn*q[1]]);
function wl_bl_in(x, l, dn) = max([for (q = ERODE_A) let(xt = x - dn*q[0]) if (xt >= 0 && xt <= 100) wl_bl(xt, l) + dn*q[1]]);
function wl_eroded(l, d) =
  let(c = wl_c(l), dn = d*100/c,
      g  = function(x) wl_bu_in(x, l, dn) - wl_bl_in(x, l, dn),
      xc = bisect(function(x) g(x) - (line_width + 0.1)*100/c, 30, 99.8, false, 12),
      x0 = bisect(g, dn*0.5, xc*0.5, true, 12),
      xm = [for (i = [0:N]) x0 + (xc - x0)*(1 - cos(90*i/N))])
  concat([for (i = [N:-1:1]) let(u = wl_bu_in(xm[i], l, dn), b = wl_bl_in(xm[i], l, dn), m = (u + b)/2) [xm[i], max(m + 1e-4, u)]],
         [[x0, (wl_bu_in(x0, l, dn) + wl_bl_in(x0, l, dn))/2]],
         [for (i = [1:N])    let(u = wl_bu_in(xm[i], l, dn), b = wl_bl_in(xm[i], l, dn), m = (u + b)/2) [xm[i], min(m - 1e-4, b)]]);
function wl_n(l) = l - WL_L1 <= joint_len ? SL_D : max(0, SL_D - (l - WL_L1 - joint_len));
WL_SS = concat(wl_seq(WL_L1, WL_L1 + joint_len, 8), [for (i = [1:6]) WL_L1 + joint_len + SL_D*i/6]);
// aft end of the C (in-plane u): where the section inset by the neck keeps less than 1 mm
function wl_xo(l) = let(c = wl_c(l), dn = SL_D*100/c)
  bisect(function(x) wl_bu_in(x, l, dn) - wl_bl_in(x, l, dn) - 100/c, 30, 99.8, false, 12);
function wl_uo(l) = let(x = wl_xo(l)) wl_uv([x, (wl_bu(x, l) + wl_bl(x, l))/2], l)[0];
// the region ahead of (aft = false) or behind (aft = true) the C's aft end + du between two stations
// (+-14 mm off the path: inside the bend radius)
module wl_box(l0, l1, du, aft = false) loft([for (l = wl_seq(l0, l1, 6)) let(ua = aft ? wl_xl(l) + wl_c(l) + 20 : wl_xl(l) - 20,
    ub = wl_uo(l) + du) [for (q = [[ub, 14], [ua, 14], [ua, -14], [ub, -14]]) wl_3d(aft ? [ub + ua - q[0], q[1]] : q, l)]]);
module wl_eroded_loft(ls, off) loft([for (l = ls) wl_ring3(wl_eroded(l, max(0.02, wl_n(l) - off)), l)]);
// (the sleeve and the full aft part start 0.3 mm inside the first arc: no coincident faces in the union)
WL_SSR = concat([WL_L1 - 0.3], WL_SS);
module wl_sleeve() {
  intersection() {                                       // C sleeve, 0.5 mm into the full section behind it
    // (it ends where the flare starts, its wall still 2 lines: the tilted print layers cut its top edge at a grazing
    //  angle, and a wall thinned to one line by the flare broke up into islands there; the flare's groove is glued)
    wl_box(WL_L1 - 0.3, WL_L1 + joint_len, 2*joint_gap + 0.5);
    difference() {
      loft([for (l = WL_SSR) wl_ring3(wl_ring_n(l), l)]);
      wl_eroded_loft(concat([WL_L1 - 0.5], WL_SS, [WL_L1 + SL_H + 0.5]), joint_gap);
    }
  }
  intersection() {                                       // full section behind it, up to the butt joint
    wl_box(WL_L1 - 0.3, WL_L1 + joint_len, 2*joint_gap, aft = true);
    loft([for (l = WL_SSR) wl_ring3(wl_ring_n(l), l)]);
  }
}
// (behind the C's end the section starts at the butt joint with the neck's 45 deg flare too, so it does not stand
// proud of the neck in the winglet's top layers: a <= 0.9 mm chamfer groove at the butt joint, filled with glue)
module wl_neck() {
  difference() {                                         // inset neck ahead of the C's end + 1 gap, flare behind it
    union() {
      wl_box(WL_L1 - 1, WL_L1 + SL_H, joint_gap);
      wl_box(WL_L1 - 1, WL_L1 + SL_H, joint_gap - 0.3, aft = true);
    }
    wl_eroded_loft(concat([WL_L1 - 1.5], WL_SS, [WL_L1 + SL_H + 1]), 0);
  }
  wl_box(WL_L1 - 1, WL_L1 + joint_len + joint_gap, joint_gap, aft = true);   // nothing behind it before the butt joint
}

// ---------------------------------------------------------------------
//  Rib grid through the bend. The bend is a shell curved along its span: under the winglet's bending
//  moment its skins press toward each other (p ~ M/(h c R)), so they need webs between them there too.
//  The grid is laid out in path coordinates (u = X along the chord, l = along the bent path) and bent
//  with the shell: every rib slit is a strip u = c + sg*(z0 + l) (sg = +-1, 45 deg in (u, l), slit_w wide
//  normal to it), lofted over the path stations. Through the thickness each strip runs along the part's
//  print layers (d: the wing's up direction for winglet_root, printed on its root face; the straight
//  winglet's normal for winglet, printed on its tip), not along the tilted section normal: in a layer two
//  slits are then parallel or meet exactly at a grid node, as in the wing; along the section normal they
//  would cross between skin and band and cut off a wedge (a second island) in every tilted layer. The
//  lines are those of the bounding box of the chord over the stations. Each part continues its neighbour's grid,
//  so no rib starts in mid-air in either print orientation:
//    winglet_root (prints root face up): the stub's grid (ribgrid, origin X 0 at s = 0: z0 = S), with
//      the stub's nose box (star spokes, no diagonal ribs ahead of its aft wall) and the rib-free hat
//      above a spar rod end where that taper runs on past the stub;
//    winglet (prints tip down): the straight winglet's grid (winglet_ribgrid, origin X WL_X1 at WL_L3)
//      from the tip through the second arc to the joint.
//  The camber-line band (bridge_h) runs through as in the wing, so every layer stays one loop.
// ---------------------------------------------------------------------
WL_V = min(14, 0.9*WL_R);                              // slit half depth along the section normal
function wl_camber(x, l) = l <= WL_L0 ? fc(x, S + l) : (wl_bu(x, l) + wl_bl(x, l))/2;
function wl_ls(a, b) = wl_uniq(concat([a], wl_stations(a, b), [b]));
// one grid slit u = c + sg*(z0 + l) over the stations ls, through the thickness along d (panel frame)
module wl_strip(c, sg, z0, ls, d) let(wu = slit_w*sqrt(2)/2)
  loft([for (l = ls) let(u = c + sg*(z0 + l)) [for (q = [[-wu, -WL_V], [wu, -WL_V], [wu, WL_V], [-wu, WL_V]]) wl_3d([u + q[0], 0], l) + q[1]*d]]);
// the grid of pitch g (origin u0 at z0 + l = 0) over a .. b: the lines through the bounding box of the chord
module wl_grid(a, b, g, u0, z0, d) let(ls = wl_ls(a, b),
    um = min([for (l = ls) wl_xl(l)]) - 2, uM = max([for (l = ls) wl_xl(l) + wl_c(l)]) + 2)
  for (sg = [1, -1]) let(c0 = sg > 0 ? um - (z0 + b) : um + (z0 + a), c1 = sg > 0 ? uM - (z0 + a) : uM + (z0 + b))
    for (k = [floor((c0 - u0)/g):ceil((c1 - u0)/g)]) wl_strip(u0 + k*g, sg, z0, ls, d);
// camber-line band (the slits stop at it: every layer one loop)
module wl_band(a, b) loft([for (l = wl_ls(a, b)) let(hn = bridge_h/2*100/wl_c(l))
  wl_ring3(concat([for (i = [N:-1:0]) [XB[i], wl_camber(XB[i], l) + hn]], [for (i = [0:N]) [XB[i], wl_camber(XB[i], l) - hn]]), l)]);
// nose box continued from the stub: the star's spokes (as lib/nosebox.scad, turned against the local twist) and
// the region ahead of its aft wall, where the diagonal ribs stop (+ slit_w/2 + bridge_h: their ends fuse with it)
function wl_hub(l) = [nose_box_pos, wl_camber(nose_box_pos, l)];
module wl_nose(a, b) for (k = [0:nose_spokes - 1])
  loft([for (l = wl_ls(a, b)) let(c = wl_hub(l), al = 90 + k*NOSE_DA - wl_tw(l), u = [cos(al), sin(al)], v = [-sin(al), cos(al)],
                                  w = slit_w/2*100/wl_c(l), r0 = NOSE_RH*100/wl_c(l))
          wl_ring3([c + r0*u - w*v, c + 40*u - w*v, c + 40*u + w*v, c + r0*u + w*v], l)]);
module wl_nose_stop(a, b) loft([for (l = wl_ls(a, b)) let(ua = wl_xl(l) - 20, ub = wl_uv(wl_hub(l), l)[0] + slit_w/2 + bridge_h)
  [for (q = [[ua, -WL_V], [ub, -WL_V], [ub, WL_V], [ua, WL_V]]) wl_3d(q, l)]]);
// rib-free hat above a spar rod end that lies in the stub, where its taper (lib/ribs.scad: tube_rib_cutter) runs on
// past the stub end: the ribs over the rod grow in from both skins at rib_taper_angle
function wl_hat(i) = let(zt = spar_end_s(i), d = [main_spar_d, rear_spar_d][i], f = spar_chord_f(i, min(zt, S + WL_L0)),
    th = thick(f, min(zt, WL_SE))/2, zc = zt + (th + 2)/tan(rib_taper_angle) + 1)
  [zt > S && zc > WL_SE - 0.5, zt, zc, th, spar_axis_pt(i, min(zt, WL_SE))[0], tube_r(d) + tube_rib_gap + tube_slit_w];
module wl_rod_hats(a) for (i = [0, 1]) let(h = wl_hat(i)) if (h[0])
  loft([for (l = wl_ls(a, h[2] - S)) let(f = (h[4] - wl_xl(l))/wl_c(l)*100, q = wl_uv([f, wl_camber(f, l)], l),
                                       e = max(0.01, h[3] - max(0, S + l - h[1])*tan(rib_taper_angle)))
          [for (p = [[h[4] - h[5], q[1] - e], [h[4] + h[5], q[1] - e], [h[4] + h[5], q[1] + e], [h[4] - h[5], q[1] + e]]) wl_3d(p, l)]]);
// the part's own stations, 0.5 mm short of the joint (section planes): a slit running along the print layers reaches
// stations beyond the joint, where the band it stops at is missing (winglet_root: inside the hollow C sleeve; winglet:
// behind the C's open end, which starts at the butt joint WL_L1 + joint_len); clipped here, a slit ends at the band or
// inside the material, never from one boundary to another. winglet_root: up to WL_L1; winglet: from WL_L1 ahead of the
// C's open end, from the butt joint behind it. winglet_root also carries the full section behind the C's open end up to
// the butt joint (WL_L1 + joint_len, wl_sleeve): the grid runs on there, 1 mm clear of the C (the sleeve stays hollow:
// the winglet's neck slides into it)
WL_VV = min(WL_V + 2, 0.95*WL_R);
// a region of section planes over a .. b: mode 0 the whole section, 1 ahead of the C's open end (winglet: its neck),
// 2 behind it (winglet_root: the full aft section)
module wl_region(a, b, mode = 0) loft([for (l = wl_ls(a, b)) let(
    ua = mode == 2 ? wl_uo(l) + 2*joint_gap + 1.5 : wl_xl(l) - 30,
    ub = mode == 1 ? wl_uo(l) + joint_gap - 0.5 : wl_xl(l) + wl_c(l) + 30)
  [for (q = [[ua, -WL_VV], [ub, -WL_VV], [ub, WL_VV], [ua, WL_VV]]) wl_3d(q, l)]]);
module wl_clip(root) let(lb = WL_L1 + joint_len + joint_gap + 0.5)
  if (root) union() { wl_region(WL_L0 - 1, WL_L1 - 0.5); wl_region(WL_L1 - 0.6, WL_L1 + joint_len - 0.5, 2); }
  else union() { wl_region(lb, WL_L4 + 2); wl_region(WL_L1 + 0.5, lb + 0.1, 1); }
// everything cut from the bend of a part: grid slits minus the band (and the nose / hat zones), the nose spokes
module wl_cuts(a, b, root) intersection() {
  union() {
    difference() {
      if (root) wl_grid(a, b, ribgrid, 0, S, [0, 1, 0]); else wl_grid(a, b, winglet_ribgrid, WL_X1, -WL_L3, [0, cos(WL_PHI), -sin(WL_PHI)]);
      wl_band(a - 0.5, b + 0.5);
      if (root && nose_box) wl_nose_stop(a - 0.5, b + 0.5);
      if (root) wl_rod_hats(a - 0.5);
    }
    if (root && nose_box) wl_nose(a, b);
  }
  wl_clip(root);
}

// ---------------------------------------------------------------------
//  Parts (panel frame, left wing)
// ---------------------------------------------------------------------
// stub: the wing's rib grid, nose spokes and the two rod tubes (rods glued in up to their ends); the first arc and the
// full section behind the C sleeve with the grid continued (they overlap the stub by 0.5 mm, where both have the same slits)
WL_CH = [spar_channel(0, S, WL_SE, main_spar_end), spar_channel(1, S, WL_SE, rear_spar_end)];
module winglet_root() if (winglet) union() {
  ribbed(FOIL, S, WL_SE, WL_CH, neck = true, steps = 8);
  difference() {
    union() { wl_loft(WL_L0 - 0.5, WL_L1); wl_sleeve(); }
    difference() {                                     // (no slits through the cavity's wall: they would cut its ring, nor right behind it)
      wl_cuts(WL_L0 - 0.6, WL_L1 + joint_len, true);
      intersection() { translate([-1000, -1000, WL_ZF - 0.01]) cube([2000, 2000, 1000]); wl_box(WL_L0, WL_L1 + joint_len, 2*joint_gap + 0.5 + SL_W + 0.4); }
    }
    wl_cav_ext();
    wl_cav_slit();
  }
}
// The socket is closed all round: its wall's inner line would be a loop of its own, and spiral mode prints one line only. A slit_w
// slit through the upper skin, from the socket's floor to its top, joins it to the outline (the vase line runs in along it, round
// the socket and out again; its two sides fuse, as at the rib slits). It lies where the skin is highest in the print's layers: there
// the tilted joint plane cuts the wall open first, and the slit ends in that opening (elsewhere it would part those layers).
WL_SX = let(R = [for (p = wl_ring3(wl_ring_n(WL_L1 + joint_len), WL_L1 + joint_len)) if (p[0] < wl_uo(WL_L1 + joint_len) - 2) p], y = max([for (p = R) p[1]]))
  [for (p = R) if (p[1] == y) p[0]][0];
module wl_cav_slit() intersection() {
  loft([for (l = wl_uniq(concat(wl_stations(WL_L0, WL_L1), wl_seq(WL_L1, WL_L1 + joint_len + 2, 8))))
    let(x = (WL_SX - wl_xl(l))/wl_c(l)*100, p = wl_3d(wl_uv([x, (wl_bu(x, l) + wl_bl(x, l))/2], l), l))
      [[WL_SX - slit_w/2, p[1], p[2]], [WL_SX + slit_w/2, p[1], p[2]], [WL_SX + slit_w/2, p[1] + 14, p[2]], [WL_SX - slit_w/2, p[1] + 14, p[2]]]]);
  translate([-1000, -1000, WL_ZF]) cube([2000, 2000, 1000]);
}
// The sleeve's cavity starts at the joint plane, tilted by WL_AL in the print (root face down): there it would begin as a
// sliver along one skin whose floor line runs through the hollow section. Below the joint it runs on (the same 2-line
// wall) down to a level floor through the plane's lowest point instead, where it starts all at once beside the skins'
// lines (air over the hollow section, no floor line); the ribs of the first arc end under it. Its wall grows from one
// line at that floor to the two lines WL_ZR higher (level steps, < 45 deg): the wall's inner line starts on the skin's
// line and moves inward layer by layer, never lying beside it on nothing.
WL_ZR = 0.8;
WL_ZN = 8;
WL_ZF = min([for (p = wl_ring3(wl_eroded(WL_L1, SL_W), WL_L1)) p[2]]) - WL_ZR;
module wl_cav_loft(d) loft([for (l = wl_uniq(concat(wl_stations(WL_L0, WL_L1 - 0.1), [WL_L1 - 0.1, WL_L1 + 0.2]))) wl_ring3(wl_eroded(l, d), l)]);
module wl_cav_ext() intersection() {
  union() {
    intersection() { wl_cav_loft(SL_W); translate([-1000, -1000, WL_ZF + WL_ZR - 0.01]) cube([2000, 2000, 1000]); }
    for (k = [0:WL_ZN - 1]) intersection() {
      wl_cav_loft(lerp(line_width + 0.12, SL_W, k/WL_ZN));
      translate([-1000, -1000, WL_ZF + WL_ZR*k/WL_ZN]) cube([2000, 2000, WL_ZR/WL_ZN + (k < WL_ZN - 1 ? 0.01 : 0)]);
    }
  }
  wl_box(WL_L0, WL_L1 + 0.2, 2*joint_gap + 0.5);
}
// winglet: the straight winglet's diagonal grid from the tip (its print base) through the second arc to the joint
module winglet_part() if (winglet) difference() {
  wl_loft(WL_L1, WL_L4);
  wl_neck();
  wl_cuts(WL_L1, WL_L4 + 1, false);
}
// print frames: winglet_root on its root face (S); winglet on its flat tip, the joint end up
WL_PT  = wl_p(WL_L4);
WL_MPR = [[1, 0, 0, -WL_X1], [0, -WL_TW[1], WL_TW[0], WL_TW[1]*WL_PT[0] - WL_TW[0]*WL_PT[1]],
          [0, -WL_TW[0], -WL_TW[1], WL_TW[0]*WL_PT[0] + WL_TW[1]*WL_PT[1]], [0, 0, 0, 1]];

// ---------------------------------------------------------------------
//  Estimate (per winglet): mass, side area, aerodynamic centre, wetted area
// ---------------------------------------------------------------------
// strips over the part beyond S: [mass g, centroid (panel), side area, X_ac*area, y*area, wetted area]. The side area
// counts c sin^2(bend angle) per length: a strip canted by t sees sin(t) of the sideslip and turns sin(t) of its
// normal force into side force
WL_DL = 1.0;
WL_STRIPS = !winglet ? [] : [for (l = [WL_DL/2 : WL_DL : WL_L4]) let(
    r = [for (p = wl_ring_n(l)) wl_uv(p, l)], c = wl_c(l), t = wl_th(l), P = wl_p(l),
    rib = area2d(r)*2*sqrt(2)/(l < WL_L1 ? ribgrid : winglet_ribgrid)*2*line_width,     // the grid runs through the bend
    m = (perim(r)*line_width + rib)*WL_DL*rho_wing/1000, sa = c*pow(sin(t), 2)*WL_DL)
  [m, wl_3d([wl_xl(l) + 0.45*c, 0], l), sa, (wl_xl(l) + c/4)*sa, P[0]*sa, perim(r)*WL_DL]];
WL_M    = sumv([for (q = WL_STRIPS) q[0]]);
WL_CG   = winglet ? [for (k = [0:2]) sumv([for (q = WL_STRIPS) q[0]*q[1][k]])/WL_M] : [0, 0, 0];   // panel frame
WL_SV   = sumv([for (q = WL_STRIPS) q[2]]);                                  // effective side area, mm2
WL_XAC  = winglet ? sumv([for (q = WL_STRIPS) q[3]])/WL_SV : 0;
WL_ZAC  = winglet ? wing_z + sumv([for (q = WL_STRIPS) q[4]])/WL_SV : 0;
WL_WET  = sumv([for (q = WL_STRIPS) q[5]]);
WL_HV   = WL_PT[0];                                                          // height of the tip above the wing
WL_AR   = winglet ? 1.5*WL_HV*WL_HV/WL_SV : 0;     // effective: the wing end-plates its root (fin: 1.3 on the cone)
WL_A    = winglet ? 2*PI*WL_AR/(2 + sqrt(WL_AR*WL_AR + 4)) : 0;
WL_MAC  = winglet ? WL_SV/WL_HV : 0;
