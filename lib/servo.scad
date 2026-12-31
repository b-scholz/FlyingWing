// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Servo box, contoured cover with arm fairing, elevon horn
// =====================================================================

// ---------------------------------------------------------------------
//  Servo bay in the flap section (one diamond rib-grid cell), cut guide
// ---------------------------------------------------------------------
// servo bay: one diamond grid cell on the flap section
function servo_cell() =
  let(sc = s2 + servo_span_pos*(s3 - s2),
      xc = xle(sc) + chord(sc)*servo_chord_pos/100)
  [xc, sc];
function servo_hd() = ribgrid/2 - (servo_inset + slit_w/2)*sqrt(2);
// the pocket's first corner in the print (inboard, low s) reaches on toward the ribs' crossing, to line_width + 0.1 from
// the rib slits: there the pocket starts in the print, and its first walls must stand on the rib lines (at servo_inset they
// would stand beside them over nothing at the pocket's full depth); the wall thins from 2 lines to one over the corner
SV_TIP = max(0, (servo_inset + slit_w/2)*sqrt(2) - (line_width + 0.1));

module servo_pocket(cell, s0, s1_) {
  hd = servo_hd();
  ss = [for (i = [0:12]) lerp(s0 - 1, s1_ + 1, i/12)];
  intersection() {
    rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
      polygon([[cell[0] - hd, cell[1]], [cell[0], cell[1] - hd - SV_TIP],
               [cell[0] + hd, cell[1]], [cell[0], cell[1] + hd]]);
    loft([for (s = ss) ring3d(pocket_ring(s), s)]);
  }
}

// Where the pocket's rear corner reaches the web ahead of the hinge face (small wings), the web's slit ends line_width + 0.1
// from the pocket, whose wall stands in for it: run on, it would cut the thin roof over the pocket, the only link there
// between the wing and the strip along the hinge face (the lower skin is open). The cell's own ribs, servo_inset away, stay.
module servo_web_stop(cell) {
  hd = servo_hd() + min(line_width + 0.1, servo_inset - 0.05)*sqrt(2);
  rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
    polygon([[cell[0], cell[1] - hd], [cell[0] + hd, cell[1]], [cell[0], cell[1] + hd]]);
}

// Cut guide: a slit-thin groove from the outside into the lower skin, tracing
// the servo opening cut_guide_inset inside the cell's rib lines.
function cut_hd() = ribgrid/2 - (cut_guide_inset + slit_w/2)*sqrt(2);
// half-diagonal of the actual servo opening in the lower skin (modelled pocket or knife cut)
function bay_hd() = servo_bay == "open" ? servo_hd() : cut_hd();
function guide_ring(s) = let(d = mm2n(cut_guide_depth, s)) concat(
  [for (i = [N:-1:0]) [XB[i], yl(XB[i], s) + d]],
  [for (i = [0:N])    [XB[i], yl(XB[i], s) - 40]]);
module servo_cut_guide(cell) {
  hd = cut_hd();
  ss = [for (i = [0:8]) lerp(cell[1] - ribgrid, cell[1] + ribgrid, i/8)];
  intersection() {
    rotate([90, 0, 0]) linear_extrude(height = 400, center = true) difference() {
      polygon([[cell[0] - hd - slit_w, cell[1]], [cell[0], cell[1] - hd - slit_w],
               [cell[0] + hd + slit_w, cell[1]], [cell[0], cell[1] + hd + slit_w]]);
      polygon([[cell[0] - hd, cell[1]], [cell[0], cell[1] - hd],
               [cell[0] + hd, cell[1]], [cell[0], cell[1] + hd]]);
    }
    loft([for (s = ss) ring3d(guide_ring(s), s)]);
  }
}


// ---------------------------------------------------------------------
//  Servo box + contoured cover with arm fairing + elevon horn (normal PLA
//  prints). Local servo frame: origin on a plane just outside the lower
//  skin under the servo cell, x across the shaft axis (aft), z into the
//  wing, y = z x x. The servo lies on the cover with its shaft on the -y
//  face; the arm swings in the x-z plane and the pushrod runs aft along x.
//  servo_diag = false: shaft axis parallel to the hinge line (the pushrod
//    moves straight across the hinge); the box is a rectangular sleeve.
//  servo_diag = true: the box is a diamond sleeve filling the bay with a tray
//    holding the servo; the shaft axis is turned servo_yaw off the hinge line
//    (toward the diamond wall direction, 45 deg in plan) and the servo is
//    shifted in the bay for the largest clearance. The pushrod meets the horn
//    at 90 - servo_yaw deg. The cover is a flush plug in the bay opening,
//    screwed to two posts of the tray; box and servo are recessed behind it.
// ---------------------------------------------------------------------
SV_CC = servo_cell();                                               // bay centre, planform [x, s]
SV_HH = let(d = [HINGE_X1 - HINGE_X0, HAX_L]) d/norm(d);          // along the hinge
SV_H  = servo_diag ? let(a = atan2(SV_HH[0], SV_HH[1]) + servo_yaw) [sin(a), cos(a)] : SV_HH;  // shaft axis
SV_U  = [SV_H[1], -SV_H[0]];                                        // across the shaft axis, aft
SV_YAW = acos(min(1, SV_H*SV_HH));                                  // shaft axis vs hinge line (deg)

// servo case placement (local): shaft on the outboard (-y) face
SV_L  = servo_size[0] + servo_clear;   SV_W = servo_size[1] + servo_clear;   SV_T = servo_size[2];
// arm swing (max x) where it crosses the base plane z = 0 (lid / plug inner face), and where
// it leaves the flush plug through the skin, about plug_t further out
// (arm edge: servo_arm_w/2 across the arm, i.e. /cos(throw) in the plane, + 0.5 mm clearance)
SV_XC  = servo_shaft[0] + SV_T/2*tan(servo_throw) + servo_arm_w/2/cos(servo_throw) + 0.5;
SV_XCS = servo_diag ? servo_shaft[0] + (SV_T/2 + plug_t + 0.2)*tan(servo_throw) + servo_arm_w/2/cos(servo_throw) + 0.5 : SV_XC;
SV_YO = servo_size[1]/2 + servo_shaft[1] + servo_arm[1]/2 + arm_clear;   // arm slot outer edge beyond the case centre
SV_XS = servo_shaft[0];                                            // shaft x
SV_HDO  = bay_hd() - servo_box_gap*sqrt(2);                         // diamond sleeve outer half-diagonal
SV_HDI  = SV_HDO - servo_wall*sqrt(2);                              // ... inner
// local z is normal to the lower skin, tilted against the vertical bay walls: its planform
// component (per mm of z), estimated at the bay centre before the frame is fixed
function sv_low0(du, dw) = let(q = SV_CC + du*SV_U + dw*SV_H) surf_pt(q[0], q[1], -1)[1];
SV_EZ0 = unit(cross([SV_H[0], (sv_low0(0, 12) - sv_low0(0, -12))/24, SV_H[1]],
                    [SV_U[0], (sv_low0(14, 0) - sv_low0(-14, 0))/28, SV_U[1]]));
SV_EZP = [SV_EZ0[0], SV_EZ0[2]];
SV_ZI0 = servo_diag ? plug_t + 0.15 - servo_bulge : 0;              // depth of the base plane (estimate)
// planform offset of local (x, y, z) from the frame origin (local y = -shaft axis)
function sv_pl2(x, y, z = 0) = x*SV_U - y*SV_H + (z + SV_ZI0)*SV_EZP;
// smallest clearance of the case corners and the arm crossing inside the sleeve (diamond metric)
// (the arm slot through a flush plug only has to stay inside the plug, i.e. the outer diamond)
// (case corners at the bottom and the top of the servo: the walls are vertical, the servo tilted)
function sv_fit2d(bx, by) =
  let(pts = concat([for (sx = [-1, 1], sy = [-1, 1], z = [0, SV_T]) [sx*SV_L/2, by + sy*SV_W/2, z, SV_HDI]],
                   [for (x = [2*SV_XS - SV_XC, SV_XC]) [x, by - SV_YO, 0, SV_HDI]],
                   [for (x = [2*SV_XS - SV_XCS, SV_XCS]) [x, by - SV_YO, -plug_t, SV_HDO - 0.6]]))
  min([for (q = pts) let(d = sv_pl2(bx + q[0], q[1], q[2])) q[3] - abs(d[0]) - abs(d[1])]);
// [clearance, x shift, y shift] of the servo in the bay: best grid point (diag), or the
// hinge-aligned shift that lets box corners and arm crossing share the opening evenly
SV_FIT = servo_diag
  ? let(c = [for (i = [-25:25], j = [-25:35]) [sv_fit2d(i/5, j/5), i/5, j/5]], m = max([for (q = c) q[0]]))
    [for (q = c) if (q[0] == m) q][0]
  : [0, 0, max(0, (SV_XC + SV_YO - (SV_L/2 + servo_wall + SV_W/2 + servo_wall))/2)];
SV_BX = SV_FIT[1];
SV_BY = SV_FIT[2];
SV_C  = SV_CC + SV_BX*SV_U;                                         // frame origin, planform
function sv_pl(du, dw) = [SV_C[0] + du*SV_U[0] + dw*SV_H[0], SV_C[1] + du*SV_U[1] + dw*SV_H[1]];
function sv_low(du, dw) = let(q = sv_pl(du, dw)) surf_pt(q[0], q[1], -1)[1];
SV_Y0 = sv_low(0, 0);
SV_MU = (sv_low(14, 0) - sv_low(-14, 0))/28;
SV_MW = (sv_low(0, 12) - sv_low(0, -12))/24;
SV_D  = bay_hd() + cover_ov*sqrt(2);                                // cover diamond half-diagonal
// lower the plane until it stays outside the skin over the whole cover footprint
SV_DEV = max([for (i = [-4:4], j = [-4:4]) if (abs(i) + abs(j) <= 4)
               let(dx = SV_D*i/4, dz = SV_D*j/4, d = [SV_CC[0] + dx - SV_C[0], SV_CC[1] + dz - SV_C[1]],
                   du = d*SV_U, dw = d*SV_H)
               SV_Y0 + SV_MU*du + SV_MW*dw - surf_pt(SV_CC[0] + dx, SV_CC[1] + dz, -1)[1]]);
SV_EX = unit([SV_U[0], SV_MU, SV_U[1]]);
SV_EZ = unit(cross([SV_H[0], SV_MW, SV_H[1]], [SV_U[0], SV_MU, SV_U[1]]));
SV_EY = cross(SV_EZ, SV_EX);
SV_O0 = [SV_C[0], SV_Y0 - max(0, SV_DEV), SV_C[1]];                 // plane just outside the skin
// flush plug (servo_diag): the base plane z = 0 of the local frame (plug inner face, box and
// servo bottom) lies plug_t inside the skin at its outermost point over the plug footprint
// servo_bulge moves the base plane (and the whole stack) outward: the stack then stands out of the skin
// inside the cover's streamlined pod
SV_ZI = servo_diag ? plug_t + max([for (i = [-8:8], j = [-8:8]) if (abs(i) + abs(j) <= 8)
                       let(q = surf_pt(SV_CC[0] + SV_HDO*i/8, SV_CC[1] + SV_HDO*j/8, -1)) (q - SV_O0)*SV_EZ]) - servo_bulge
                   : 0;
SV_O  = SV_O0 + SV_ZI*SV_EZ;
M_SV  = [[SV_EX[0], SV_EY[0], SV_EZ[0], SV_O[0]], [SV_EX[1], SV_EY[1], SV_EZ[1], SV_O[1]],
         [SV_EX[2], SV_EY[2], SV_EZ[2], SV_O[2]], [0, 0, 0, 1]];
function sv2p(x, y, z = 0) = SV_O + x*SV_EX + y*SV_EY + z*SV_EZ;                 // local -> panel
function p2sv(p) = [(p - SV_O)*SV_EX, (p - SV_O)*SV_EY, (p - SV_O)*SV_EZ];       // panel -> local
function sv_z(x, y, k) = let(q = sv2p(x, y), p = surf_pt(q[0], q[2], k)) (p[1] - q[1])/SV_EZ[1];
// servo box top below the upper wing surface: inner face of the skin (one line after a knife
// cut, the 2-line ceiling of the modelled pocket) + 0.15 mm glue gap
SV_TOP = (servo_bay == "open" ? servo_ceiling : line_width) + 0.15;

SV_YA = SV_BY - servo_size[1]/2 - servo_shaft[1] - servo_arm[1]/2; // arm plane y
SV_ZS = SV_T/2;                                                    // shaft height
SV_ZA = SV_ZS - servo_arm[0];                                      // arm hole (neutral, pointing out)
// local x where the line y = const crosses a spanwise line X = fx(s) (hinge axis, horn flange front)
function sv_line_x(fx, y, x = 0, it = 12) = it == 0 ? x :
  let(q = sv2p(x, y)) sv_line_x(fx, y, x + (fx(q[2]) - q[0])/SV_EX[0], it - 1);
SV_XH = sv_line_x(function(s) hinge_x_mm(s), SV_YA);                // hinge in the arm plane
// horn flange front: on the elevon's lower skin, clear of the hinge face at full throw over the
// whole flange width (y = SV_YA - 0.8 .. + 6.8)
SV_XW = max([for (y = [SV_YA - 0.8, SV_YA + 6.8]) sv_line_x(function(s) el_horn_x(s), y)]) + 0.5;


// planform diamond around the servo cell (half-diagonal hd) in local 2D coordinates
function sv_diamond(hd) = [for (k = [0:3]) let(a = 90*k, q = p2sv([SV_CC[0] + hd*cos(a), SV_O[1], SV_CC[1] + hd*sin(a)])) [q[0], q[1]]];
SV_TRAY = SV_T + 0.3;
// vertical diamond prism (the bay walls are vertical in the panel frame), in local coordinates
module sv_vprism(hd)
  multmatrix(minv(M_SV)) rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
    polygon([for (k = [0:3]) [SV_CC[0] + hd*cos(90*k), SV_CC[1] + hd*sin(90*k)]]);                                               // tray underside above the cover plane
// lowest ceiling (box top) over the sleeve footprint
SV_HMIN = min([for (i = [-8:8], j = [-8:8]) if (abs(i) + abs(j) <= 8)
                let(q = p2sv([SV_CC[0] + SV_HDO*i/8, SV_O[1], SV_CC[1] + SV_HDO*j/8])) sv_z(q[0], q[1], 1) - SV_TOP]);

module servo_box_local() if (servo_diag) servo_tray_box(); else servo_frame_box();

// cover screw posts: two posts in the diamond, as close to its walls as the corners (local [x, y];
// cover_screw_corners: planform directions from the bay centre, 0 = aft, 90 = outboard, 180 = fore;
// 45 = midway along the aft-outboard wall), clear of the servo, the arm and the servo lead
// (which leaves the bay through the inboard corner)
function sv_scr_at(a) = let(d = (SV_HDI - cover_screw[2]/2*sqrt(2) - 0.6)/(abs(cos(a)) + abs(sin(a))),
                            q = p2sv([SV_CC[0] + d*cos(a), SV_O[1], SV_CC[1] + d*sin(a)])) [q[0], q[1]];
assert(len(cover_screw_corners) >= 1, "cover_screw_corners: at least one screw post");
SV_SCR = [for (a = cover_screw_corners) sv_scr_at(a)];
function sv_rect_dist(p, x0, x1, y0, y1) = norm([max(x0 - p[0], 0, p[0] - x1), max(y0 - p[1], 0, p[1] - y1)]);
// gap between the screw posts and the servo case / arm swing
function sv_scr_fit(pts = SV_SCR) = min([for (p = pts)
  min(sv_rect_dist(p, -SV_L/2, SV_L/2, SV_BY - SV_W/2, SV_BY + SV_W/2),
      sv_rect_dist(p, 2*SV_XS - SV_XC, SV_XC, SV_YA - servo_arm[1]/2 - arm_clear, SV_YA + servo_arm[1]/2 + arm_clear),
      sv_rect_dist(p, SV_XS - 4.5, SV_XS + 4.5, SV_YA, SV_BY - SV_W/2)) - cover_screw[2]/2]);

// Diamond sleeve filling the bay (glued to the bay walls and the ceiling) with a tray:
// a plate above the servo, a locating rim around the case (trimmed to the sleeve, whose
// walls locate the servo where the rim has no room) and two screw posts for the cover.
// Place the servo into the tray from below (wing upside down); the cover is screwed on.
module servo_tray_box() {
  w = servo_wall; fo = sv_diamond(SV_HDO); fi = sv_diamond(SV_HDI);
  x0 = -SV_L/2 - w; x1 = SV_L/2 + w; y0 = SV_BY - SV_W/2 - w; y1 = SV_BY + SV_W/2 + w;
  bx = [min([for (q = fo) q[0]]), max([for (q = fo) q[0]])]; by = [min([for (q = fo) q[1]]), max([for (q = fo) q[1]])];
  difference() {
   intersection() {
    height_slab(bx[0] - 1, bx[1] + 1, by[0] - 1, by[1] + 1, 16, 16,
                function(x, y) sv_z(x, y, 1) - SV_TOP, function(x, y) servo_bulge > 0 ? 0 : -1);
    translate([bx[0] - 5, by[0] - 5, 0]) cube([bx[1] - bx[0] + 10, by[1] - by[0] + 10, 60]);
    union() {
      difference() { sv_vprism(SV_HDO); sv_vprism(SV_HDI); }                          // sleeve
      intersection() {                                                                // tray plate
        sv_vprism(SV_HDO);
        translate([bx[0] - 5, by[0] - 5, SV_TRAY]) cube([bx[1] - bx[0] + 10, by[1] - by[0] + 10, servo_tray_t]);
      }
      difference() {                                                                // locating rim
        intersection() {
          translate([x0, y0, 0]) cube([x1 - x0, y1 - y0, SV_TRAY + 0.01]);
          sv_vprism(SV_HDI + 0.05);                                                 // into the sleeve wall: overlap, not touch
        }
        translate([-SV_L/2, SV_BY - SV_W/2, -1]) cube([SV_L, SV_W, SV_TRAY + 1]);
        translate([SV_XS - 4.5, y0 - 1, -1]) cube([9, w + 2, SV_TRAY + 1]);       // shaft + arm hub slot
      }
      intersection() {                                                              // cover screw posts
        for (p = SV_SCR) translate([p[0], p[1], 0]) cylinder(h = SV_TRAY + 0.01, d = cover_screw[2], $fn = 32);
        sv_vprism(SV_HDO);
      }
    }
  }
    for (p = SV_SCR) translate([p[0], p[1], -1]) cylinder(h = SV_TRAY + 1, d = cover_screw[0], $fn = 16);  // pilot holes
  }
}

// Hinge-aligned box: sleeve around the servo, glued in through the opening; its top edge
// follows the upper skin (glued to it), corner stops hold the servo against the cover.
module servo_frame_box() {
  w = servo_wall; x0 = -SV_L/2 - w; x1 = SV_L/2 + w; y0 = SV_BY - SV_W/2 - w; y1 = SV_BY + SV_W/2 + w;
  difference() {
    intersection() {
      translate([x0, y0, 0]) cube([x1 - x0, y1 - y0, 40]);
      height_slab(x0 - 1, x1 + 1, y0 - 1, y1 + 1, 10, 8,
                  function(x, y) sv_z(x, y, 1) - SV_TOP, function(x, y) -1);
    }
    translate([-SV_L/2, SV_BY - SV_W/2, -1]) cube([SV_L, SV_W, 50]);
    translate([SV_XS - 4.5, y0 - 1, -1]) cube([9, w + 2, SV_ZS + 4.5 + 1]);     // shaft + arm hub slot
  }
  for (sx = [-1, 1], sy = [-1, 1]) let(cx = sx*SV_L/2, cy = SV_BY + sy*SV_W/2)
    if (!(sy < 0 && abs(cx - SV_XS) < 6))
      hull() {
        translate([cx - (sx > 0 ? 0.01 : 0), cy - (sy > 0 ? 0.01 : 0), SV_T + 0.3]) cube(0.01);
        translate([cx - (sx > 0 ? 3 : 0), cy - (sy > 0 ? 3 : 0), SV_T + 3.3]) cube([3, 3, 0.01]);
      }
}

// arm fairing / channel around the arm swing and the pushrod exit (aft)
SV_ARM_TIP = 1.75;                                                  // arm tip radius beyond the outer hole (trim the arm there)
SV_FZ = SV_ZA - SV_ARM_TIP - 0.5;                                   // channel bottom
SV_FX = servo_arm[0]*sin(servo_throw) + SV_ARM_TIP + 0.75;          // half swing + clearance
// (the ellipsoids alone are narrower than the channel at its bottom: the walls would end there and leave the roof loose in the
// air. SV_FE: the channel's profile (x from the shaft, z) + SV_FW, wide enough for a wall SV_FW thick beside it down to the roof)
SV_FW = 0.8;
SV_FC = SV_FZ + (servo_arm[0] + SV_ARM_TIP)*(1 - cos(servo_throw));   // the channel's bottom where the arm is at its throw
SV_FE = [[-SV_FX - SV_FW, -1], [-SV_FX - SV_FW, SV_FC], [-SV_ARM_TIP - 0.5, SV_FZ], [SV_FX + 3, SV_FZ]];
module fairing_outer()
  hull() {
    for (q = SV_FE, k = [-1, 1]) let(w = servo_arm[1]/2 + arm_clear + SV_FW)
      translate([SV_XS + q[0], SV_YA + k*w - (k > 0 ? 0.01 : 0), q[1] - (q[1] < -1 ? 0.6 : 0)]) cube(0.01);
    translate([SV_XS, SV_YA, 0]) scale([SV_FX + 3, servo_arm[1]/2 + 2.2, -SV_FZ + 1.2]) sphere(1, $fn = 32);
    translate([SV_XS + SV_FX + 6, SV_YA, 0]) scale([7, servo_arm[1]/2 + 1.8, -SV_FZ + 1.0]) sphere(1, $fn = 32);
  }
module fairing_channel() {
  hull() {     // arm swing below the cover plane + pushrod exit (open aft)
    translate([SV_XS - SV_FX, SV_YA - servo_arm[1]/2 - arm_clear, SV_FC]) cube([2*SV_FX, servo_arm[1] + 2*arm_clear, -SV_FC - 1]);
    translate([SV_XS - SV_ARM_TIP - 0.5, SV_YA - servo_arm[1]/2 - arm_clear, SV_FZ]) cube([SV_FX, servo_arm[1] + 2*arm_clear, -SV_FZ - 1]);
    translate([SV_XS + SV_FX + 20, SV_YA - servo_arm[1]/2 - arm_clear, SV_FZ]) cube([1, servo_arm[1] + 2*arm_clear, -SV_FZ - 1]);
  }
  // slot where the arm crosses the cover (inside the cut opening)
  translate([2*SV_XS - SV_XCS, SV_YA - servo_arm[1]/2 - arm_clear, SV_FZ]) cube([2*(SV_XCS - SV_XS), servo_arm[1] + 2*arm_clear, -SV_FZ + 0.5]);
}
// Cover: diamond following the cut opening + cover_ov, flat inner face (prints flat),
// outer face = lower wing contour offset by cover_t; streamlined arm fairing, open aft.
function sv_fp() = [for (k = [0:3]) let(a = 90*k, q = p2sv([SV_CC[0] + SV_D*cos(a), SV_O[1], SV_CC[1] + SV_D*sin(a)])) [q[0], q[1]]];
module servo_cover_local() if (servo_diag) servo_plug_local(); else servo_lid_local();

// Flush plug (servo_diag): fills the diamond bay opening (servo_box_gap seam), outer face
// = the wing's lower surface, flat inner face (prints flat) on the box and the screw posts;
// countersunk screw holes. Only the streamlined arm fairing stands out of the skin; where
// it runs past the opening it ends on the skin.
module servo_plug_local() if (servo_bulge > 0) servo_pod_local(); else {
  fp = sv_diamond(SV_HDO);
  bx = [min([for (q = fp) q[0]]), max([for (q = fp) q[0]])]; by = [min([for (q = fp) q[1]]), max([for (q = fp) q[1]])];
  difference() {
    union() {
      intersection() {
        sv_vprism(SV_HDO);
        height_slab(bx[0] - 1, bx[1] + 1, by[0] - 1, by[1] + 1, 16, 16,
                    function(x, y) 0, function(x, y) sv_z(x, y, -1));
      }
      intersection() {
        fairing_outer();
        height_slab(bx[0] - 20, bx[1] + 20, by[0] - 20, by[1] + 20, 30, 30,
                    function(x, y) sv_z(x, y, -1), function(x, y) -40);
      }
    }
    fairing_channel();
    for (p = SV_SCR) let(zs = sv_z(p[0], p[1], -1), h = (cover_screw[3] - cover_screw[1])/2) translate([p[0], p[1], 0]) {
      translate([0, 0, -20]) cylinder(h = 21, d = cover_screw[1], $fn = 20);                       // clearance hole
      translate([0, 0, zs - 0.01]) cylinder(h = h + 0.01, d1 = cover_screw[3] + 0.02, d2 = cover_screw[1], $fn = 32);  // countersink
      translate([0, 0, zs - 2]) cylinder(h = 2, d = cover_screw[3] + 0.02, $fn = 32);
    }
  }
}

// Servo fairing (servo_bulge > 0): the stack stands servo_bulge out of the base of the bay. The cover is a
// pod: a flat bottom plug_t below the base plane (prints flat on it; the screws countersink into it) around
// the diamond sleeve + 0.8 mm wall, faired into the skin servo_bulge_fair[0] / [1] mm per mm of bulge ahead
// of and behind it (along the chord). Its inside is open to the sleeve (which reaches out of the bay to the
// base plane) and to the arm channel; it is glued / screwed on like the flush plug.
SV_PW = 0.8;                                                        // pod side wall around the sleeve
function sv_skin_at(x, y) = sv_z(x, y, -1);                         // lower skin (local z) at local x, y
SV_PFB = sv_diamond(SV_HDO + SV_PW*sqrt(2));                       // pod footprint at the bottom
SV_PEX = [for (k = [0, 1]) let(d = (k == 0 ? -1 : 1)*(SV_HDO + SV_PW*sqrt(2) + servo_bulge_fair[k]*(servo_bulge + plug_t)),
            q = p2sv([SV_CC[0] + d, SV_O[1], SV_CC[1]])) [q[0], q[1]]];  // fore / aft fairing tips (on the skin)
// print plane of the pod: it lies rim down (flat bottom up); its highest rim point is trimmed flat 0.2 mm
// below the skin there, so the part has a defined face on the bed
SV_PZ1 = max([for (q = concat(SV_PFB, SV_PEX)) sv_skin_at(q[0], q[1])]) - 0.2;
module servo_pod_local() intersection() {
  translate([-200, -200, SV_PZ1 - 200]) cube([400, 400, 200]);
  servo_pod_body();
}
module servo_pod_body() {
  fb = SV_PFB; ex = SV_PEX;
  bx = [min([for (q = concat(fb, ex)) q[0]]) - 2, max([for (q = concat(fb, ex)) q[0]]) + 2];
  by = [min([for (q = concat(fb, ex)) q[1]]) - 2, max([for (q = concat(fb, ex)) q[1]]) + 2];
  difference() {
    union() {
      difference() {
        hull() {
          for (q = fb) translate([q[0], q[1], -plug_t - 0.01]) cylinder(h = 0.01, r = 0.5, $fn = 12);         // flat bottom
          for (q = concat(fb, ex)) translate([q[0], q[1], sv_skin_at(q[0], q[1]) + 0.3]) cylinder(h = 0.01, r = 0.5, $fn = 12);
        }
        height_slab(bx[0], bx[1], by[0], by[1], 24, 24, function(x, y) 40, function(x, y) sv_skin_at(x, y));  // inside the wing
      }
      intersection() {
        fairing_outer();
        height_slab(bx[0] - 20, bx[1] + 20, by[0] - 20, by[1] + 20, 30, 30,
                    function(x, y) sv_z(x, y, -1), function(x, y) -40);
      }
    }
    intersection() { sv_vprism(SV_HDO + 0.15*sqrt(2)); translate([-100, -100, 0]) cube([200, 200, 60]); }   // sleeve (glue gap)
    fairing_channel();
    for (p = SV_SCR) let(h = (cover_screw[3] - cover_screw[1])/2) translate([p[0], p[1], 0]) {
      translate([0, 0, -20]) cylinder(h = 21, d = cover_screw[1], $fn = 20);                              // clearance hole
      translate([0, 0, -plug_t - 0.01]) cylinder(h = h + 0.01, d1 = cover_screw[3] + 0.02, d2 = cover_screw[1], $fn = 32);
      translate([0, 0, -plug_t - 2]) cylinder(h = 2, d = cover_screw[3] + 0.02, $fn = 32);
    }
  }
}

// Lid (hinge-aligned box): flat inner face on a plane just outside the skin, outer face =
// lower wing contour offset by cover_t, overlapping the opening by cover_ov.
module servo_lid_local() {
  fp = sv_fp();
  bx = [min([for (q = fp) q[0]]), max([for (q = fp) q[0]])]; by = [min([for (q = fp) q[1]]), max([for (q = fp) q[1]])];
  difference() {
    union() {
      intersection() {
        translate([0, 0, -20]) linear_extrude(height = 20) polygon(fp);
        height_slab(bx[0] - 1, bx[1] + 1, by[0] - 1, by[1] + 1, 16, 16,
                    function(x, y) 0, function(x, y) sv_z(x, y, -1) - cover_t - max(0, SV_DEV));
      }
      intersection() { fairing_outer(); translate([-100, -100, -40]) cube([200, 200, 40]); }
    }
    fairing_channel();
  }
}

// Elevon horn (L-section: plate in the arm plane + flange glued to the elevon's lower skin)
function sv_lowx(x) = sv_z(x, SV_YA, -1);
function sv_lowp(x) = min(sv_z(x, SV_YA - 0.8, -1), sv_z(x, SV_YA + 0.8, -1)) - 0.05;   // plate top (glue gap)
module servo_horn_local() {
  xb = [for (i = [0:8]) SV_XW + 12*i/8];
  zh = sv_lowx(SV_XH); hm = max(horn_holes);
  difference() {
    union() {
      translate([0, SV_YA + 0.8, 0]) rotate([90, 0, 0]) linear_extrude(height = 1.6)
        polygon(concat([for (i = [8:-1:0]) [xb[i], sv_lowp(xb[i])]],
                       [[SV_XH - 3, zh - 4], [SV_XH - 3, zh - hm - 2.5], [SV_XH + 3, zh - hm - 2.5], [xb[8], sv_lowp(xb[8]) - 2.5]]));
      // flange y = SV_YA-0.8 .. +6.8, its glue face follows the skin exactly (0.05 mm glue gap)
      height_slab(SV_XW, SV_XW + 12, SV_YA - 0.8, SV_YA + 6.8, 8, 4,
                  function(x, y) sv_z(x, y, -1) - 0.05, function(x, y) sv_z(x, y, -1) - 1.25);
    }
    for (h = horn_holes) translate([SV_XH, SV_YA, zh - h]) rotate([90, 0, 0]) cylinder(h = 10, d = 1.3, center = true, $fn = 16);
  }
}
function sv_pushrod() = norm([SV_XH - SV_XS, 0, sv_lowx(SV_XH) - horn_holes[1] - SV_ZA]);
// fit checks (planform diamond): hinge-aligned, the box corners must pass through the bay
// opening; turned 45 deg, the case + rim must fit inside the diamond sleeve. The arm swing
// must pass through the opening (inside the sleeve).
function sv_dia(x, y) = let(q = sv2p(x, y)) abs(q[0] - SV_CC[0]) + abs(q[2] - SV_CC[1]);
function sv_dia3(x, y, z) = let(q = sv2p(x, y, z)) abs(q[0] - SV_CC[0]) + abs(q[2] - SV_CC[1]);
function sv_box_fit() = servo_diag
  ? SV_HDI - max([for (sx = [-1, 1], sy = [-1, 1], z = [0, SV_T]) sv_dia3(sx*SV_L/2, SV_BY + sy*SV_W/2, z)])
  : bay_hd() - max([for (sx = [-1, 1], sy = [-1, 1]) sv_dia(sx*(SV_L/2 + servo_wall), SV_BY + sy*(SV_W/2 + servo_wall))]);
function sv_arm_fit() = (servo_diag ? SV_HDI : bay_hd()) - max([for (x = [2*SV_XS - SV_XC, SV_XC]) sv_dia(x, SV_BY - SV_YO)]);

// ---------------------------------------------------------------------
//  Horn pad: the elevon is printed solid under the horn base, so the horn
//  force goes into solid material instead of the thin lower skin over empty
//  rib cells. The rib slits (and the elevon's LE web) are removed over the
//  horn footprint and replaced by vertical webs parallel to the hinge axis,
//  one double line (HP_P) apart, from the lower skin to 2 lines below the
//  upper skin, so their vase lines fuse into solid material. At the inboard
//  (print bottom) end the webs grow from the lower skin at rib_taper_angle.
//  Offsets d are measured aft of the hinge axis.
// ---------------------------------------------------------------------
HP_P  = 2*line_width + slit_w;                                     // web pitch: lines fuse
HP_D0 = hinge_gap/2 + EL_LEW;                                      // first web: at the elevon's LE web
HP_DS = [for (k = [0:30]) let(d = HP_D0 + k*HP_P) if (d <= SV_XW + 12 - sv_line_x(function(s) hinge_x_mm(s), SV_YA) + 0.5) d];
// span range: horn footprint (plate + flange) + 1 mm, plus the taper at the inboard end
HP_FS = [for (x = [SV_XW, SV_XW + 12], y = [SV_YA - 0.8, SV_YA + 6.8]) sv2p(x, y)[2]];
HP_TAPER = (max([for (d = HP_DS) let(s = (min(HP_FS) + max(HP_FS))/2) hp_top(d, s) - surf_pt(hinge_x_mm(s) + d, s, -1)[1]]) + 0.5)/tan(rib_taper_angle);
HP_S1 = max(HP_FS) + 1;
HP_S0 = min(HP_FS) - 1 - HP_TAPER;
// top of the pad web at offset d (panel y): 2 lines below the upper skin
function hp_top(d, s) = surf_pt(hinge_x_mm(s) + d, s, 1)[1] - 2*line_width - slit_w/2;
// (sa, sb: the part's own span - a pad crossing a part joint is cut there: none in the sleeve, the other part's
// share starting above its neck with its own taper)
module horn_pad_slits(n = 24, sa = -1e9, sb = 1e9) let(a = max(HP_S0, sa), b = min(HP_S1, sb)) if (b - a > 1) {
  ss = [for (i = [0:n]) lerp(a, b, i/n)];
  for (d = HP_DS) let(
      rows = [for (s = ss) let(x = hinge_x_mm(s) + d, lo = surf_pt(x, s, -1)[1],
                               top = min(hp_top(d, s), lo + 0.3 + (s - a)*tan(rib_taper_angle)))
                [x, lo, max(top, lo + 0.1), s]])
    if (max([for (q = rows) q[2] - q[1]]) >= 0.5)
      loft([for (q = rows) [[q[0] - slit_w/2, q[1] - 1, q[3]], [q[0] + slit_w/2, q[1] - 1, q[3]],
                            [q[0] + slit_w/2, q[2], q[3]], [q[0] - slit_w/2, q[2], q[3]]]]);
}
HP_DA = hinge_gap/2 + 0.3;                                         // zone: from just behind the apex
HP_DB = max(HP_DS) + HP_P + slit_w;                               // ribs >= one web pitch aft of the last web
// (its edges are wall_stops - lib/planform.scad: a rib leaving the zone starts at the skins)
module horn_pad_zone() {
  rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
    polygon([[hinge_x_mm(HP_S0) + HP_DA, HP_S0], [hinge_x_mm(HP_S0) + HP_DB, HP_S0],
             [hinge_x_mm(HP_S1) + HP_DB, HP_S1], [hinge_x_mm(HP_S1) + HP_DA, HP_S1]]);
  intersection() {
    wall_stop(function(s) hinge_x_mm(s) + HP_DA, HP_S0, HP_S1, 0.01, side = 1);
    rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
      polygon([[hinge_x_mm(HP_S0) - 30, HP_S0], [hinge_x_mm(HP_S0) + HP_DB, HP_S0], [hinge_x_mm(HP_S1) + HP_DB, HP_S1], [hinge_x_mm(HP_S1) - 30, HP_S1]]);
  }
  intersection() {
    wall_stop(function(s) hinge_x_mm(s) + HP_DB, HP_S0, HP_S1, 0.01, side = -1);
    rotate([90, 0, 0]) linear_extrude(height = 400, center = true)
      polygon([[hinge_x_mm(HP_S0) + HP_DA, HP_S0], [hinge_x_mm(HP_S0) + HP_DB + 30, HP_S0], [hinge_x_mm(HP_S1) + HP_DB + 30, HP_S1], [hinge_x_mm(HP_S1) + HP_DA, HP_S1]]);
  }
  zone_hat(function(s) hinge_x_mm(s) + HP_DA, function(s) hinge_x_mm(s) + HP_DB, HP_S1);
}
