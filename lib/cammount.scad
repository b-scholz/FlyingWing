// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  FPV camera mount (cam_mount = true): a bracket glued on top of hatch_nose that holds a micro / nano FPV
//  camera by its two side screws (the camera pivots on them: the tilt is set by hand, cam_tilt is drawn)
// =====================================================================
//  Uses: fuselage (b_up, ring_loft, x_seq), hatch (HATCH_X0, ht_wo, hatch_split).
//
//  Two printed halves (cam_mount, left / right; PLA or PETG, normal print, each lying on its cheek: no support): a
//  cheek beside the camera with the M2 pivot hole, and half of the base under it. The base's underside follows the
//  hatch's top skin, its top is flat (the camera's floor). Glue both halves onto hatch_nose with the camera between
//  them; the camera's lead goes into the cavity through a hole drilled in hatch_nose behind the mount (the vase hatch
//  cannot have it printed in: a hole would cut its layers in two).
// =====================================================================
CAM_ON = cam_mount;
CAM_S  = cam_size[0];                                      // case width = height
CAM_D  = cam_size[1];                                      // case depth (lens excluded)
CAM_Y0 = CAM_S/2 + cam_clear;                              // cheek inner face (|Y|)
CAM_Y1 = CAM_Y0 + cam_wall;                                // cheek outer face
CAM_XA = cam_x - 2;                                        // base from just ahead of the case front ...
CAM_XB = cam_x + CAM_D + 2;                                // ... to just behind it
// the camera's floor: cam_floor above the highest point of the skin under the base
CAM_ZB = max([for (k = [0:8], j = [0:4]) b_up(lerp(CAM_XA, CAM_XB, k/8), CAM_Y1*j/4)]) + cam_floor;
// pivot (the case's side screws, cam_hole[0] behind its front, at mid height): the case clears the floor up to cam_tilt
CAM_P  = [cam_x + cam_hole[0], CAM_ZB + CAM_S/2 + 1 + cam_hole[0]*sin(max(0, cam_tilt))];
module cam_half() {                                         // the left half (Y <= 0), aircraft frame
  difference() {
    union() {
      // base: Y -CAM_Y1 .. 0, from the skin up to the floor (left to right along the skin, back over the floor)
      ring_loft(x_seq(CAM_XA, CAM_XB, 2), function(X)
        concat([for (j = [0:8]) let(y = -CAM_Y1 + CAM_Y1*j/8) [y, b_up(X, y) - 0.2]], [[0, CAM_ZB], [-CAM_Y1, CAM_ZB]]));
      // cheek: the base's length up to a rounded top round the pivot
      translate([0, -CAM_Y0, 0]) rotate([90, 0, 0]) linear_extrude(height = cam_wall)
        hull() {
          translate([CAM_P[0], CAM_P[1]]) circle(r = 5, $fn = 32);
          translate([CAM_XA, CAM_ZB - 1]) square([CAM_XB - CAM_XA, 1]);
        }
    }
    translate([CAM_P[0], 0, CAM_P[1]]) rotate([90, 0, 0]) cylinder(h = 3*CAM_Y1, d = cam_hole[1], center = true, $fn = 24);   // M2
  }
}
module cam_mount_ac() if (CAM_ON) { cam_half(); mirror([0, 1, 0]) cam_half(); }
// the camera (drawn, at cam_tilt about the pivot)
module cam_model() if (CAM_ON)
  translate([CAM_P[0], 0, CAM_P[1]]) rotate([0, -cam_tilt, 0]) translate([-cam_hole[0], -CAM_S/2, -CAM_S/2]) {
    cube([CAM_D, CAM_S, CAM_S]);
    translate([0, CAM_S/2, CAM_S/2]) rotate([0, -90, 0]) cylinder(h = 6, d = 0.6*CAM_S, $fn = 24);
  }
// mass (PLA, solid ~ 70 %): base + cheeks
CAM_M = CAM_ON ? ((CAM_XB - CAM_XA)*2*CAM_Y1*cam_floor + 2*cam_wall*(CAM_XB - CAM_XA)*(CAM_P[1] - CAM_ZB + 5))*1.24*0.7/1000 : 0;
// fit: the base inside hatch_nose's top (its flange outline) over its length, ahead of the hatch split
CAM_FIT = CAM_ON ? [min([for (k = [0:10]) let(X = lerp(CAM_XA, CAM_XB, k/10)) ht_wo(X) - CAM_Y1]), hatch_split - CAM_XB, CAM_XA - HATCH_X0] : [0, 0, 0];
