// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  V-tail (v_tail = true): two fixed panels on the fuselage's tail end, in place of the fin
// =====================================================================
//  A tailplane behind the CG holds the nose up, which a flying wing otherwise gets from reflexed airfoils and washout, and it
//  stabilises in pitch and yaw. The panels do not move: the elevons stay the only control surfaces.
//    vtail        a panel: vase part like the fin (NACA 00xx, diagonal ribs, closed tip), printed on its flat root. Symmetric, so the
//                 left and the right one are the same part
//    vtail_mount  printed normally: the tab that fits the pocket the fin would have (lib/tailcone.scad), and a socket for
//                 each panel, at the angle vt_dihedral over the horizontal and the incidence vt_inc
//  Panel frame (right panel): x from the root LE aft, n normal to the panel (up and inboard), l along the panel from the
//  centre plane. Its origin lies on the centre line at X = FIN_XLE, height VEE_Z; the incidence turns the panel about its root quarter chord.
//  Aerodynamics: VEL_* in lib/estimate.scad (lifting line), tools/vlm_wing.py, tools/cfd_geom.py.
// =====================================================================
assert(!v_tail || !fin, "v_tail = true takes the fin's place: fin = false");
assert(!v_tail || (vt_dihedral >= 25 && vt_dihedral <= 60), "vt_dihedral must lie between 25 and 60 deg");
assert(!v_tail || abs(vt_inc) <= 8, "vt_inc must lie between -8 and 8 deg");
VEE_C  = v_tail ? vt_chord : [1, 1];
VEE_W  = 0.9;                                                // socket wall: two lines
VEE_HT = 5*vt_t*0.1*VEE_C[0];                                 // half the root's thickness
VEE_HS = VEE_HT + fin_clear + VEE_W;                           // ... and the socket's
VEE_L0 = VEE_HS*tan(vt_dihedral) + 0.8;                       // the panels' root faces: clear of each other at the centre plane
VEE_L1 = VEE_L0 + vt_socket;                                  // the sockets' mouths
VEE_L2 = VEE_L1 + vt_h;                                       // the tips
VEE_XP = FIN_XLE + VEE_C[0]/4;                                // the incidence's axis
// the lowest place where the sockets, which meet on the centre line at n/cos(vt_dihedral) below the panels' plane, clear the skin by VEE_UP: on a
// short stem, so no thin wedge stays between the mount and the tail cone for the air to separate in
VEE_UP = 4;
VEE_Z  = !v_tail ? 0 : VEE_UP + max([for (k = [0:20]) let(u = k/20, x = VEE_C[0]*(u - 0.25), h = 5*vt_t*(0.2969*sqrt(u) - 0.1260*u - 0.3516*u*u + 0.2843*u*u*u - 0.1036*u*u*u*u)*VEE_C[0] + fin_clear + VEE_W,
            X = VEE_XP + cos(vt_inc)*x - sin(vt_inc)*h) fin_top(min(max(X, FIN_XLE), FIN_XTE - 0.01)) + (sin(vt_inc)*x + cos(vt_inc)*h)/cos(vt_dihedral)]);
// a point [x, n, l] of the panel frame in the aircraft (sg = 1: right, -1: left)
function vt_pt(p, sg = 1) = let(x = p[0] - VEE_C[0]/4, N = -sin(vt_inc)*x + cos(vt_inc)*p[1])
  [VEE_XP + cos(vt_inc)*x + sin(vt_inc)*p[1], sg*(p[2]*cos(vt_dihedral) - N*sin(vt_dihedral)), VEE_Z + p[2]*sin(vt_dihedral) + N*cos(vt_dihedral)];
// the same as a matrix for geometry in [x, -n, l]
VEE_M = let(o = vt_pt([0, 0, 0]), a = vt_pt([1, 0, 0]) - o, b = vt_pt([0, -1, 0]) - o, c = vt_pt([0, 0, 1]) - o)
  [[a[0], b[0], c[0], o[0]], [a[1], b[1], c[1], o[1]], [a[2], b[2], c[2], o[2]], [0, 0, 0, 1]];

VEE_CP = max(fin_cap, vt_t*VEE_C[1]);                         // the closing tip
function vt_u(l)  = clamp01((l - VEE_L1)/vt_h);
function vt_c(l)  = lerp(VEE_C[0], VEE_C[1], vt_u(l));
function vt_xl(l) = vt_h*tan(vt_sweep)*vt_u(l);
function vt_k(l)  = let(u = clamp01((l - (VEE_L2 - VEE_CP))/VEE_CP)) 0.04 + 0.96*(1 - u*u);
function vt_hw(u, l) = vt_k(l)*max(5*vt_t*(0.2969*sqrt(u) - 0.1260*u - 0.3516*u*u + 0.2843*u*u*u - 0.1036*u*u*u*u)*vt_c(l), 0.45);
function vt_ring(l) = let(c = vt_c(l), x0 = vt_xl(l))
  concat([for (u = FIN_U) [x0 + c*u, -vt_hw(u, l), l]], [for (i = [23:-1:1]) [x0 + c*FIN_U[i], vt_hw(FIN_U[i], l), l]]);
VEE_LS = concat([VEE_L0, VEE_L1], [for (k = [1:12]) VEE_L1 + (vt_h - VEE_CP)*k/12], [for (k = [1:6]) VEE_L2 - VEE_CP + VEE_CP*k/6]);
module vt_slits() difference() {
  rotate([90, 0, 0]) linear_extrude(height = 100, center = true) intersection() {
    translate([-5, VEE_L0 - 1]) square([VEE_C[0] + vt_h*tan(vt_sweep) + 10, VEE_L2 - VEE_CP - 1 - (VEE_L0 - 1)]);
    diag_lines(-5, VEE_C[0] + vt_h*tan(vt_sweep) + 5, VEE_L0 - 1, VEE_L2, [0, VEE_L0], fin_ribgrid);
  }
  translate([-1000, -bridge_h/2, -1000]) cube([2000, bridge_h, 2000]);
}
module vtail_local() difference() { loft([for (l = VEE_LS) vt_ring(l)]); vt_slits(); }
module vtail_ac(ex = 0) if (v_tail) both_sides() translate([0, ex*cos(vt_dihedral), ex*sin(vt_dihedral)]) multmatrix(VEE_M) vtail_local();

// the root section grown by d, as 2D points [x, y]
VEE_R0 = [for (p = vt_ring(VEE_L0)) [p[0], p[1]]];
module vt_out(d) offset(delta = d) polygon(VEE_R0);
// mid plane of the two panels on the centre line, where the tab ends
function vt_zm(X) = VEE_Z - tan(vt_inc)*(X - VEE_XP)/cos(vt_dihedral);
module vtail_mount_ac() if (v_tail) difference() {
  union() {
    intersection() {                                        // the tab: the panels' root section, upright, down to the pocket's floor
      translate([0, 0, FIN_ZB - 1]) linear_extrude(height = 200)
        polygon(concat([for (u = FIN_U) [FIN_XLE + FN_C[0]*u, -fin_hw(FIN_XLE + FN_C[0]*u)]], [for (i = [23:-1:1]) [FIN_XLE + FN_C[0]*FIN_U[i], fin_hw(FIN_XLE + FN_C[0]*FIN_U[i])]]));
      fin_bottom_cut();
      rotate([90, 0, 0]) translate([0, 0, -50]) linear_extrude(height = 100)
        polygon([[FIN_XLE - 9, vt_zm(FIN_XLE - 9)], [FIN_XTE + 9, vt_zm(FIN_XTE + 9)], [FIN_XTE + 9, -300], [FIN_XLE - 9, -300]]);
    }
    both_sides() intersection() {
      multmatrix(VEE_M) translate([0, 0, -30]) linear_extrude(height = VEE_L1 + 30) vt_out(fin_clear + VEE_W);
      translate([-500, -0.01, -500]) cube([1000, 500, 1000]);
    }
  }
  both_sides() multmatrix(VEE_M) translate([0, 0, VEE_L0]) linear_extrude(height = vt_socket + 1) vt_out(fin_clear);
}
// clearance of the sockets over the skin (mm): along the centre line and at their mouths
function vt_skin() = min([for (k = [0:20], e = [0, 1]) let(x = lerp(0, VEE_C[0], k/20), h = vt_hw(k/20, VEE_L0) + fin_clear + VEE_W, p = vt_pt([x, -h, e ? VEE_L1 : -h*tan(vt_dihedral)])) p[2] - fin_top(min(max(p[0], FIN_XLE), FIN_XTE - 0.01))]);

// ---------------------------------------------------------------------
//  Numbers for the estimate: one panel's exposed area, mean chord, quarter-chord point, masses
// ---------------------------------------------------------------------
VEE_SP  = v_tail ? (VEE_C[0] + VEE_C[1])/2*vt_h : 0;           // mm2, outboard of the sockets
VEE_SI  = v_tail ? VEE_C[0]*VEE_L1 : 0;                        // ... and from there in to the centre plane (carries lift, too)
VEE_MAC = 2/3*(pow(VEE_C[0], 2) + VEE_C[0]*VEE_C[1] + pow(VEE_C[1], 2))/(VEE_C[0] + VEE_C[1]);
VEE_LM  = (VEE_SI*VEE_L1/2 + VEE_SP*(VEE_L1 + vt_h/3*(VEE_C[0] + 2*VEE_C[1])/(VEE_C[0] + VEE_C[1])))/max(1, VEE_SI + VEE_SP);   // the whole half's centroid
VEE_AC  = vt_pt([vt_xl(VEE_LM) + vt_c(VEE_LM)/4, 0, VEE_LM]);
VEE_AR  = pow(2*VEE_L2, 2)/max(1, 2*(VEE_SI + VEE_SP));         // the two panels unfolded
VEE_A   = 2*PI*VEE_AR/(2 + sqrt(VEE_AR*VEE_AR + 4));            // lift slope of a panel, normal to it (/rad)
VEE_M1  = !v_tail ? 0 : sumv([for (k = [0:len(VEE_LS) - 2]) let(l = (VEE_LS[k] + VEE_LS[k + 1])/2, r = [for (p = vt_ring(l)) [p[0], p[1]]])
           (perim(r)*line_width + area2d(r)*2*sqrt(2)/fin_ribgrid*2*line_width)*(VEE_LS[k + 1] - VEE_LS[k])])*rho_wing/1000;   // a panel (g)
// the mount (PLA): the sockets' walls, the rest two lines round a 15 % infill
VEE_MM  = !v_tail ? 0 : let(a = area2d(VEE_R0), p = perim(VEE_R0), h = 2*VEE_L0 + VEE_Z - FIN_Z0 + (FG_D[0] + FG_D[1])/2)
           (2*p*VEE_W*vt_socket + min(a, p*0.9 + 0.15*a)*h)*1.24/1000;

// the fin's figures for the estimate, the reports and the lateral models: the fin's own, or a vertical surface with the V-tail's side force
// (2 panels x sin^2 of their angle) and rolling moment (its height: the arm of the panels' normal forces about the X axis)
FIN_S   = v_tail ? 2*(VEE_SI + VEE_SP)*pow(sin(vt_dihedral), 2) : FIN_S0;
FIN_A   = v_tail ? VEE_A : FIN_A0;
FIN_MAC = v_tail ? VEE_MAC : FIN_MAC0;
FIN_XAC = v_tail ? VEE_AC[0] : FIN_XAC0;
FIN_ZAC = v_tail ? VEE_Z + VEE_LM/sin(vt_dihedral) : FIN_ZAC0;
FIN_M   = v_tail ? 2*VEE_M1 + VEE_MM : FIN_M0;
