// =====================================================================
//  Design "wing1m_winglet": the 1 m glider (wing1m_glider) with winglets instead of the fin
// =====================================================================
//  wing1m_glider without the fin on the tail cone; a winglet on each wing tip instead (lib/winglet.scad).
//  The wing no longer closes at the tip: it ends in a flush sleeve joint at the tip station, and the
//  winglet continues it in two vase parts per side:
//    winglet_root  a straight stub (the wing continued, rib grid and both rod tubes) and the first half
//                  of the bend; printed on its root face. The main and rear spar rods run straight on
//                  through the tip joint into the stub, so the rods carry the winglet.
//    winglet       the second half of the bend and the straight winglet; printed on its flat tip, the
//                  joint end up (sleeve joint with winglet_root). Neither part overhangs by more than half
//                  the bend (30 deg).
//  The section blends C1-smoothly from the wing airfoil into the winglet's NACA 0008 over the bend (chord,
//  LE line and twist as cubic Hermites matching the wing's slopes): the wing's upper surface turns into the
//  winglet's inboard face without a kink.
//  For the rods to reach the tip, the tip had to grow: a less elliptic planform (ell_fill 0.85: 61 mm chord
//  at the tip joint instead of a closing 19 mm cap), the 12.7 % MH80 (flying-wing section) at the tip and
//  6 % more thickness there (tip_thickness_scale): the 4 mm main rod needs 7.6 mm of depth 12 mm into the stub.
//  Size: the winglets are canted 30 deg outward and kept small. Even so they give ~2.4x the old fin's
//  Cn_beta (the bend itself is side area); larger ones made the spiral mode clearly divergent.
// =====================================================================
include <wing1m_glider.scad>
include <../airfoils/mh80.scad>
include <../airfoils/mh80_polar.scad>
include <../airfoils/mh45.scad>
include <../airfoils/mh45_polar.scad>

wing_sections = 2;      // (repeated: the Makefile reads these from the design file)
elevon_root   = true;
servo_place   = "fuselage";
motor         = false;
fin           = false;  // no fin: the winglets give the directional stability
winglet       = true;

/* [Planform and airfoils] */
ell_fill      = 0.85;   // 61 mm chord at the tip joint (s 455): the winglet's root and room for the rods
tip_thickness_scale = 1.06;   // MH80 13.5 % at the tip: the main rod's tube fits 12 mm into the stub
// VLM optimum (tools/optimize_vlm.py, 12/2026; 25 airfoils per station, chord / c/4 / twist stations): MH45 / MH62 / MH80
// with a more tip-loaded twist shape: best trimmed L/D 12.27 (was 12.10 with MH62 / MH60 / MH80), first stall at CL 0.86
// at eta 0.17 (was 0.84: below the 0.85 limit). Thinner tip sections (HS 526, RS 005a ...) were faster but leave no room
// for the rods; more chord, c/4 sweep or twist at single stations cost adverse yaw or the stall margin.
airfoils = [
  [0,   airfoil_MH45_slice(), airfoil_MH45_polar(), airfoil_MH45_polar()[1]],
  [0.5, airfoil_MH62_slice(), airfoil_MH62_polar(), airfoil_MH62_polar()[1]],
  [1,   airfoil_MH80_slice(), airfoil_MH80_polar(), airfoil_MH80_polar()[1]]];
prandtl_twist_k = [0.468, 0.5, 0.032];

/* [Elevon] */
hinge_axis_s  = 455;    // the axis' outboard point at the tip joint (the elevon ends there, 1 mm short of winglet_root)

/* [Spars] */
main_spar_d   = 4;      // 4 mm solid carbon rod (instead of wing1m's 4 x 3 tube): stiffer and stronger where it carries
main_spar_gpm = 20;     // the winglet, same 4.3 mm bore (the printed parts do not change)
rear_spar_d   = 2;      // 2 mm solid carbon rod
rear_spar_gpm = 5;
main_spar_end = 467;   // both rods through the tip joint (s 455) 12 mm into the winglet stub (14 mm), 3 mm past
rear_spar_end = 467;    // the joint's sleeve

/* [Winglets] */
winglet_stub  = 14;
winglet_r     = 25;
winglet_cant  = 25;   // tools/optimize_vlm.py --vars wl_toe,wl_cant (VLM, winglets as lifting surfaces)
winglet_toe   = 2;     // toe-out (deg, nose outboard)
winglet_h     = 20;     // tip 36 mm above the wing
winglet_chord = [40, 22];
winglet_sweep = 30;
winglet_t     = 0.08;
winglet_ribgrid = 20;

/* [Mass & CG] */
// balance: the fin's 1 g leaves the tail cone and 2 x 2.3 g of winglet sit at the tips (X ~170), far aft: no lead
// needed any more, the battery goes to the front of its bay (VLM: 9.9 % static margin as built)
tail_ballast  = [0, 0];
np_shift      = 13.2;   // VLM neutral point X 80.3 (winglets as lifting surfaces), lifting line 67.1
hinge_stations = [0.2686, 0.388, 0.7057, 0.8047];   // tools/aeroelastic.py: hinge layout from the FEM beam on the VLM elevon loads
target_sm     = 13.5;   // static margin the battery bay allows: the VLM neutral point (winglets as lifting surfaces) lies further aft than the bay (ended by the fuselage servos ahead of the joiner) can follow
