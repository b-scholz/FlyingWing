// =====================================================================
//  Design "wing2_5m": 2.5 m vase-mode flying wing with winglets, a pusher motor, flaperons and elevons
// =====================================================================
//  Replaces the 3 m design (wing3m): at 3 m the printed wing's first bending mode (5.6 Hz) met the short period in
//  body-freedom flutter at 16 m/s, below the 25 m/s dive speed, and no carbon rod layout fixed it without breaking
//  the shell outboard (tools/aeroelastic.py, tools/spar_opt.py). The same configuration at 2.5 m: the bending
//  frequency rises with 1 / span^2 and the elevons sit on a stiffer outer wing.
//  Span 2500 mm, the wing1_8_default construction scaled up: five vase sections per side (root | mid | mid2 | flap | tip,
//  mid_count = 2, each <= 244 mm print height on the X1C), a 10 x 8 mm main and a 3 mm rear carbon spar, winglets
//  instead of the fin (lib/winglet.scad), the fuselage of the 3 m design (200 mm wide, 4S 2600).
//  Control surfaces on one straight hinge axis per side (TPU flat hinges):
//    flaperon  root + mid sections (flaperon_sections = 2, s 1 .. 465, 2 vase parts), driven 1:1 by a torque rod from a
//              servo in the fuselage (servo_place = "fuselage").
//    elevon    flap + tip sections (s 699 .. 1149, 2 parts), driven by a wing servo in the flap section's bay (horn).
//  mid2 keeps its plain trailing edge.
//  Aerodynamics as the 3 m design: airfoils MH64 / MH64 / EH2010 (root / mid / tip), sweep 16 deg, washout 9 deg in the
//  Prandtl bell shape, dihedral 0 (sweep and winglets give Cl_beta).
// =====================================================================
include <wing1_8_default.scad>
include <../airfoils/mh64.scad>
include <../airfoils/mh64_polar.scad>
include <../airfoils/eh2010.scad>
include <../airfoils/eh2010_polar.scad>

/* [Planform] */
span          = 2500;
body_width    = 200;    // bw 100: S = 1150
root_chord    = 250;
root_fillet   = 120;
sweep         = 16;
ell_fill      = 0.90;
washout       = 9;
airfoils = [
  [0,   airfoil_MH64_slice(),   airfoil_MH64_polar(),   airfoil_MH64_polar()[1]],
  [0.5, airfoil_MH64_slice(),   airfoil_MH64_polar(),   airfoil_MH64_polar()[1]],
  [1,   airfoil_EH2010_slice(), airfoil_EH2010_polar(), airfoil_EH2010_polar()[1]]];

/* [Wing sections] */
wing_sections = 4;
root_len      = 233;
mid_len       = 233;
mid_count     = 2;      // root | mid | mid2 | flap | tip
flap_len      = 233;    // s2 = 699, s3 = 932, tip 218 (+ the winglet sleeve)

/* [Control surfaces] */
flaperon      = true;
elevon_root   = false;
servo_place   = "fuselage";   // fuselage servos drive the flaperons (torque rods), wing servos the elevons
hinge_pos     = 74;
hinge_axis_s  = 1120;
flaperon_sections = 2;  // root + mid: 466 mm
flaperon_hinge_stations = [0.3605, 0.4257, 0.5652, 0.6609, 0.8917];   // tools/aeroelastic.py: hinge layout from the FEM beam on the VLM elevon loads
                        // part joint at s 233, 2 hinges per part); tools/aeroelastic.py --apply refines them
hinge_stations = [0.0754, 0.3232, 0.4315, 0.6837, 0.9];   // tools/aeroelastic.py: hinge layout from the FEM beam on the VLM elevon loads
horn_pad      = true;
torque_rod_d  = 2;
torque_len    = 40;
servo_span_pos = 0.46;  // the elevon servo bay (and the horn pad) outboard of the elevon's first hinge
fservo_y      = 24;

/* [Spars] */
main_spar_d   = 10;     // 10 x 8 carbon tube
main_spar_gpm = 44;
rear_spar_d   = 3;      // 3 mm carbon rod
rear_spar_gpm = 11;
main_spar_end = 1030;   // into the tip section (s3 = 932)
rear_spar_end = 680;    // ends in mid2, short of the flap section's servo bay
rear_spar_root_pos = 58;
rear_spar_end_pos  = 52;
ribgrid       = 56;
nose_box_pos  = 12.5;

/* [Fuselage] */
body_sections = [
  [0,  naca5("24112"), 624, -225],
  [31, naca5("24112"), 560, -178],
  [62, naca5("24111"), 390,  -92]];
body_split    = 15;
hatch_x       = [-200, 225];
hatch_split   = 0;
hatch_w       = 48;

/* [Winglets] */
fin           = false;
winglet       = true;
winglet_stub  = 30;
winglet_r     = 60;
winglet_cant  = 30;   // tools/optimize_vlm.py --vars wl_toe,wl_cant (VLM, winglets as lifting surfaces)
winglet_toe   = 1;     // toe-out (deg, nose outboard)
winglet_h     = 110;
winglet_chord = [100, 55];
winglet_sweep = 30;
winglet_t     = 0.08;
winglet_ribgrid = 30;

/* [Motor] */
motor         = true;
cone_len      = 90;
cone_d        = 36;
motor_bolts   = [16, 19];
prop_d        = 229;    // 9" folding (tools/propulsion.py: 2216-880, 9x4, 4S)
motor_mass    = 89;
motor_kv      = 880;
prop_pitch    = 4;
battery_cells = 4;
static_thrust = 999;

/* [Mass & CG] */
battery_mass  = 290;    // 4S 2600
battery_len   = 130;
battery_size  = [130, 43, 32];
esc_mass      = 20;     // 20 A ESC (tools/propulsion.py), Rx and flight computer in the aft compartment
battery_pos   = "target";   // the battery sits where the CG is at target_sm
wiring_mass   = 40;
servo_mass    = 12;
np_shift      = 25.5;   // VLM neutral point X 204.3 (winglets as lifting surfaces), lifting line 178.8
motor_shaft_d = 10;   // tools/propulsion.py: 2216-880, 9x4 folding, 4S
motor_bolt_d = 4.0;   // tools/propulsion.py: 2216-880, 9x4 folding, 4S
main_spar_root_pos= 42;   // main rod from 42 % at the root (to 25 % at its end): joiner and battery bay end 42 mm further aft, so the battery reaches the 10 % CG on the VLM neutral point (winglets as surfaces)
