// =====================================================================
//  Design "wing1m_fs": the 1 m wing (wing1m) with the servos in the fuselage and
//  elevons over the whole span
// =====================================================================
//  The elevon starts at the root face (elevon_root) and runs out to the tip; it is two
//  vase parts per side (elevon | elevon_tip), joined by a sleeve at the root | outer joint.
//  The root and the outer section both end in the hinge face. Two SG90 servos (9 g) stand
//  upright side by side in the fuselage cavity, between the battery bay and the spar joiner,
//  screwed by their tabs to printed rails (servo_mount). Each elevon is turned 1:1 by a 2 mm
//  torque rod on its hinge axis: glued into a printed tube in the elevon's inboard end, through
//  a bearing bore in the fuselage side wall, cranked up inside the cavity and linked by a
//  pushrod to its servo's arm. No servo bay, cover, horn or pod in the wing (no fairing drag),
//  and the servos' 18 g sit forward (balance). The fuselage's centre sections are 14 % thick
//  (wing1m: 12 %) to give the upright servos and their arms room.
// =====================================================================
include <wing1m.scad>
include <../airfoils/mh62.scad>
include <../airfoils/mh62_polar.scad>

/* [Wing (tools/optimize_vlm.py)] */
// optimised on the vortex-lattice analysis: tools/optimize_vlm.py --design designs/wing1m_fs.scad --stations 0,0.5,1:
// best trimmed L/D with the CG at 10 % static margin on the VLM neutral point; |trim| <= 4 deg, first stall inboard at
// CL >= 0.85, adverse yaw per unit roll rate within 5 % of the MH60 wing's, Dutch roll damped, spiral no worse, spars,
// servo installation and hinge slots fit. VLM L/D 13.26 -> 13.56. Sweep (10 .. 25 deg), the washout distribution and
// dihedral (0 .. 3 deg) stay. (The lifting-line optimum, MH62 / EH2010 / EH2010 with 8 deg, was worse in the VLM: 12.75,
// with much more up-elevon trim.) cm_ac of every station is the NeuralFoil value (polar[1]), as in the optimisation.
airfoils = [
  [0,   airfoil_MH62_slice(), airfoil_MH62_polar(), airfoil_MH62_polar()[1]],
  [0.5, airfoil_MH60_slice(), airfoil_MH60_polar(), airfoil_MH60_polar()[1]],
  [1,   airfoil_MH62_slice(), airfoil_MH62_polar(), airfoil_MH62_polar()[1]]];
sweep           = 15;
washout         = 10;
prandtl_twist_k = [0.468, 0.320, 0.212];
dihedral        = 0;

wing_sections = 2;      // (repeated: the Makefile reads it from the design file)

/* [Elevon] */
elevon_root   = true;   // elevon from the root face to the tip
hinge_pos     = 75;     // % chord at the axis points (end of the root fairing, s 55, and hinge_axis_s): a straight
                        // axis over the elliptic span lies further forward in between (~63 % mid span), so the elevon
                        // is ~25 % of the chord at the root and the tip and ~37 % mid span
hinge_stations = [0.2219, 0.3833, 0.706, 0.8047];   // tools/aeroelastic.py: hinge layout from the FEM beam on the VLM elevon loads
                        // s = 100, 172 (inner elevon part) and 316, 360 (elevon_tip; 370 splits the thin MH62 elevon's lower lip):
                        // 4 per side; the inner two moved by tools/aeroelastic.py (VLM elevon loads, FEM beam: utilisation 1.19 -> 0.96)
                        // (elevon shell EI with LW-PLA, TPU flex webs as springs 0.6 N/mm each, the torque rod as the
                        // root support, 2.2 - 2.5 N per elevon at 15 m/s / full throw and at 25 m/s / 10 deg): the
                        // largest hinge force is ~0.6 N (the 0.4 mm web takes it easily) and the hinge line sags
                        // ~1 mm at those loads, mostly the hinges' own TPU springiness, where the nose just touches
                        // the concave face (a harmless stop). 8 hinges only bring that to ~0.6 mm, 3 leave a 1.7 mm
                        // sag between them, 2 one of 6 mm. None can sit beyond s ~375 (the thin lower lip), and they
                        // stay clear of the torque tube (s 1 .. 31) and of the root | outer joint (s 212 .. 246)
horn_pad      = false;  // no horn: the torque rod drives the elevon

/* [Servo placement] */
servo_place   = "fuselage";
servo_cable   = false;  // no servo lead through the wing
fservo_drive  = "pushrod";  // SG90s are far too big for the low cavity at the hinge axes: cranks there, pushrods forward
// TowerPro SG90 (9 g): case length x along-shaft height x thickness; shaft 5.2 mm off the case centre, spline 4 mm high;
// mounting tabs 32.2 mm over both, 2.5 thick, their top 4.7 mm below the case top, M2 screws (1.6 mm pilot holes)
servo_size    = [22.4, 22.7, 12.0];
servo_shaft   = [5.2, 4.0];
servo_tabs    = [32.2, 2.5, 4.7, 1.6];
servo_mass    = 9;
servo_arm     = [5.5, 1.6]; // arm hole = crank length (1:1): drill a 1.6 mm hole 5.5 mm from the shaft in a stock arm
servo_arm_w   = 7;      // SG90 arm hub
fservo_x      = 0;      // servos right ahead of the spar joiner, behind the battery bay
fservo_yc     = 8;      // cases at |Y| 2 .. 14 (the arms point inboard, tips 1.5 mm apart at the centre line)
fservo_arm_in = true;
fservo_case_aft = false;  // case ahead of the shaft (arm at the aft end, toward the pushrod)
fservo_y      = 9;      // cranks at |Y| 9, where the cavity beside the hinge axis is tall enough for them
pushrod_d     = 1.2;
servo_slot    = 2;      // the mounts drop into a 2 mm slot in the cavity floor (located in X and Y; 2 mm of the 4 mm wall left)
torque_rod_d  = 2;      // 2 mm: the rod now spans |Y| 9 .. the elevon (torsion: ~3x stiffer than 1.5 mm)
torque_len    = 30;

/* [Spars] */
rear_spar_root_pos = 50;   // ahead of the hinge face, which lies at ~59 % (base chord) at the rear spar end
rear_spar_end_pos  = 48;   // (and ahead of the servo cases at the centre line)

/* [Fuselage] */
// centre sections 14 % instead of 12 % thick (wing1m): the upright SG90s with their arms need ~29 mm of cavity height
body_sections = [
  [0,  naca5("24114"), 330, -160],
  [14, naca5("24114"), 285, -120],
  [27, naca5("24111"), 190, -64]];

/* [Mass & CG] */
servo_box_mass = 0;     // (wing servo hardware: none)
// balance: the VLM puts the neutral point ~8 mm aft of the lifting line's, so every movable mass goes aft: the
// electronics into the aft compartment (between and behind the torque-rod cranks), the battery to the aft end of its bay
rx_mass       = 4;    rx_x  = 95;
fc_mass       = 3;    fc_x  = 95;
esc_mass      = 8;    esc_x = 100;    // near the motor (short motor leads)
np_shift      = 7.7;    // the VLM neutral point (X 73.1) lies 7.7 mm aft of the lifting line's (65.4): the target CG, the CG
                        // mark and the battery position use the VLM's (target_sm 10 % on it)
battery_pos   = "target";   // the battery where the 10 % CG needs it (aft part of its bay)
