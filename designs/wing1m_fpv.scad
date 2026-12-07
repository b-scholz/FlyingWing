// =====================================================================
//  Design "wing1m_fpv": wing1m_winglet3 with a motor, an FPV camera and a long-endurance Li-ion pack
// =====================================================================
//  The 1 m winglet wing (winglets, 3 mm main rod) as a powered FPV wing:
//    * pusher motor on the tail cone (as wing1m), the set chosen by tools/propulsion.py for this weight and battery
//    * FPV camera (19 mm micro) in a two-piece mount glued on hatch_nose (cam_mount, lib/cammount.scad): it pivots on its
//      side screws (set the uptilt by hand); its lead goes in through a hole drilled in the hatch
//    * SpeedyBee F405 WING MINI flight controller (37 x 26 x 14 mm, ~23 g with its power board; INAV or ArduPilot) on the
//      cavity floor ahead of the battery, where the fuselage is deepest (the report checks the fit)
//    * battery: 2S1P Li-ion, two 18650 cells side by side (3500 mAh class, 8 A continuous, ~100 g, 70 x 38 x 20 mm with
//      wrap and leads): about 2.5x the energy of a LiPo of the same mass at cruise currents; ahead of the spar joiner
//    * VTX + antenna and the ESC in the aft compartment, GPS on hatch_tail
//  Changes against wing1m_winglet3 that the payload forced:
//    * wing servos (as wing1m: a slim micro servo in each wing's bay, horn and pushrod) instead of the fuselage servos and
//      torque rods: their mounts sat where the battery has to go; the rear rod therefore ends at s 225 (2 mm), inboard of
//      the servo bay; the 3 mm main rod still carries the winglet
//    * sweep 8 deg (was 15) and washout 13: the heavy battery cannot sit at the joiner, and a less swept wing moves the
//      CG target forward to where it can (static margin 13 % as built instead of ~25 % at 15 deg)
//    * a thicker (15 %), slightly shorter fuselage and a 42 mm hatch for the pack and the flight controller
// =====================================================================
include <wing1m_winglet3.scad>

wing_sections = 2;      // (repeated: the Makefile reads these from the design file)
elevon_root   = true;
servo_place   = "wing";
motor         = true;
fin           = false;
winglet       = true;

/* [Planform] */
sweep         = 8;
washout       = 13;

/* [Elevon and wing servo] (as wing1m: slim 6 mm micro servo, ~4 g, ASSUMED) */
horn_pad      = true;
servo_cable   = true;
servo_size    = [20, 15, 6];
servo_shaft   = [5, 2.5];
servo_arm     = [5, 1.5];
servo_arm_w   = 4;
servo_mass    = 4;
servo_bulge   = 3.5;
servo_yaw     = 38;     // (33 on wing1m: this airfoil's bay cell needs the servo turned further for its sleeve and arm)
servo_chord_pos = 45.0; // bay 1.7 % further forward than wing1m's (46.72): with this design's hinge face the open bay's aft
                        // wall left too thin a strip to the hinge face's web there (vase check: 44.8 .. 45.2 % pass)
servo_slot    = 0;

/* [Spars] */
rear_spar_d   = 2;      // 2 mm rod, ending inboard of the servo bay (as wing1m)
rear_spar_gpm = 5;
rear_spar_end = 232;    // just inside the outer section (s2 228), inboard of the wing servo's bay (s ~239 .. 273), on winglet3's rear spar line (50 -> 48 %)

/* [Fuselage: room for the 18650 pack and the flight controller] */
body_sections = [
  [0,  naca5("24115"), 310, -140],
  [16, naca5("24114"), 270, -104],
  [30, naca5("24111"), 185, -56]];
hatch_x       = [-125, 72];
hatch_w       = 42;     // the pack (38 mm) goes in flat
cam_mount     = true;
cam_size      = [19, 20];   // micro camera (e.g. 19 x 19 x 20 mm, 1.8 mm lens)
cam_x         = -96;    // case front: on hatch_nose's front, looking over the nose
cam_tilt      = 15;
cam_mass      = 6;

/* [Tail cone and motor] (as wing1m; tools/propulsion.py --apply chooses the set) */
cone_len      = 43;
cone_d        = 19;
cone_wall     = 2.0;
motor_bolts   = [12, 12];
motor_bolt_d  = 3.2;    // M2 heat-set inserts
motor_shaft_d = 8;
mount_t       = 3;
mount_sleeve  = 6;
mount_wall    = 1.2;
prop_d        = 152;
motor_mass    = 27;
motor_kv      = 2300;
prop_pitch    = 4;
battery_cells = 2;
static_thrust = 270;

/* [Mass & CG] */
battery_mass  = 100;    // 2S 3500 Li-ion (2 x 18650, ~47 g each + leads and wrap)
battery_len   = 70;
battery_size  = [70, 38, 20];
esc_mass      = 12;    esc_x = 95;     // ESC, aft compartment by the motor
rx_mass       = 3;    rx_x  = 90;     // ELRS receiver
fc_mass       = 23;   fc_x  = -60;    // SpeedyBee F405 WING MINI stack (with its power board and BEC)
fc_size       = [37, 26, 14];
extra_items   = [[8, 100],            // VTX (25-400 mW) + antenna, aft compartment
                 [6, 40]];            // GPS / compass (M10 mini) on hatch_tail
wiring_mass   = 10;
tail_ballast  = [0, 0];
np_shift      = 7.9;   // VLM neutral point X 53.5 (winglets as lifting surfaces), lifting line 45.6
hinge_stations = [0.273, 0.3147, 0.7613, 0.8047];   // tools/aeroelastic.py: hinge layout from the FEM beam on the VLM elevon loads
winglet_cant  = 6;   // tools/optimize_vlm.py --vars wl_toe,wl_cant (VLM, winglets as lifting surfaces)
winglet_toe   = 2;     // toe-out (deg, nose outboard)
target_sm     = 10;   // (its own: the battery bay reaches the 10 % CG; wing1m_winglet3 needs 13)
