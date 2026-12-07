// =====================================================================
//  Design "wing1m": 1 m span version of the default wing, target all-up weight 250 g
// =====================================================================
//  The default design scaled by ~0.54 (span 1860 -> 1000 mm). Same planform shape, sweep,
//  washout and airfoil (the bell loading and the pitch stability do not depend on size), two wing
//  sections per side (root | outer, printable on a Bambu Lab X1C: 256 x 256 x 250 mm), the
//  structure re-sized for the smaller loads: 4 mm / 2 mm carbon spars, a coarser rib grid, a
//  thinner fuselage wall, micro servos, an 1806-class motor with a 5" folding prop and a
//  2S 450 mAh battery. Extrusion widths stay the same (they set the shell mass, which therefore
//  only scales with the area: the printed structure is the hard part of the weight budget).
//  ASSUMED components (set them to the parts you use): servo, motor, battery, ESC, receiver.
// =====================================================================
include <wing1_8_default.scad>

/* [Planform] */
span          = 1000;
body_width    = 90;     // the 2S 450 battery (17 mm wide) lies flat in the cavity
root_chord    = 116;
root_fillet   = 55;
tip_cap_len   = 16;

/* [Wing sections] */
wing_sections = 2;      // root | outer, one joint per wing, both parts print standing (X1C: 250 mm high)
root_len      = 228;    // root: 228 + 9 mm sleeve = 237 mm print height; the outer section is the rest (227 mm)
joint_len     = 8;

/* [Elevon] */
hinge_pos     = 73.5;   // 1.5 % aft of the default: room for the servo bay ahead of the hinge face's web
hinge_axis_s  = 446;    // axis centred in the thin tip, so the elevon runs into the tip's closing knife edge
elevon_tip_chord = 1;   // no chord limit: the elevon reaches the tip
elevon_end_skin = 0;    // ... ending only where the axis meets the skin: s 450 of 455, in the tip's knife edge
                        // (1.5 mm, the default, would end it at s 370; 1.0 at s 433, leaving a notch behind the face)
elevon_cap    = 3;
hinge_slot    = [7, 7, 1.0];
hinge_stations = [0.2153, 0.3230, 0.4306, 0.5383, 0.6460];   // s = 276, 299.5, 323, 346.5, 370 on the 221 mm elevon: all
                        // outboard of the servo bay (the first slot's webs reach the pocket's aft corner at s 272) and of
                        // the rear spar end; five, as the outboard ones grip the thin elevon only shallowly (one beyond s ~375
                        // splits the elevon's thin lower lip; the last 80 mm run free to the tip)

/* [Rib grid] */
ribgrid       = 37;     // coarse (scaled: 26 mm): lighter; one cell is the servo bay. Its 34 mm diagonal is just the
                        // room between the main spar tube and the hinge face (a 44 mm cell cut the tube)
hole_min_t    = 6;

/* [Spars] */
main_spar_d   = 4;      // 4 x 3 carbon tube
rear_spar_d   = 2;      // 2 mm carbon rod
main_spar_end = 340;    // ends in the outer section, where the airfoil still holds the 4 mm tube
rear_spar_end = 240;    // just inside the outer section (s 228 .. 455): the hinge slots (72 % chord) lie right behind the
                        // rear spar (65 %), so it ends inboard of the first hinge; also where the airfoil is deep enough for it
rear_spar_root_pos = 67;   // further aft than on the default: room for the servo bay cell between the spars
rear_spar_end_pos  = 65;
main_spar_gpm = 10;
rear_spar_gpm = 5;

/* [Servo] (ASSUMED: slim 6 mm micro wing servo, ~4 g) */
servo_size    = [20, 15, 6];
servo_shaft   = [5, 2.5];
servo_arm     = [5, 1.5];   // short arm: the arm fairing below the servo fairing stays shallow
servo_arm_w   = 4;
cover_screw   = [1.0, 1.6, 3.5, 2.8];   // M1.4 self-tapping screws
plug_t        = 1.0;
servo_tray_t  = 0.7;
servo_chord_pos = 46.72; // bay centred between the main spar tube and the hinge face's web (0.8 mm each side)
servo_span_pos  = 0.1234;  // bay centre at s 256: its inboard corner just clears the joint neck (s 228 + 9),
                        // the most room between the spars there
servo_yaw     = 33;     // servo turned nearly along the bay walls (fits the small cell): pushrod meets the horn at 57 deg
cover_screw_corners = [90];   // one screw in the outboard corner (the only free one); the pod sits over the diamond
                        // sleeve, which locates it
horn_holes    = [7, 9, 11];  // the arm sits servo_bulge lower than with a flush cover
servo_mass    = 4;
servo_bulge   = 3.5;    // the 10 % wing is ~4 mm too thin for the servo stack: streamlined fairing below the skin
servo_box_mass = 1.5;

/* [Fuselage] */
body_sections = [
  [0,  naca5("24112"), 330, -160],     // longer nose than the scaled default: the light battery
  [14, naca5("24112"), 285, -120],     // needs a long arm to balance the motor at the tail
  [27, naca5("24111"), 190, -64]];
body_split    = 8;
body_wall     = 4.0;    // the magnet pockets (seat 2 + pocket 1.2 mm deep) leave 2 lines to the cavity
hatch_x       = [-140, 72];
hatch_split   = -4;
hatch_w       = 21;     // the battery (17 mm) goes in flat
hatch_r       = 6;
hatch_step    = [2, 2.0];   // flange still holds the rib slits' bridge band (1.3 mm)
hatch_magnet  = [4, 1];
hatch_hook    = [16, 1.2, 14];   // 2 lines (body_lw 0.6): a thinner plate breaks up in vase mode
ledge_len     = 6;
cable_d       = 4;
joiner_plate  = 1.5;
joiner_rib    = 2;
joiner_rib_h  = 4;
joiner_rib_y  = 16;
joiner_groove_h = 0.6;
joiner_groove_tip = 0.6;
joiner_groove_off = 5;
joiner_extra_mass = 2;
root_cap_h    = 2;

/* [Tail cone and motor] (ASSUMED: 1306 3100 kV, 5x3 folding prop, 2S) */
cone_len      = 43;
cone_d        = 19;     // 1306 can 17 mm
cone_wall     = 2.0;
motor_bolts   = [12, 12];
motor_bolt_d  = 3.2;    // M2 heat-set inserts
motor_shaft_d = 6;
mount_t       = 3;
mount_sleeve  = 6;
mount_wall    = 1.2;
prop_d        = 127;
motor_mass    = 16;     // motor + folding prop + adapter
motor_kv      = 3100;
prop_pitch    = 3;
battery_cells = 2;
static_thrust = 220;

/* [Fin] */
fin_chord     = [40, 19];
fin_h         = 39;
fin_ribgrid   = 20;
fin_cap       = 2;

/* [Mass & CG] (ASSUMED electronics) */
esc_mass      = 8;    esc_x = 5;      // ahead of the joiner (forward, for the balance)
rx_mass       = 4;    rx_x  = 35;     // on the joiner plate
fc_mass       = 3;    fc_x  = 45;
wiring_mass   = 7;
battery_mass  = 28;     // 2S 450 mAh
battery_len   = 57;
battery_size  = [57, 17, 14];
cg_mark       = 0.4;
