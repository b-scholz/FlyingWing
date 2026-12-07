// =====================================================================
//  Design "wing1m_glider": the 1 m wing (wing1m_fs) as a glider - no motor
// =====================================================================
//  wing1m_fs without the motor, prop, ESC and motor mount: the tail cone runs on past its
//  round end into a closed tail tip (part of body_end, a parabolic closure tangent to the cone,
//  blunted to a 14 mm flat end with a smooth 45-deg arc: body_end prints standing on it). Hand launch, bungee or slope. The battery only feeds the
//  receiver and the two SG90 servos (2S + BEC); it and the electronics sit as far aft as the
//  balance needs, now that no motor weighs down the tail.
// =====================================================================
include <wing1m_fs.scad>

wing_sections = 2;      // (repeated: the Makefile reads these from the design file)
elevon_root   = true;
servo_place   = "fuselage";

/* [Tail] */
motor         = false;  // glider: no motor, mount or prop
tail_tip_len  = 45;     // tail tip beyond the cone's 19 mm round end (parabolic closure, half angle ~23 deg)
tail_tip_d    = 14;     // blunted to a 14 mm flat end: the print base of body_end (prints standing on it, 60 mm tall)
tail_tip_round = 8;     // arc from the parabola into the flat end, 45 deg at its edge

/* [Mass & CG] (ASSUMED electronics) */
motor_mass    = 0;
static_thrust = 0;
esc_mass      = 3;    esc_x = 95;     // BEC (5 V for the receiver and the SG90s), aft compartment
battery_mass  = 19;     // 2S 300 mAh
battery_len   = 54;
battery_size  = [54, 17, 12];
// the battery reaches only ~13 % (VLM) at the aft end of its bay; 8.5 g of lead in the tail cone's cavity (pushed in
// from its open front end before the cone is glued on) brings the CG to the 10 % mark
tail_ballast  = [8.5, 175];
hinge_stations = [0.2286, 0.3877, 0.706, 0.8047];   // tools/aeroelastic.py: hinge layout from the FEM beam on the VLM elevon loads
