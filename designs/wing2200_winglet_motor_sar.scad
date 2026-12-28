// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Design "wing2200_winglet_motor_sar": 2.2 m search-and-rescue flying wing with a payload drop bay
// =====================================================================
//  Carries a 500 ml water bottle (Ø 66 x 205 mm, ~530 g full) inside the fuselage and drops it through a belly
//  door (drop_bay, lib/dropbay.scad), plus FPV video gear and an ArduPilot flight controller with GPS.
//  Airframe: the wing2500_winglet_motor_flaperon layout shortened to 2.2 m (at 2.5 m and 2.2 kg the printed wing met body-freedom flutter at
//  20 m/s and its glued root limited it to +3.9 g, tools/aeroelastic.py, tools/fem_wing.py), winglets, MH64 / EH2010,
//  without flaperons: elevons on the flap and tip sections, wing servos (flaperon = true or elevon_root = true with
//  servo_place = "fuselage" fit too: the fuselage servos then lie beside the drop bay); a deeper fuselage:
//  its centre sections have a belly pod under the wing's chord plane,
//  so the bottle lies along X under the spar joiner, ahead of the CG as far as the base allows.
//  Drop: the bottle hangs in a strap from a release (servo pin) under the joiner plate; released, it falls onto
//  the door, pushes it open against its magnets (the door swings down about its front pivot plate) and drops
//  out; the airflow swings the door shut. Load it through the open door.
//  Equipment (ArduPilot, e.g. a Matek H743-WING class FC with its power board): FC + Rx on the joiner plate,
//  ESC and VTX at the base, GPS / compass on top of hatch_tail (away from both), FPV camera in the nose.
// =====================================================================
include <wing1860_fin_motor.scad>
include <../airfoils/mh64.scad>
include <../airfoils/mh64_polar.scad>
include <../airfoils/eh2010.scad>
include <../airfoils/eh2010_polar.scad>

/* [Planform] */
span          = 2200;
body_width    = 200;    // bw 100: S = 1000
root_chord    = 250;
root_fillet   = 120;
sweep         = 15;     // a little less than wing2500_winglet_motor_flaperon (16): the shorter wing's CG stays where the battery bay reaches it
ell_fill      = 0.90;
washout       = 10;
airfoils = [
  [0,   airfoil_MH64_slice(),   airfoil_MH64_polar(),   airfoil_MH64_polar()[1]],
  [0.5, airfoil_MH64_slice(),   airfoil_MH64_polar(),   airfoil_MH64_polar()[1]],
  [1,   airfoil_EH2010_slice(), airfoil_EH2010_polar(), airfoil_EH2010_polar()[1]]];

/* [Wing sections] */
wing_sections = 4;
root_len      = 200;
mid_len       = 200;
mid_count     = 2;      // root | mid | mid2 | flap | tip
flap_len      = 200;    // s2 = 600, s3 = 800, tip 200 (+ the winglet sleeve)

/* [Control surfaces] */
flaperon      = false;
elevon_root   = false;
servo_place   = "wing";
hinge_pos     = 74;
hinge_axis_s  = 975;
hinge_stations = [0.0754, 0.3052, 0.3955, 0.6343, 0.882];   // tools/aeroelastic.py: hinge layout from the FEM beam on the VLM elevon loads
horn_pad      = true;
servo_span_pos = 0.46;
// (used with servo_place = "fuselage" only) MG90S on the hinge axes at the root, beside the drop slot
fservo_size   = [22.8, 22.7, 12.2];   // SG90 / MG90S, as wing1000_fin_motor_bodyservo
fservo_shaft  = [5.5, 7];
fservo_arm    = [5, 1.6];
fservo_arm_w  = 7;
fservo_mass   = 13;
fservo_case_aft = false;
flaperon_sections = 2;  // (flaperon = true) root + mid, as wing2500_winglet_motor_flaperon: it is driven at its inboard end only
flaperon_hinge_stations = [0.1244, 0.3122, 0.3985, 0.4695, 0.5838, 0.6574, 0.7589, 0.9340];   // tools/aeroelastic.py: over the whole flap, 4 per part (s = 50 .. 369 mm)

/* [Spars] */
main_spar_d   = 12;     // 12 x 10 carbon tube (the stiffest that fits the airfoil; tools/spar_opt.py: flutter 29 m/s, enough for a dive speed of 24 m/s)
main_spar_gpm = 54;
rear_spar_d   = 3;
rear_spar_gpm = 11;
main_spar_end = 800;    // as far as the 12 mm tube fits the airfoil (to s3, the tip section)
rear_spar_end = 590;    // ends in mid2, short of the flap section's servo bay
rear_spar_root_pos = 58;
rear_spar_end_pos  = 52;
ribgrid       = 56;
nose_box_pos  = 12.5;

/* [Fuselage: a belly pod under the wing's chord plane for the bottle] */
// the NACA section with its lower surface pushed down to -d % between 18 and 80 % chord (smooth cos^2 ramps)
function pod_w(x) = x <= 6 ? 0 : x < 30 ? pow(sin(90*(x - 6)/24), 2) : x <= 82 ? 1 : x < 100 ? pow(cos(90*(x - 82)/18), 2) : 0;
function pod(p, d) = [for (r = p) [r[0], r[1], min(r[2], -d*pod_w(r[0]))]];
body_sections = [
  [0,  pod(naca5("24112"), 17.0), 600, -218],
  [38, pod(naca5("24112"), 15.0), 550, -184],
  [66, pod(naca5("24111"), 5.0), 400, -100]];
body_wall     = 6;
body_split    = 15;     // body_nose X -218 .. 15, body_tail 15 .. 250 (+ ledge)
hatch_x       = [-190, -30];  // battery hatch, clear of the drop slot (they must not overlap in X)
hatch_split   = -110;
hatch_w       = 48;     // the 4S 2600 (43 mm) goes in flat
drop_bay      = true;
drop_x        = [-6, 236];    // drop slot (the base's joint ledge starts at X 240); the door 247 mm, printed on its aft end
drop_w        = 74;
payload       = [530, 132];   // 500 ml bottle (full), centre X: as far aft as the slot allows, neck forward
payload_size  = [205, 66, 55, 30];   // length, diameter, neck (shoulder + cap) length and diameter

/* [Winglets] */
fin           = false;
winglet       = true;
winglet_stub  = 30;
winglet_r     = 60;
winglet_cant  = 40;   // tools/optimize_vlm.py --vars wl_toe,wl_cant (VLM, winglets as lifting surfaces)
winglet_toe   = 1;     // toe-out (deg, nose outboard)
winglet_h     = 110;
winglet_chord = [100, 55];
winglet_sweep = 30;
winglet_t     = 0.08;
winglet_ribgrid = 30;

/* [Motor] */
motor         = true;
cone_len      = 110;    // longer than wing2500_winglet_motor_flaperon (90): the base is deep (belly pod)
cone_d        = 36;
motor_bolts   = [16, 19];
prop_d        = 254;    // 10" folding
motor_mass    = 94;
motor_kv      = 880;
prop_pitch    = 4;
battery_cells = 4;
static_thrust = 1327;

/* [Mass & CG] */
battery_mass  = 290;    // 4S 2600
battery_len   = 130;
battery_size  = [130, 43, 32];
esc_mass      = 20;   esc_x = 262;   // 30 A ESC, at the base next to the motor
rx_mass       = 5;    rx_x  = 120;   // ELRS receiver, on the joiner plate
fc_mass       = 25;   fc_x  = 110;   // ArduPilot FC + power board (Matek H743-WING class), on the joiner plate
extra_items   = [[15, -190],         // FPV camera in the nose
                 [25, 240],          // VTX + antenna in the aft compartment by the ESC (away from the GPS; balances the battery bay)
                 [20, -70],          // GPS / compass on hatch_tail
                 [14, 130]];         // payload release servo + pin, under the joiner plate
battery_pos   = "target";
wiring_mass   = 50;
servo_mass    = 12;
target_sm     = 16.5;   // static margin the battery bay allows: the VLM neutral point (winglets as lifting surfaces) lies further aft than the bay (ended by the drop slot) can follow; the drop moves the CG aft a little (the report gives the margin after it)
np_shift      = 25.0;   // VLM neutral point X 175.4 (winglets as lifting surfaces), lifting line 150.4
motor_shaft_d = 10;   // tools/propulsion.py: 2814-900, 10x4 folding, 4S
motor_bolt_d = 4.0;   // tools/propulsion.py: 2814-900, 10x4 folding, 4S
