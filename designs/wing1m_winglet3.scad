// =====================================================================
//  Design "wing1m_winglet3": wing1m_winglet with 3 mm solid carbon rods for both spars
// =====================================================================
//  One rod size for both spars: a 3 mm rod instead of the 4 mm main and the 2 mm rear rod. The bores,
//  tubes, joiner and fuselage passages follow the rod diameters (spar_clearance as before).
// =====================================================================
include <wing1m_winglet.scad>

wing_sections = 2;      // (repeated: the Makefile reads these from the design file)
elevon_root   = true;
servo_place   = "fuselage";
motor         = false;
fin           = false;
winglet       = true;

/* [Spars] */
main_spar_d   = 3;      // 3 mm solid carbon rod
main_spar_gpm = 11;     // 3 mm solid carbon: pi/4 * 0.3^2 cm2 * 1.55 g/cm3 = 11 g/m
rear_spar_d   = 3;      // 3 mm solid carbon rod
rear_spar_gpm = 11;
rear_spar_end_pos = 42; // (was 48) the rear spar line runs forward toward the tip: the 3 mm rod's 5.2 mm tube needs
                        // 6.6 mm of airfoil depth at its end in the winglet stub (s 467), 6.8 mm there at 42 % (6.1 at 48 %)
hinge_stations = [0.273, 0.388, 0.7057, 0.8047];   // tools/aeroelastic.py: hinge layout from the FEM beam on the VLM elevon loads
winglet_cant  = 20;   // tools/optimize_vlm.py --vars wl_toe,wl_cant (VLM, winglets as lifting surfaces)
winglet_toe   = 2;     // toe-out (deg, nose outboard)
np_shift      = 13.2;   // VLM neutral point X 80.3 (winglets as lifting surfaces), lifting line 67.1
target_sm     = 13.0;   // static margin the battery bay allows: the VLM neutral point (winglets as lifting surfaces) lies further aft than the bay (ended by the fuselage servos ahead of the joiner) can follow
