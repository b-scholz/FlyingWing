// Optimised wing (tools/optimize_wing.py, adverse-yaw limit -0.025): airfoil per section boundary,
// sweep, washout and its spanwise shape, dihedral and static margin. Everything else is the default
// design. cm_ac of every station is the NeuralFoil value (polar[1]), the basis of the optimisation.
// Estimate only so far: the STLs in stl/ are the default design.
include <wing1_8_default.scad>
include <../airfoils/mh64.scad>
include <../airfoils/mh64_polar.scad>
include <../airfoils/mh45.scad>
include <../airfoils/mh45_polar.scad>
include <../airfoils/eh2010.scad>
include <../airfoils/eh2010_polar.scad>

// stations at the root face, the three joints and the tip
airfoils = [
  [0,        airfoil_MH64_slice(),   airfoil_MH64_polar(),   airfoil_MH64_polar()[1]],
  [225/850,  airfoil_MH64_slice(),   airfoil_MH64_polar(),   airfoil_MH64_polar()[1]],
  [450/850,  airfoil_MH45_slice(),   airfoil_MH45_polar(),   airfoil_MH45_polar()[1]],
  [675/850,  airfoil_EH2010_slice(), airfoil_EH2010_polar(), airfoil_EH2010_polar()[1]],
  [1,        airfoil_HS520_slice(),  airfoil_HS520_polar(),  airfoil_HS520_polar()[1]]];
sweep           = 16;
washout         = 13;     // VLM with the elevon polars at the reachable CG: least trim drag (lifting line: 7)
prandtl_twist_k = [0.2, 0.16, 0.64];
dihedral        = 0;      // VLM modes (tools/vlm_wing.py): 1 deg left the Dutch roll almost undamped at speed (zeta 0.009); the sweep alone keeps the spiral stable in the glide
target_sm       = 12;     // the battery bay (centre <= X -51.5, ESC in the pod) reaches ~12 %, not the optimiser's 8 %
