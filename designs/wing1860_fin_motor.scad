// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Design "wing1860_fin_motor": 1.86 m vase-mode Prandtl flying wing with lifting body
//  (also the parameter base: every other design includes it and overrides values)
// =====================================================================
//
//  All parameters of one airplane; the geometry lives in ../lib. Open this
//  file in OpenSCAD (Customizer) or render a part from the command line:
//
//      openscad -D 'part="flap"' -D 'side="right"' -o flap_right.stl designs/wing1860_fin_motor.scad
//
//  A variant is a new file next to this one that includes it and overrides
//  single values (OpenSCAD uses the last assignment of a top-level variable,
//  so derived library values follow the overrides):
//
//      include <wing1860_fin_motor.scad>
//      body_width = 180;
//      washout    = 9.5;
// =====================================================================

/* [Part] */
part = "assembly"; // [assembly, exploded, exploded_flap, report, wing, root, mid, flap, elevon, elevon_tip, tip, servo_box, servo_cover, servo_horn, hinges, body_nose, body_mid, body_tail, body_end, hatch_nose, hatch_tail, motor_mount, fin, vtail, vtail_mount, joiner]
side = "left";     // [left, right]

/* [Exploded view] */
explode     = 1;    // scale of all explosion gaps
label_rot   = 0;
label_scale = 1;
$labels     = true;
fv_legend   = true;  // exploded_flap: legend column with leader lines

include <../airfoils/mh60.scad>
include <../airfoils/mh60_polar.scad>
include <../airfoils/hs520.scad>
include <../airfoils/hs520_polar.scad>
include <../airfoils/naca5.scad>

/* [Airfoils] */
// Airfoil stations along the wing panel: [u = s/S (0 = root face, 1 = tip), coordinates (rows
// [x%, upper y%, lower y%]), polar (tools/airfoil_polar.py: NeuralFoil, an XFOIL surrogate),
// cm_ac (published value, or polar[1] = NeuralFoil)]. Geometry, polars and cm_ac are blended
// linearly between stations; the lifting body uses the first. At least two stations.
airfoils = [
  [0, airfoil_MH60_slice(), airfoil_MH60_polar(), airfoil_MH60_cm0()],
  [1, airfoil_MH60_slice(), airfoil_MH60_polar(), airfoil_MH60_cm0()]];
cd_rough     = 1.15;   // profile drag factor: printed surface, gaps, interference

/* [Planform (Swept Elliptic + Prandtl Bell Washout)] */
span          = 1860;   // overall span incl. the lifting body
body_width    = 160;    // fuselage span = distance between the wing root faces
root_chord    = 210;    // chord at wing root face (s = 0) without the root fairing
root_fillet   = 100;    // wing-root fairing along the span (mm, inside root_len): the LE and TE start at the
                        // fuselage's planform slopes (body_root_slope, 0) at the root face and blend C2 into the
                        // swept wing; the root LE moves forward by (body_root_slope - LE slope)*root_fillet/3; 0 = none
sweep         = 15;     // straight quarter-chord (main spar) sweep (deg)
ell_fill      = 0.96;   // elliptic chord fill factor before closing tip cap
tip_cap_len   = 28;     // length of the C1-smooth closed elliptic wingtip cap (mm)
washout       = 10.6;   // total tip nose-down Prandtl bell washout (deg), about main spar
// Normalised swept-elliptic Prandtl bell washout shape (sums to 1.0):
// fitted by VLM so Gamma(eta) ~ (1 - eta^2)^(3/2) at optimal glide CL* = 0.44 (<0.2% RMS)
prandtl_twist_k = [0.468, 0.320, 0.212];
// Per-station shaping (tools/optimize_wing.py --chord-stations / --sweep-stations / --twist-stations), each
// [[u = s/S, value], ...], blended C1 between the stations, empty = none:
chord_stations = [];    // chord multiplier on the ellipse, e.g. [[0.5, 1.05], [1, 0.9]]
sweep_stations = [];    // quarter-chord line moved aft (mm) off the straight swept line (root fixed): a crescent planform
twist_stations = [];    // twist added to the Prandtl polynomial (deg, nose-down +)
// Load design instead of the Prandtl polynomial (tools/optimize_wing.py --moves load): the spanwise lift at cl_design as
// [A3/A1, A5/A1, ...] of the sine series (Gamma ~ sin(theta) + A3/A1 sin(3 theta) + ...): [-1/3] = the Prandtl bell,
// [0] = elliptic; the twist follows (lifting line; washout and prandtl_twist_k are then unused). [] = the polynomial.
load_shape = [];
// Sweep load correction: [[eta, deg], ...] the incidence the VLM's load needs on top of the lifting line's (centre and
// tip effects of the sweep; tools/sweep_correct.py --apply); [] = none.
sweep_corr = [];
// Loaded shape: the elastic twist (deg, nose-down +) at [[eta, deg], ...] in 1 g flight at cl_design (tools/loaded_shape.py
// --apply): the twist above is the flying shape, the wing is built with twist - elastic_twist. [] = rigid.
elastic_twist = [];
root_thickness_scale = 1.0;  // airfoil thickness multipliers (1 = as defined)
tip_thickness_scale  = 1.0;
te_thickness  = 0.4;    // trailing-edge thickness (mm), at least the nozzle width; the
                        // airfoil is opened linearly along the chord (XFOIL-style TE gap)
wing_z        = -5;     // chord line height (Z) of the wing root

/* [Wing sections] */
wing_sections = 4;      // sections per wing: 4 = root | mid | flap | tip, 3 = root | flap | tip, 2 = root | outer (root_len only: the
                        // outer section is the rest, it holds the servo bay, hinge face and wingtip; one elevon part;
                        // mid_len and flap_len are unused), 1 = the whole panel in one
                        // part (wing; needs elevon_root = true, root_len is unused). Every section must fit the printer height
root_len      = 225;    // inner section (print height = root_len + sleeve = 236 <= 250)
mid_len       = 225;    // mid section   (print height = mid_len  + sleeve = 236 <= 250)
mid_count     = 1;      // (4 sections) number of mid sections of mid_len: parts mid, mid2, mid3, ... (large wings)
flap_len      = 225;    // outboard flap section (print height = flap_len + sleeve = 236)
joint_len     = 10;     // flush sleeve joints: overlap of the lower section's C sleeve (2 fused
                        // lines) over the inset bottom end of the next section (+ 45 deg flare)
joint_gap     = 0.15;   // glue gap between the sleeve and the inset end (30 min epoxy)

/* [Elevon (separate part, slotted flat hinges)] */
hinge_pos     = 72;     // hinge axis in % chord at s2 and at hinge_axis_s (straight in 3D, midway between the skins at the hinges)
hinge_axis_s  = 800;    // outboard axis station in the tip (keeps the axis inside the thin, twisted tip)
hinge_gap     = 1.0;    // radial gap between the flap section's concave hinge face and the elevon's convex
                        // nose, both surfaces of revolution about the hinge axis: constant at every deflection
elevon_throw  = 30;     // max elevon deflection up and down (deg)
elevon_nose_clear = 0.3; // nose radius margin over the farther skin at the axis (mm); the radius also keeps
                        // the elevon skin clear of the face's lips at +-elevon_throw
elevon_root   = false;  // elevon over the whole span: the hinge axis and the elevon start at the root face (the root
                        // section ends in the hinge face too; with 2 wing sections the elevon is two parts, joined at the wing joint, with 4
                        // one part per wing section: elevon, elevon2, ..., elevon_tip)
flap_end_gap  = 1.0;    // free gap at the inboard end of the elevon
elevon_tip_chord = 8;   // the elevon runs into the tip section and ends where its chord is this (mm)
elevon_end_skin = 1.5;  // ... or where the skin over / under the hinge axis gets thinner than this (mm)
elevon_cap    = 4;      // the elevon closes over its last mm (vase print top = outboard end)
elevon_pin    = [2, 25]; // (elevon in 2 or more parts) steel pin on the hinge axis across each elevon joint: [diameter, length into each
                        // part] (mm); aligns the parts on the axis and stiffens the joint; 0 diameter = none
hinge_stations = [0.047, 0.42, 0.75, 0.836];     // flat hinges, fractions of the elevon span (2 per elevon part; the
                        // 2nd just outboard of the rear spar end: the tube would limit its flap-side slot; the 3rd clear of the
                        // elevon_pin tube outboard of the elevon joint at s 675); [] = automatic, two per elevon part clear of the pins
flaperon      = false;  // a second control surface per side: the flaperon from the root face to the flap section (s2),
                        // on the elevon's straight hinge axis (the root and mid sections end in the hinge face; the elevon runs
                        // from s2 into the tip as without it). mid_count + 1 vase parts joined by sleeves at the wing joints
                        // (flaperon, flaperon2, ...). Needs wing_sections = 4 and servo_place = "fuselage": the fuselage servos drive
                        // the flaperons, a wing servo in the flap section's bay each elevon (horn)
flaperon_sections = 0;  // the wing sections from the root that carry the flaperon (1 = root, 2 = root + mid, ...); 0 = the root
                        // and every mid section (up to the elevon). A shorter flaperon twists less: it is driven at its inboard end
flaperon_hinge_stations = [];   // flat hinges of the flaperon, fractions of its span, off the part joints and outboard of the
                        // servo horn's slot; [] = automatic, two per part near its ends
hinge_slot    = [10, 12, 1.0];         // slot width along the hinge, max depth into each part,
                        // thickness (TPU leaf + 0.1 mm glue gap each side); the wing-side depth
                        // is reduced where the rear spar tube is close
hinge_tpu     = [0.8, 0.4, 3.0, 2.0];  // printed TPU hinges (part "hinges"): leaf thickness, flex web
                        // thickness, flex zone width across the axis, glue key hole diameter (mm)
hinge_density = 1.21;   // TPU (g/cm^3)

/* [Rib grid and vase-mode constants] */
ribgrid       = 48;     // diagonal of a diamond grid cell (rib pitch = ribgrid/sqrt2)
slit_w        = 0.05;   // width of the construction slits
line_width    = 0.45;   // slicer extrusion width for the wing
tube_slit_w   = 0.02;   // width of the spar tubes' own slits (the slit round the tube and the two webs from the skins to
                        // it): narrower than the rib slits, so the tube's double walls and webs fuse (LW-PLA)
tube_rib_gap  = line_width + 0.3;   // the ribs stop this far from a spar tube and its webs: the rib's end line and
                        // the tube's outer line then overlap by 0.15 mm (2 x line_width, the old value, only lets them touch).
                        // Below ~line_width + 0.25 a layer splits into islands (make check-vase)
bridge_h      = 0.9;    // camber-line bridge that keeps the perimeter one loop (>= 2*line_width)
rib_stagger   = 0.3;    // staggered rib joints: a rib's web from the upper skin and its web from the lower skin meet at the
                        // camber-line bridge; the bridge moves +-rib_stagger x half the local profile thickness on alternate
                        // layers, so the web ends of one layer lie on the other web of the layer below (overlapping, like
                        // brickwork, instead of a butt joint stacked through every layer). Webs keep >= 2 lines; it fades
                        // out at spar tubes. Same in the fuselage (half its local thickness, inside the cavity). 0: off
keel_stagger  = 1.0;    // staggered keel cut (the fuselage's top centre-line butt joint): the slit moves +-keel_stagger in Y on
                        // alternate layers, so every layer's joint is bridged by the layers above and below. 0: straight
ribs_hinge    = true;   // the ribs run up to the hinge: in the sections ending in the hinge face to a bridge ahead of the
                        // local face (not only to the false-spar web ahead of its largest extent), in the elevon on into its
                        // nose to bridge_h + 2 lines behind its front (the LE web behind the axis stays). false: rib-free
                        // strips along the axis
layer_height  = 0.2;    // slicer layer height (the stagger steps between the layers' slice planes; make check-vase step)
first_layer_height = 0.2;   // slicer first layer height
rib_taper_angle = 40;   // overhang angle for hat taper where ribs/spars start (deg from vertical, <= 45)

/* [Lightening holes in the ribs] */
holes         = true;
hole_len      = 0.7;    // hole length / rib segment length (between grid nodes)
hole_height   = 0.8;    // hole height / local airfoil thickness (capped by hole_rim)
hole_min_t    = 8;      // no holes where the airfoil is thinner (mm)
hole_rim      = 3*line_width; // web left between a hole and each skin (mm): caps hole_height where the wing is thin
hole_shrink   = 0.5;    // where a full-length hole does not fit (spar tube, hinge zone, nose box, a part's end), a shorter
                        // one down to this fraction of hole_len; 1: full-length holes only
                        // (hole_len 0.7 / hole_height 0.8 / hole_shrink 0.5 / hole_rim 3 lines: tools/fem_holes.py, `make holes`:
                        // the lightest layout that keeps every load <= 0.8 of its allowable in all the example designs)
servo_cable   = true;   // cable corridor: holes in every rib within ribgrid/2 of the
                        // servo chord line (root + mid + flap) and inboard bay walls

/* [Spars] */
spar_style    = "tube";     // [tube, sparhole]
// "sparhole": rib-free region between the given % chord interval that follows
//   the airfoil (inset by sparhole_distance) and ends in semicircular caps.
// "tube": round double-wall tube around the straight rod axis + webs to both skins.
sparholes         = [[22, 28], [62, 66]];   // main, rear: intervals in % chord
sparhole_distance = 0.4;    // skin band (mm) in which the slits are kept
main_spar_pos     = 25;     // straight main spar at 25% chord (also twist & sweep axis)
main_spar_root_pos = -1;    // the main rod's % chord at the root face (-1: main_spar_pos): the rod then runs straight to
                        // main_spar_pos at its end; moves the rod (and the joiner, and with it the battery bay's aft end)
                        // without changing the planform or the twist axis
rear_spar_root_pos = 64;    // straight rear spar % chord at root face (s = 0)
rear_spar_end_pos  = 61.18; // straight rear spar % chord at rear_spar_end (same line as 62 % at s = 615)
main_spar_d   = 8;      // carbon tube OD
rear_spar_d   = 4;
spar_clearance= 0.3;    // bore clearance for spar_style = "tube"
root_open_h   = 3;      // spar openings through the root section's bottom layers (root face down), at least as deep as
                        // the slicer's bottom layers so no drilling is needed (also the elevon pin tubes)
root_open_d   = 0;      // opening diameter relative to the rod (0 = rod d): leaves a ring of
                        // bore clearance/2 + line_width (0.6 mm) under the vase bore wall
main_spar_end = 715;    // span from root face where the main tube ends (40 mm into tip)
rear_spar_end = 585;    // must end inside the flap section, its tube wall >= 1 mm from the concave hinge face (which
                        // reaches up to 6.3 mm ahead of the axis); the tip has no rear channel

/* [Nose box (crash-resistant leading edge)] */
nose_box      = true;   // small leading-edge box with a star of crushable spokes
ribs_nose     = true;   // the diagonal ribs run on through the nose box to the leading edge (each stops a bridge short
                        // of the aft wall and of the forward spoke; needs nose_spokes = 3): the box's skin panels are held
                        // on diamonds, which raises their buckling stress and the crash energy (tools/fem_wing.py, Crash).
                        // false: the ribs stop at the aft wall
nose_box_pos  = 12;     // % chord of the aft wall (the star hub sits on the camber line there);
                        // 12 % keeps the LE spoke short enough to crush progressively (L/t <= ~28)
nose_spokes   = 3;      // spokes fanned evenly from straight up over the nose to straight
                        // down (the up/down pair forms the aft wall), >= 3

/* [Servo placement] */
servo_place   = "wing";   // [wing, fuselage, none] wing: a servo in each wing's bay with a horn on the elevon; fuselage: the servos
                          // lie in the fuselage with their shafts on the hinge axis and turn the elevons (or flaperons) directly
                          // (needs elevon_root or flaperon): the stock horn, cut to the surface's root profile, is glued into a
                          // slot in its inboard end; each servo sits in a bay of a local pod of the fuselage (lib/fservo.scad)
                          // none: free flying without remote control - no control surfaces, hinges, servos, receiver; the washout and
                          // the CG trim the wing (report: "free flight"), without a motor the battery is a trim ballast
// the fuselage servo ([] / 0: the same as servo_size, servo_shaft ... below; designs with wing servos too can give their own)
fservo_size   = [];       // (fuselage) case length, height to the case top, thickness
fservo_shaft  = [];       // (fuselage) shaft off the case's centre, the horn's plate above the case top
fservo_arm    = [];       // (fuselage) cut horn: arm length from the shaft, plate thickness
fservo_arm_w  = 0;        // (fuselage) the horn's hub diameter
fservo_mass   = 0;        // (fuselage) servo mass, g
fservo_case_aft = true;   // (fuselage) the case lies aft of the shaft (the shaft is servo_shaft[0] off its centre); false: ahead of it
servo_dome    = [11.8, 4];  // (fuselage) the servo's gear dome round the shaft: diameter, height above the case top
fservo_pod_fair = [2.5, 2]; // (fuselage) servo pod fairings ahead (and inboard) / behind, x the pod's half height (behind >= 1:
                         // 45 deg in the nose-up print)
fservo_pod_in = 0;       // (fuselage) mm the pod reaches further inboard: a wide fuselage has a waist between cavity and pod (0: by the width)
fservo_tabs   = [32.2, 2.5, 4.3, 27.7];  // (fuselage) the servo's mounting tabs (SG90, ASSUMED: measure yours): overall length, thickness, case top to
                        // the tabs' top face, spacing of their screw holes
fservo_tab_screw = [1.5, 8];  // (fuselage) the servo's own self-tapping screws into servo_cradle's posts: pilot hole, depth
servo_cradle_screw = [1.6, 2.3, 2.5];   // (fuselage) servo_cradle (lib/fservo_mount.scad), screwed to the cavity
                          // floor with an M2 self-tapping screw: pilot d of the floor socket, clearance d in the ears, ear thickness

/* [Servo bay (flap section)] */
servo_bay       = "open";   // [open, cutout] open: diamond pocket modelled, open at the bottom;
                        // cutout: hollow cell, cut the lower skin along a groove after printing
cut_guide_inset = 0.6;  // (cutout) groove distance from the cell's rib lines (the cover overlaps it)
cut_guide_depth = 1.0;  // (cutout) groove depth into the lower skin
servo_chord_pos = 44.5; // % chord of the bay centre (midway between main and rear spars)
servo_span_pos  = 0.28; // fraction of flap section length (inboard where airfoil is thickest)
servo_size      = [23.5, 16.6, 8];   // slim wing servo (KST X08 class), lying on the cover: length
                        // (across the shaft axis) x case height (along the shaft axis) x thickness
servo_shaft     = [6, 3.0];  // output shaft: offset from the case centre along the length
                        // (aft = +), protrusion beyond the case face
servo_arm       = [10, 2.2]; // arm hole radius, arm thickness (arm swings across the shaft axis)
servo_arm_w     = 5;    // arm width at the hub (sizes the arm slot in the cover and the fit checks)
servo_throw     = 35;   // max arm deflection either side (deg), sizes the arm fairing
servo_clear     = 0.3;  // case clearance inside the servo box (total per dimension)
arm_clear       = 0.6;  // clearance on each side of the servo arm in the cover slot / fairing
servo_diag      = true; // diamond sleeve + tray filling the bay, cover screwed to the tray;
                        // false: shaft parallel to the hinge, rectangular sleeve with corner stops
servo_yaw       = 14;   // (diag) shaft axis turned this far off the hinge line (deg): the pushrod meets
                        // the horn at 90 - servo_yaw deg; below ~12 the servo does not fit the bay
                        // (its case is tilted 7 deg against the vertical bay walls; 35.5 = along the walls)
cover_screw     = [1.6, 2.4, 5.0, 3.8];  // (diag) 2 x M2 x 8 countersunk self-tapping screws: pilot hole
                        // in the tray posts, clearance hole in the plug, post diameter, head diameter (90 deg)
cover_screw_corners = [180, 0];  // (diag) diamond corners of the 2 screw posts (planform: 0 = aft, 90 = outboard,
                        // 180 = fore; the servo lead leaves through the inboard corner, 270)
plug_t          = 1.4;  // (diag) minimum thickness of the flush cover plug (countersunk M2 head ~0.7 mm)
servo_box_gap   = 0.15; // (diag) gap between the diamond sleeve and the bay walls
servo_tray_t    = 0.8;  // (diag) tray plate thickness above the servo
servo_wall      = 0.8;  // servo box wall (2 lines), normal print in PLA
cover_t         = 0.8;  // (lid, servo_diag = false) minimum cover thickness outside the skin
cover_ov        = 2.0;  // (lid) cover overlap beyond the opening (rests on the lower skin)
horn_holes      = [6, 9, 12];  // elevon horn pushrod holes below the elevon lower surface
horn_pad        = true; // print the elevon solid under the horn base (direct load path into the elevon)
servo_ceiling   = 0.9;  // (open) remaining upper skin over the pocket (2 lines)
servo_inset     = 0.9;  // (open) wall between the cell's rib slits and the pocket (2 lines)
servo_bulge     = 0;    // (diag) servo fairing: the servo stack sits this far (mm) outside the lower skin, the cover
                        // becomes a streamlined pod with a flat bottom plug_t below it (for wings too thin for the
                        // servo; 0 = flush plug)
servo_bulge_fair = [4, 6];  // (bulge) fairing length fore / aft of the pod per mm of bulge (planform, along X)

/* [Fuselage (NACA 5-digit sections, two upright vase parts around an electronics cavity)] */
// Sections from the centre line out: [Y, profile (rows [x %, upper %, lower %], e.g. naca5("24112")
// = cl_i 0.3, camber at 20 %, reflexed mean line, 12 % thick), chord, X of the LE]. The wing root
// (Y = body_width/2: root airfoil, root_chord, LE at X = 0) is the last section; LE, TE and the
// profiles blend by monotone cubics. Every section is cut at the motor firewall plane X = root TE:
// the long centre sections end in a blunt base (motor mount), the outer ones in their sharp TE.
body_sections = [
  [0,  naca5("24112"), 515, -205],     // nose long enough for the battery to balance the motor at 10 % static margin;
  [25, naca5("24112"), 458, -163],     // body_nose is 220 mm tall (fits a 220 mm printer)
  [50, naca5("24111"), 314,  -84]];
nose_ext      = 0;      // the nose this much longer (mm): the centre sections' LE, the hatch front and the camera move forward,
                        // so the battery can sit further forward (a tail-heavy design); body_nose's print height grows as much
body_nose_slope = 1.4;  // planform LE slope dX/dY at the nose (>= 1: body_nose prints upright, nose up)
body_root_slope = 1.0;  // planform LE slope where the fuselage meets the wing root LE (>= 1)
body_lw       = 0.6;    // fuselage extrusion width
body_split    = 15;     // X of the joint body_nose | body_tail (ahead of the main spar channel)
body_mid_len  = 0;      // > 0: a third fuselage section body_mid of this length between body_nose and body_tail (body_split - body_mid_len ..
                        // body_split), for a nose (nose_ext) that would be taller than the printer in one part; 0: none
body_wall     = 6;      // constant fuselage wall (ribbed) between the outer skin and the electronics cavity: the
                        // cavity is every section eroded by it (top, floor, sides), open at the base for the motor mount
hatch_x       = [-185, 135];  // access hatch: slot through the top wall from here (narrowed to the cavity at the
                        // nose) back to X 135 (ahead of the fuselage base): battery bay, joiner, flight computer, Rx
hatch_split   = -8;     // seam between the two flush hatches (hatch_nose | hatch_tail; one would be taller than the bed)
hatch_w       = 38;     // slot width: the 3S 2200 (34 mm) goes in flat and slides aft under the closed top
hatch_r       = 10;     // corner radius (plan) of the slot's aft end in body_tail
hatch_step    = [3, 2.4];   // stepped slot: seat width beside the slot (per side), seat depth = hatch flange thickness
                        // (normal to the skin). The hatches are as thick as the wall (body_wall, flush, vase, ribbed),
                        // their flange rests on the seat, so they cannot fall in
hatch_clear   = 0.2;    // hatch clearance in the slot (per side) and of the hook plate under the cavity ceiling
hatch_magnet  = [6, 1]; // disc magnets (diameter, thickness): pockets in the seat and in the flange underside, in 45 deg
                        // ears of the seat; 2 pairs at hatch_nose's aft end (glue in, mind polarity)
hatch_screw   = [1.6, 2.4, 4.0, 4.0];   // hatch_tail is screwed (rarely opened), 4 M2 countersunk self-tapping screws in the
                        // ears at its ends: pilot hole of the socket in the seat, clearance hole, countersink diameter, the
                        // socket's grip below the seat (a boss into the cavity where the wall is thinner). The hatch has
                        // printed hole markers (countersink + blind hole, drill the last ~0.9 mm), the sockets reinforcing
                        // ring slits round the pilot (fused double walls)
hatch_hook    = [30, 1.2, 24];  // hook plate under hatch_nose's front (length, thickness, max width): it tucks under the
                        // top wall beside the narrowing slot front; fit hatch_nose first, slid forward into place
drop_bay      = false;  // payload drop bay: a stepped slot through the floor closed by a flush vase door (drop_door) that hooks
                        // in at its front (pivot) and is held by magnets at its square aft end; the payload hangs from a release
                        // (servo pin through a strap), falls onto the door when released and pushes it open (lib/dropbay.scad).
                        // The top hatch must not overlap the slot in X (each would cut the vase layers in two)
drop_x        = [30, 250];  // slot from (45 deg point, narrowed to the cavity) .. to (square aft end)
drop_w        = 74;     // slot width
drop_step     = [3, 2.4];   // seat beside the slot (per side), seat depth = door flange thickness
drop_clear    = 0.25;   // door clearance in the slot, of the pivot plate over the floor and at the square aft end
drop_hook     = [24, 1.2, 40];  // pivot plate on the door's front (length, thickness, max width): rests on the floor beside the
                        // slot's narrowing front; fit the door slid drop_hook[0]/2 aft, push it forward, swing the aft end up
drop_magnet_dx = 30;    // second magnet pair this far ahead of the aft pair (hatch_magnet discs, pockets in seat and flange)
payload       = [0, 0]; // payload [g, X of its centre] in the drop bay (in the AUW; the report gives the CG after the drop)
payload_size  = [205, 66];  // its length (along X) and diameter: a 500 ml PET bottle
drop_release  = true;   // (drop bay with a payload) one servo unlocks the door and lets the payload go (lib/release.scad): release_mount
                        // under the joiner, a wire through the strap's ring and the door's drop_latch; false: your own release
release_servo = [22.8, 22.7, 12.2, 5.5, 7, 9];  // SG90 (ASSUMED: measure yours): case length, height to the case top, thickness, shaft off
                        // the case's centre, the horn's plate above the case top, mass g (its mounting tabs: fservo_tabs)
release_arm   = [14, 45];  // its horn: radius of the hole used, travel each way (deg)
release_wire  = 1.5;    // spring-steel wire (piano wire) from the horn through the ring and the latch
release_torque = 0.15;  // Nm the servo gives (SG90 at 4.8 V, ASSUMED)
release_load  = 9;      // g the hanging payload is checked for
cam_mount     = false;  // FPV camera mount on hatch_nose (lib/cammount.scad): two printed halves holding the camera by its side screws
cam_size      = [19, 20];   // camera case width (= height) and depth: 19 = micro, 14 = nano
cam_x         = -135;   // X of the case front
cam_tilt      = 20;     // drawn uptilt (deg); the camera pivots on its side screws
cam_hole      = [9, 2.2];   // side screws: behind the case front, hole diameter (M2)
cam_clear     = 0.3;    // case to cheek, per side
cam_wall      = 1.6;    // cheek thickness
cam_floor     = 1.2;    // base over the skin's highest point
cam_mass      = 6;      // camera with lead
fc_size       = [0, 0, 0];  // flight controller footprint (length, width, height) for the report's fit check at fc_x (0: none)
ledge_len     = 10;     // joint ledge: body_tail's tub wall continued into body_nose's cavity
align_rod     = [1.0, 15];   // alignment pins (rods) across both fuselage joints (lib/alignrods.scad): pin diameter (to 3), depth of its hole in each
                        // part (to 30; less where the wall gets too thin, at the tail cone at most 20); two per joint, left and right, in the side walls. [0, 0]: none
align_clear   = 0.15;   // the hole's diameter: pin + align_clear (0 .. 0.5; more for a printer that prints small holes tight)
ledge_clear   = 0.15;
ledge_hat_h   = 4;      // body_end's ledge (into body_tail's cavity) is hat-shaped: vertical side walls where the cavity is
                        // this high, instead of following the cavity into its sharp V-tips (a printed ledge would bind there);
                        // body_tail's cavity gets matching flat sides over the ledge (ledge_clear glue gap all round)   // gap between the ledge and body_nose's cavity wall
screw_pilot   = 1.6;    // M2 x 12 self-tapping screws through body_nose's top and floor walls into the ledge (4)
cable_d       = 7;      // servo lead channel from the wing root face to the cavity
body_ribs     = true;   // the wing's diagonal rib grid inside the fuselage wall (vase slits)
joiner_plate  = 2;      // spar joiner (three PLA parts, built inside the cavity through the hatch: left and right halves meeting
                        // on the centre line + joiner_base screwed and glued under them): top plate tying the main and rear V sleeves
joiner_rib    = 3;      // its three longitudinal ribs under the plate: width, depth, outer ones at +-joiner_rib_y
joiner_rib_h  = 6;
joiner_rib_y  = 30;
joiner_groove_h = 1.0;  // locating V-grooves in body_tail's cavity (all round) + matching ridges on the joiner: depth, flat width
joiner_groove_tip = 1.0; // (45 deg flanks, so they print without support); 0 = none
joiner_groove_off = 8;  // groove X: this far ahead of the main / rear rod at the root face (outside the bores)
joiner_base_t = 4;      // joiner_base: a plate on the cavity floor (its underside follows the floor, flat top) under the two halves,
                        // at least this thick (the screws' grip), hatch_w - 2 wide so it goes in flat through the hatch. With a
                        // drop bay (the slot lies under the joiner) or a floor more than 20 mm below the sleeves (a belly pod) a flat
                        // plate of this thickness hanging under the sleeves
joiner_screw  = [1.6, 2.3, 7];   // M2 self-tapping screws, 2 per half through a boss into joiner_base: pilot hole,
                        // clearance hole, boss diameter
joiner_pad    = 25;     // where the base cannot sit on the floor (drop bay, deep pod): the sleeves' outer ends stand on the cavity's floor over this length
joiner_gap    = 0.2;    // glue gap between the joiner parts (halves at the centre line, halves on the base)
root_cap      = true;   // spar and servo-lead channels are modelled as bores through the side wall, closed at the root
                        // face by a cap of root_cap_t (2 fused lines) that protrudes root_cap_h beyond the flat face: the
                        // vase topology allows no open holes. Cut every cap off flush with a knife before gluing the wing
root_cap_h    = 3;      // protrusion of the caps beyond the root face
root_cap_t    = 1.0;    // cap wall and fused plate: 2 lines of body_lw that overlap by 0.2 mm (at exactly 2 x body_lw = 1.2
                        // the two perimeters only touch and part when the cap is cut off)
root_flange   = 2.5;    // fused flange round the spar and servo dome holes: behind the root face a pocket round the bore
                        // (open to it) leaves root_cap_t of wall, so the face line and the inner line fuse into one 2-line
                        // plate this far beyond the bore (less where the skins are closer) - the caps cut off cleanly
root_flange_len = 3;    // the pocket's length behind that plate (along |Y|)

/* [Tail cone (body_end) and motor] */
motor          = true;  // false: glider - no motor, mount or prop; the tail cone closes in a pointed tail tip
tail_tip_len   = 40;    // (motor = false) length of the tail tip beyond the cone's round end (parabolic closure, before blunting)
tail_tip_d     = 18;    // (motor = false) the tip is blunted to a flat end of this diameter: body_end's print base (it prints
                        // standing on it, joint face up); large enough to stand on and to bond to the bed
tail_vent_d    = 4;     // (motor = false) the tail cone's cavity runs on to the flat end as a vent of this diameter: body_end prints
                        // standing on that end, and a cavity closed above it would start in mid-air (its wall over nothing)
tail_tip_round = 12;    // (motor = false) radius of the arc joining the parabola to the flat end: tangent to the parabola, 45 deg
                        // at the base edge (a smooth corner that still prints without overhangs beyond 45 deg)
cone_len       = 80;    // tail cone (vase, ribbed like the fuselage) from the blunt base (X = root TE) to the motor
cone_d         = 29;    // its round aft end on the thrust line (2212 can 28 mm): the motor mount is glued on here
cone_wall      = 3;     // wall at the aft end (blends from body_wall at the base), room for the mount's plug + wires
motor_bolts    = [16, 19];   // hole spacing (two crossed pairs, turned 45 deg), 2212 class
motor_bolt_d   = 4.0;   // M3 heat-set inserts in the firewall plate
motor_shaft_d  = 10;
mount_t        = 5;     // firewall disc thickness (PETG; holds the inserts)
mount_sleeve   = 10;    // plug length into the cone's end cavity (glued)
mount_wall     = 1.6;
mount_clear    = 0.15;
prop_d         = 203;   // 8" folding pusher, assembly + clearance check

/* [Fin] */
fin            = true;  // vertical fin (part "fin", vase like a wing section): Dutch-roll damping for ~1 % L/D;
                        // TE at the cone's end, its root tab glued into a slot through the cone's top wall
fin_chord      = [75, 35];  // root / tip chord
fin_h          = 72;    // height above the root pocket's top edge (exposed area ~40 cm2)
fin_sweep      = 29;    // LE sweep (deg): atan((root - tip chord)/h) keeps the TE straight, ~37 mm ahead of the prop
fin_t          = 0.08;  // NACA 00xx thickness / chord
fin_ribgrid    = 30;    // diagonal rib grid of the fin (cell diagonal, like ribgrid)
fin_cap        = 3;     // the tip closes over its last mm (vase print top)
fin_clear      = 0.12;  // glue gap of the root tab in the fuselage's pocket (per side)
fin_groove_d   = 12;    // greatest depth of the pocket the fin's root is glued into, below the skin (less where the cavity is too low
                        // for it): the fin can lean by 2 fin_clear/depth and turn by 2 fin_clear/length
fin_groove_min = 3;     // least depth of the pocket along its flat floor: where the skin falls away steeply the pocket goes deeper than fin_groove_d for it

/* [V-tail] (lib/vtail.scad) */
v_tail         = false; // two fixed panels on the tail end in place of the fin (fin = false): they hold the nose up and add stability in pitch and
                        // yaw, so the wing needs less reflex and washout. vase part "vtail" (twice) in the printed "vtail_mount". A longer
                        // cone_len gives them more leverage
vt_chord       = [0.056*span, 0.036*span];  // root / tip chord of a panel (mm)
vt_h           = 0.088*span;   // a panel's length beyond its socket
vt_sweep       = 13;    // LE sweep (deg): atan((root - tip chord)/vt_h) keeps the TE straight
vt_t           = 0.08;  // NACA 00xx thickness / chord
vt_dihedral    = 40;    // the panels' angle over the horizontal (deg): flatter works more in pitch, steeper more in yaw
vt_inc         = -4;    // incidence against the fuselage axis (deg), negative: nose down, the tail pushes down
vt_socket      = 8;     // depth of the mount's sockets

/* [Winglets] (lib/winglet.scad) */
winglet        = false; // winglets instead of (or with) the fin: the wing ends in a sleeve joint at the tip station; a
                        // stub continues the wing (the spar rods run on into it), then a C1 bend of radius winglet_r
                        // turns the section up into the winglet while it blends from the wing airfoil to NACA 00xx.
                        // Two vase parts per side, each overhanging at most half the bend: winglet_root (stub + first
                        // half of the bend, printed on its root face) and winglet (second half + the winglet, printed
                        // on its flat tip), joined by a flush sleeve joint in a short straight between the two arcs
winglet_stub   = 20;    // straight continuation of the wing beyond the tip joint (the rods end in it)
winglet_r      = 30;    // bend radius (reference line of the sections)
winglet_cant   = 6;     // outward cant from vertical (deg): the bend turns 90 - winglet_cant
winglet_h      = 45;    // straight winglet length beyond the bend
winglet_chord  = [45, 24];  // chord at the end of the bend / at the tip
winglet_sweep  = 30;    // LE sweep of the straight winglet (deg)
winglet_te_dx  = 0;     // X of the winglet's root TE relative to the stub end's TE
winglet_toe    = 0;     // toe-out (deg, nose outboard)
winglet_t      = 0.08;  // NACA 00xx thickness / chord of the winglet
winglet_ribgrid = 20;   // diagonal rib grid of the straight winglet

/* [Mass & CG estimate] */
rho_wing      = 0.65;   // g/cm3 printed density (LW-PLA foamed ~0.6, PLA 1.24)
rho_body      = 0.65;
main_spar_gpm = 34;     // g/m, 8x6 carbon tube
rear_spar_gpm = 15;     // g/m, 4x2 carbon tube
motor_mass    = 65;     // motor + folding prop + adapter
// powered performance (report only: top speed, climb rate). ASSUMED typical 2212 / 8x6 / 3S values:
// set them to your motor, prop and battery. Thrust model T(V) = static_thrust * (1 - V/V_pitch),
// V_pitch = 0.85 kv * 3.6 V * cells * pitch (loaded rpm x pitch)
motor_kv      = 1000;   // rpm/V
prop_pitch    = 6;      // in (prop diameter: prop_d)
battery_cells = 3;
static_thrust = 800;    // g, static thrust of motor + prop on battery_cells
esc_mass      = 30;   esc_x = 175;    // in the cavity's aft compartment (behind the joiner, next to the motor)
rx_mass       = 10;   rx_x  = 150;    // aft compartment, behind the joiner
fc_mass       = 12;   fc_x  = 155;    // flight computer (stabilisation), aft compartment
                        // (this layout puts the VLM's 10 % SM at the aft end of the battery bay)
servo_mass    = 9;
servo_box_mass = 5;     // per side: servo box, cover, horn, pushrod, screws
joiner_extra_mass = 6;  // glue of the joiner and the 4 M2 ledge screws
wiring_mass   = 25;
battery_mass  = 185;    // 3S 2200
battery_len   = 107;
battery_size  = [107, 34, 24];  // 3S 2200: length x width x height (lies chordwise in the cavity, body_nose)
cl_design     = 0.44;   // optimal glide lift coefficient for Prandtl bell distribution
dihedral      = 0;      // outer-wing dihedral (deg) for the stability estimate only (the geometry has none)
tail_ballast  = [0, 0]; // ballast [g, X mm] where the battery cannot reach the target CG (e.g. lead in the tail cone)
extra_items   = [];     // further equipment [[g, X], ...] on the centre line (video gear, GPS, a payload release servo ...)
battery_pos   = "auto";  // [auto, target, front, aft] or an X (mm): battery centre as built ("auto": as near the zero-trim
                        // position as the bay allows; "target": as near the target_sm position)
np_shift      = 10.4;   // (mm) the target CG (target_sm, CG mark, battery) is placed from the lifting-line neutral point
                        // moved this far aft: set it to the VLM neutral point minus the lifting line's (tools/vlm_wing.py)
np_flex       = 0;      // (mm) and further by the flexible wing's NP shift at the cruise speed (tools/loaded_shape.py
                        // --apply): the static margin is then that of the loaded wing
trim_shift    = 0;      // (mm) only free flight (servo_place = "none"): the CG at which the wing flies by itself lies that far aft (+) of the lifting
                        // line's: winglets, which the lifting line does not have (web page: set from the vortex lattice)
target_sm     = 10;     // static margin (% MAC) to fly at: the report gives the CG, battery position and
                        // elevon trim for it (the zero-trim CG follows from the bell and cm_ac)
cg_mark       = 0.5;    // CG marker at the target_sm CG on the fuselage's underside: a short V-groove this deep on each side, beside
                        // the wing root, with the letters CG next to it, raised 0.6 mm (0 = none)
bed           = [256, 256, 250];   // Bambu Lab X1C: 256 x 256 bed, 250 mm printable height

/* [Build and analysis] */
// Everything of a design lives in its file: the tools read these options from it, so make, the local server
// (tools/server.py) and the browser designer run the same analyses. Options given on the command line (or by the
// server) are added after them (the last value of an option wins).
optimize_args     = "";  // tools/optimize_wing.py options (make optimize), e.g. "--moves afgen,load --sms 10 --bay design"
optimize_vlm_args = "";  // tools/optimize_vlm.py options (make optimize-vlm)
propulsion_args   = "";  // tools/propulsion.py options (make propulsion), e.g. "--cells 3 --tw 0.6"
build_notes       = [];  // extra steps for the build instructions (build.md), e.g. ["Paint the hatch before gluing the magnets."]

/* [Resolution] */
N  = 70;   // points per airfoil surface
NW = 8;    // points per half of the hinge face / elevon nose arc
$fn = 40;

// ---------------------------------------------------------------------
//  Geometry (must stay the last statement)
// ---------------------------------------------------------------------
include <../lib/flyingwing.scad>
