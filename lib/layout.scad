// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Section layout: panel span, wing sections and joints, tip type, control surfaces and servos
// =====================================================================

eps  = 0.01;
bw   = body_width/2;
S    = span/2 - bw;                    // panel span (root face -> tip)
// Section layout (wing_sections): 1 = the whole panel in one part (part wing: root face, servo bay, hinge face, closed tip;
// the control surface runs from the root face: elevon_root); 3 = root | flap | tip (as 4, without mid sections); 4 = root | mid | flap | tip (joints at s1, s2, s3); 2 = root | outer
// (one joint at s1 = s2, the hinge-face joint; the outer section carries the servo bay, the hinge
// face and the closed wingtip, and the elevon is one part). s3 is the end of the flap section (S for 2).
assert(len([for (n = [1:4]) if (n == wing_sections) 1]) == 1, "wing_sections must be 1, 2, 3 or 4");
one_sec = wing_sections == 1;
two_sec = wing_sections <= 2;                    // the outermost section carries servo bay, hinge face and wingtip (1: from the root, s2 = 0)
MIDN = wing_sections == 4 ? mid_count : 0;       // mid sections
// (4 sections: mid_count mid sections of mid_len each between the root and the flap section: parts mid, mid2, mid3, ...)
assert(wing_sections == 4 ? mid_count >= 1 : mid_count == 1, "mid_count must be >= 1 (and 1 unless wing_sections = 4)");
// free flight (servo_place = "none", no remote control): no elevons, hinges, servos, servo leads; every wing section keeps its plain
// trailing edge (the EL_ / HS_ values are still computed - the hinge axis is a line of the planform - but no part uses them)
FREE = servo_place == "none";
// the tail end's pocket takes the fin's root or the V-tail mount's tab (lib/tailcone.scad, lib/vtail.scad): its section [root, tip chord], thickness
FIN_ON = fin || v_tail;
FN_C = v_tail ? [vt_chord[0], vt_chord[0]] : fin_chord;
FN_T = v_tail ? vt_t : fin_t;
assert(!FREE || !flaperon, "servo_place = \"none\" (free flight) has no control surfaces: flaperon = false");
assert(!FREE || !drop_bay, "servo_place = \"none\" (free flight): a drop bay needs a servo and a remote control, drop_bay = false");
assert(!one_sec || elevon_root || FREE, "wing_sections = 1 needs elevon_root = true (a control surface along the whole panel)");
// the elevon in two or more parts (elevon | ... | elevon_tip, sleeve joints: EL_J, lib/hingeaxis.scad): 4 sections, or elevon_root
EL_TWO = !FREE && (!two_sec || (elevon_root && !one_sec));
s1   = one_sec ? 0 : root_len;
s2   = two_sec ? s1 : s1 + MIDN*mid_len;
s3   = two_sec ? S : s2 + flap_len;
function mid_s(k) = s1 + k*mid_len;                 // inboard end of mid section k (k = mid_count: s2)
function mid_name(k) = k == 0 ? "mid" : str("mid", k + 1);
// every wing joint plane, root to tip (s1, the mid joints, s2, s3; 2 sections: s2 = s1)
WJ = one_sec ? [] : two_sec ? [s2] : concat([for (k = [0:MIDN]) mid_s(k)], [s3]);
tip_len = S - s3;
tail_x  = root_chord;                // motor firewall plane = fuselage base = wing root TE (xte(0); the base
                                     // wing's root LE is X = 0, the fairing moves the root LE forward)
assert(root_fillet <= root_len - 20, "root_fillet must end inside the root section");
assert(two_sec ? S - s2 > tip_cap_len + 20 : tip_len > tip_cap_len + 20, "root_len + mid_len + flap_len too long for the half span");
// winglet = true: the wing does not close at the tip; it ends in a sleeve joint at S, the planform, twist and
// thickness continue smoothly beyond S into the winglet's straight stub (lib/winglet.scad), and the spar rods
// run on through the joint into the stub
TCAP = winglet ? 0 : tip_cap_len;                // closing tip cap (none with winglets)
TIP_RIB  = winglet ? S + winglet_stub : S - 20.5;   // rib slits and webs end here (closed tip: 2 mm inside the band)
TIP_BAND = winglet ? S + winglet_stub + 2 : S - 18.5;   // camber-line band end (closed tip: the closing knife edge)
assert(winglet ? rear_spar_end < S + winglet_stub - 1 : rear_spar_end < s3, "rear_spar_end must lie inside the flap section (winglet: inside the winglet stub)");
assert(!two_sec || (rear_spar_end > s2 && main_spar_end > s2), "with 2 wing sections both spars must end inside the outer section");
assert(winglet ? main_spar_end < S + winglet_stub - 1 : main_spar_end < S - tip_cap_len, "main_spar_end must end before the wingtip closing cap (winglet: inside the winglet stub)");
assert(bridge_h >= 2*line_width - 0.01, "bridge_h must be >= 2*line_width");

// Control surfaces and servos (lib/hingeaxis.scad): flaperon = a second control surface on the elevon's axis
// from the root face to the flap section; the hinge face (and axis) then start at the root face, as with elevon_root
assert(!flaperon || (!two_sec && !elevon_root), "flaperon needs wing_sections = 3 or 4 and elevon_root = false");
HF_ROOT = !FREE && (elevon_root || flaperon);               // the hinge face (and axis) start at the root face
FS = servo_place == "fuselage";                  // fuselage servos (on the hinge axis at the root)
// the fuselage servo: fservo_* where given ([] / 0: the same servo as servo_*, designs without wing servos)
FSV_SIZE  = len(fservo_size) ? fservo_size : servo_size;                    // [length, height to the case top, thickness]
FSV_SHAFT = len(fservo_shaft) ? fservo_shaft : servo_shaft;                 // [shaft off the case's centre, the horn's plate above the case top]
FSV_ARM   = len(fservo_arm) ? fservo_arm : servo_arm;                       // cut horn [arm length from the shaft, plate thickness]
FSV_HUB   = fservo_arm_w > 0 ? fservo_arm_w : servo_arm_w;                  // hub diameter
FSV_MASS  = fservo_mass > 0 ? fservo_mass : servo_mass;                     // g
// wing servos (a servo in the flap section's bay, horn on the elevon): servo_place = "wing", or the elevons of a
// flaperon wing (its flaperons are driven from the fuselage)
WS = !FREE && (!FS || flaperon);
// flaperon_sections: the wing sections from the root that carry the flaperon (root = 1, + each mid); 0 = the root and
// every mid section. The sections between the flaperon and the flap section then keep their plain TE (a shorter
// flaperon twists less under its hinge moment: it is driven at its inboard end only)
FP_NS = !flaperon ? 0 : flaperon_sections == 0 ? MIDN + 1 : flaperon_sections;
assert(!flaperon || (FP_NS >= 1 && FP_NS <= MIDN + 1), "flaperon_sections must be 0 .. the number of mid sections + 1");
FP_ALL = flaperon && FP_NS == MIDN + 1;     // the flaperon runs up to the elevon (s2)
FP_SE  = !flaperon ? 0 : FP_NS == 1 ? s1 : mid_s(FP_NS - 1);   // outboard end of the flaperon's sections
