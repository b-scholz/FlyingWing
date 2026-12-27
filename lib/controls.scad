// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Control surfaces: elevon (1, 2 or more parts) and flaperon (one part per root / mid section)
// =====================================================================

ELEVON = function(s) elevon_ring(s);
// (EL_LEW: the elevon's web behind the axis, lib/hingeaxis.scad)

// (ends with the ribs, before the closing outboard end: above the camber band it would cut through)
// (axis_channel runs 3 mm past its end: with -3 its web stops 1 mm inside the band, which ends at rib_z1 + 2)
// (ribs_hinge: the ribs run on into the convex nose up to EL_RIB0 behind its local front - closer, a rib slit runs along the
//  steep nose skin and the strip between them breaks off; the LE web behind the axis stays)
EL_RIB0 = bridge_h + 2*line_width + SL_D;     // (+ SL_D: an inset neck at a part's start moves the nose back by that much)
function el_rib_x(z) = el_nose_x(min(max(z, 0), S)) + EL_RIB0;
function el_channel() = concat(axis_channel(EL_S0, EL_S1 - elevon_cap - 3, hx_ext(function(s) el_r(s), EL_S0, EL_S1) + 1, hinge_gap/2 + EL_LEW),
                               ribs_hinge ? [undef, function(z) el_rib_x(z)] : []);
function fp_channel() = concat(axis_channel(FP_S0, FP_S1 - elevon_cap - 3, hx_ext(function(s) el_r(s), FP_S0, FP_S1) + 1, hinge_gap/2 + EL_LEW),
                               ribs_hinge ? [undef, function(z) el_rib_x(z)] : []);

// Elevon (separate vase part, printed standing on its inboard end): rib grid, LE web,
// hinge slots, horn pad; ribs end before the closing outboard end.
// Two or more parts (EL_J, lib/hingeaxis.scad): elevon (inboard, C sleeve on top), with elevon_root on 4 sections elevon2,
// elevon3 ... (inset bottom end, C sleeve on top), and elevon_tip (inset bottom end, closing outboard end), rigidly joined
// by the flush sleeve joints at EL_JS. The horn pad is in the part (or parts) it lies in.
// (servo_place = "fuselage": the torque rod tube on the axis in the inboard end, open through the bottom layers)
// (flaperon: the torque rod drives the flaperon, the wing servo the elevon)
module elevon_part(j) let(a = EL_J[j], b = EL_J[j + 1], first = j == 0, last = j == EL_N - 1) difference() {
  ribbed(ELEVON, a, b, concat([el_channel()], first && FS_RD && !flaperon ? [fs_tube_channel()] : [],
                              EL_PIN && !first ? [el_pin_channel(1, a)] : [], EL_PIN && !last ? [el_pin_channel(0, b)] : []),
         pad = horn_pad && WS && (first ? EL_N == 2 || HP_S0 < b : HP_S1 > a + SL_H + 2 && HP_S0 < b), slots = "elevon", nose = false,
         sleeve = !last, neck = !first, jt = EL_JOINT, hzone = first && FS_HO,
         rib_z1 = last ? b - elevon_cap - 1 : undef, cap = last ? elevon_cap : 0);
  if (first && !flaperon) fs_tube_opening();
  if (first) horn_slot();                        // (fservo_drive = "horn": the cut servo horn's slot)
  if (EL_PIN && !first) el_pin_opening(a);
}
// Joint pins (elevon_pin): a steel pin on the hinge axis across each joint sj, glued elevon_pin[1] into a printed
// tube in each part. Inboard part: the tube from sj - L up through its top end (the pin goes in from there);
// outboard part (printed standing on its joint end): the tube from its bottom end to sj + L, opened through the
// bottom layers like the torque rod tube.
EL_PIN = EL_TWO && elevon_pin[0] > 0;
EL_PIN_Z = !EL_PIN ? [] : [for (sj = EL_JS) [sj - elevon_pin[1], sj + elevon_pin[1]]];
function el_pin_channel(k, sj) = k == 0 ? channel(2, elevon_pin[0], sj - elevon_pin[1], sj + SL_H)
                                        : channel(2, elevon_pin[0], sj, sj + elevon_pin[1], sj + elevon_pin[1]);
module el_pin_opening(sj)
  intersection() {
    cyl_between(hinge_pt(sj - 5), hinge_pt(sj + 5), elevon_pin[0] + root_open_d, $fn = 24);
    translate([-500, -500, sj - 1]) cube([1000, 1000, 1 + root_open_h]);
  }
// the pins' tube zones (channel ends 3 mm beyond the tube) clear of every hinge slot zone, and room in the elevon nose
EL_PIN_HINGE = !EL_PIN ? true : min([for (z = EL_PIN_Z, i = [0:HS_N - 1]) let(h = hs_span(i)) h[0] > z[1] + 3 || h[3] < z[0] - 3 ? 1 : 0]) == 1;
EL_PIN_ROOM = !EL_PIN ? 99 : min([for (z = EL_PIN_Z, k = [0:8]) let(s = lerp(z[0], z[1], k/8)) el_r(s) - (tube_r(elevon_pin[0]) + tube_slit_w/2 + line_width)]);
// 2 sections: the elevon is one part (it is shorter than the printer height)
module elevon_single_section()
  ribbed(ELEVON, EL_S0, EL_S1, [el_channel()], pad = horn_pad, slots = "elevon", nose = false,
         rib_z1 = EL_S1 - elevon_cap - 1, cap = elevon_cap);
module elevon_section() { if (EL_TWO) { for (j = [0:EL_N - 1]) elevon_part(j); } else elevon_single_section(); }

// Flaperon part j (0 .. FP_N - 1), FP_J[j] .. FP_J[j + 1]: like the elevon parts (vase, rib grid, LE web, hinge slots),
// a C sleeve on top of every part but the last, an inset bottom end on every part but the first; the last closes over
// elevon_cap at the flaperon's outboard end (s2 - flap_end_gap/2). The first carries the torque rod tube (servo_place =
// "fuselage") on the axis in its inboard end.
module flaperon_part(j) if (flaperon) let(a = FP_J[j], b = FP_J[j + 1], last = j == FP_N - 1)
  difference() {
    ribbed(ELEVON, a, b, concat([fp_channel()], FS_RD && j == 0 ? [fs_tube_channel()] : []), slots = "elevon", nose = false,
           sleeve = !last, neck = j > 0, jt = EL_JOINT, cap = last ? elevon_cap : 0, rib_z1 = last ? b - elevon_cap - 1 : undef);
    if (j == 0) fs_tube_opening();
  }
module flaperon_section() if (flaperon) for (j = [0:FP_N - 1]) flaperon_part(j);

