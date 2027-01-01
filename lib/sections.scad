// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  Wing sections: the generic ribbed vase section, channels and holes per section, root | mid ... | flap | tip
// =====================================================================

// Generic ribbed vase section between panel stations s0..s1_ (multi-station loft
// follows the curved elliptic planform, Prandtl twist, and optional closed tip cap).
module ribbed(rf, s0, s1_, channels = [], origin = [0, 0], cell = undef,
              sleeve = false, neck = false, jt = undef, hl = [],
              hinged = false, rib_z1 = undef, steps = 16,
              pad = false, slots = undef, nose = true, cap = 0, hzone = false) {
  // rib slits and nose spokes end 2 mm before the camber-line band does (S - 18.5, the tip closes over its last
  // 18 mm): beyond it a slit would cut the thin section through
  zr1  = min(is_undef(rib_z1) ? s1_ : rib_z1, TIP_RIB);   // (2 mm inside the band, which ends at TIP_BAND)
  // Dense stations near the closed tip cap when s1_ == S
  ss = (abs(s1_ - S) < 0.1 && TCAP > 0)
    ? concat([for (i = [0:steps-1]) lerp(s0, S - TCAP, i/steps)],
             [for (i = [0:12]) lerp(S - TCAP, S, i/12)])
    : cap > 0 ? concat([for (i = [0:steps-1]) lerp(s0, s1_ - cap, i/steps)], [for (i = [0:8]) lerp(s1_ - cap, s1_, i/8)])
              : [for (i = [0:steps]) lerp(s0, s1_, i/steps)];
  xmin = min([for (s = ss) xle(s)]) - 5;
  xmax = max([for (s = ss) xte(s)]) + 5;
  bs   = [for (i = [0:steps]) lerp(s0 - 2, min(TIP_BAND, zr1 + 2), i/steps)];
  difference() {
    union() {
      loft([for (s = ss) ring3d(rf(s), s)]);
      if (sleeve) sleeve_band(s1_, jt);
    }
    below(s1_, sleeve) difference() {
      slits3d(xmin, xmax, s0, zr1, origin, channels, nose && nose_box);
      stg_band(s0, bs[0], bs[len(bs) - 1], channels, nose && RIBS_NOSE);
      for (H = hl) hole_shape(H);
      if (pad) horn_pad_zone();             // no rib slits where the horn pad is printed solid
      if (!is_undef(slots)) hinge_slot_zones(slots);   // ... nor around the hinge slots
      if (hzone) horn_slot(2*line_width + 0.3);   // ... nor around the horn slot (fuselage servos)
      if (!is_undef(cell)) servo_web_stop(cell);  // ... nor through the roof over the servo pocket's rear corner
    }
    if (pad) horn_pad_slits(sa = neck ? s0 + SL_H + 1 : -1e9, sb = sleeve ? s1_ : 1e9);   // within the part: not in its sleeve / neck
    if (!is_undef(slots)) hinge_slot_cuts(slots);
    if (nose && nose_box) below(s1_, sleeve) nose_star(s0, zr1, bed = s0);
    if (!is_undef(cell)) servo_pocket(cell, s0, s1_);
    if (neck) neck_cut(s0, jt);
  }
}

// ---------------------------------------------------------------------
//  Wing parts (panel frame, left wing)
// ---------------------------------------------------------------------
FOIL   = function(s) foil_ring(s);
WINGF  = FREE ? FOIL : function(s) wing_ring(s);       // flap section, closed by the hinge face (free flight: the plain airfoil)

// Flap section and tip: no ribs in the concave hinge face's lips (back to 1 mm behind the axis)
// nor within one web pitch ahead of the face, plus a web there (with the face it forms a false
// spar). The zone follows the straight hinge axis (FACE_EXT, lib/hingeaxis.scad: largest face extent ahead of it).
function axis_channel(s0, s1_, a, b) =                  // rib-free from a ahead of to b behind the axis
  // (its webs end 2 mm before the camber-line band, which ends at S - 18.5, see ribbed)
  let(za = s0 - 3, zb = min(s1_ + 3, TIP_RIB), o = (b - a)/2) [hinge_x_mm(za) + o, hinge_x_mm(zb) + o, za, zb, (a + b)/2, "webs"];
// (ribs_hinge: the ribs run on past the web to a bridge ahead of the local face, which is shallower than FACE_EXT outboard)
function face_channel(s0, s1_) = concat(axis_channel(s0, s1_, FACE_EXT + 2*line_width + slit_w, 1),
  ribs_hinge ? [function(z) face_x(min(max(z, 0), S)) - slit_w/2 - bridge_h] : []);
// (elevon_root / flaperon: the root section also ends in the hinge face; flaperon: the mid sections too)
CH_ROOT = concat([spar_channel(0, 0,  s1), spar_channel(1, 0,  s1)], sec_face(0) ? [face_channel(HS2, s1)] : []);
function ch_mid(k) = let(a = mid_s(k), b = mid_s(k + 1))
  concat([spar_channel(0, a, b), spar_channel(1, a, b)], sec_face(k + 1) ? [face_channel(a, b)] : []);
CH_MID  = MIDN < 1 ? [] : ch_mid(0);
// 2 sections: the "flap" section is the whole outer section (s2 .. S) with the closed wingtip
FL_END  = two_sec ? S - TCAP : s3;                // end of the flap section's ribs
FACE_S1 = max(EL_S1 - 2, S - TCAP - 3);        // (the hinge face runs on beyond a short elevon: no rib across its lips up to where the ribs end)
CH_FLAP = two_sec ? [spar_channel(0, s2, FL_END, main_spar_end), spar_channel(1, s2, FL_END, rear_spar_end), each FREE ? [] : [face_channel(s2, FACE_S1)]]
                  : [spar_channel(0, s2, s3), spar_channel(1, s2, s3, rear_spar_end), each FREE ? [] : [face_channel(s2, s3)]];
CH_TIP  = two_sec ? [] : [spar_channel(0, s3, S - TCAP, main_spar_end), each FREE ? [] : [face_channel(s3, FACE_S1)]];

HOLES_ROOT = one_sec ? [] : hole_list(0,  s1, [0, 0], CH_ROOT, undef, sec_face(0), cable = !FREE);
HOLES_MIDS = [for (k = [0:1:MIDN - 1]) hole_list(mid_s(k), mid_s(k + 1), [0, 0], ch_mid(k), undef, sec_face(k + 1), cable = !FREE)];
HOLES_MID  = [for (H = HOLES_MIDS) each H];          // all mid sections
// the servo bay (wing servos only: servo_place = "wing", or the elevons of a flaperon wing)
SV_CELL = WS && servo_bay == "open" ? servo_cell() : undef;
HOLES_FLAP = hole_list(s2, FL_END, servo_cell() - [ribgrid/2, 0], CH_FLAP,
                       SV_CELL, !FREE,
                       cable = !FREE);
HOLES_TIP  = two_sec ? [] : hole_list(s3, S - TCAP, [0, 0], CH_TIP, undef, !FREE);

WSLOT = FREE ? undef : "wing";                 // hinge slots in the hinge-face sections
module root_section() if (!one_sec) difference() {
  ribbed(sec_face(0) ? WINGF : FOIL, 0, s1, CH_ROOT, sleeve = true, hl = HOLES_ROOT, slots = sec_face(0) ? "wing" : undef);
  root_spar_openings();
}
// Openings through the bottom layers of the closed root face so the spars slide in without
// drilling: along the swept spar axes (same elliptic section as the bore), rod diameter + root_open_d.
module root_spar_openings() if (spar_style == "tube")
  for (i = [0, 1]) let(d = [main_spar_d, rear_spar_d][i] + root_open_d)
    intersection() {   // flat-bounded: the swept cylinder's own end caps would be tilted by +-r tan(sweep)
      cyl_between(spar_axis_pt(i, -10), spar_axis_pt(i, 10), d, $fn = 64);
      translate([-500, -500, -1]) cube([1000, 1000, 1 + root_open_h]);
    }

// mid section k (0 .. mid_count - 1); flaperon: ends in the hinge face like the root section
module mid_section(k = 0) if (k < MIDN)
  ribbed(sec_face(k + 1) ? WINGF : FOIL, mid_s(k), mid_s(k + 1), ch_mid(k), sleeve = true, neck = true, hl = HOLES_MIDS[k],
         slots = sec_face(k + 1) ? "wing" : undef);
module mid_sections() for (k = [0:1:MIDN - 1]) mid_section(k);

// (2 sections: the outer section, s2 .. S, with the closed wingtip; no sleeve on top. 1 section: the whole panel, its bottom end
// the root face: no neck, the spars' openings as in the root section, more stations for the root fairing)
module flap_section()
  difference() {
    ribbed(WINGF, s2, s3, CH_FLAP,
           origin = servo_cell() - [ribgrid/2, 0],
           cell = SV_CELL,
           sleeve = !two_sec || winglet, neck = !one_sec, hl = HOLES_FLAP, slots = WSLOT, steps = one_sec ? 32 : 16,
           rib_z1 = two_sec ? S - TCAP : undef);
    if (WS && servo_bay == "cutout") servo_cut_guide(servo_cell());
    if (one_sec) root_spar_openings();
  }

// Outer elliptic wingtip: ends in the hinge face like the flap section (the elevon runs on
// into it) until the hinge axis leaves through the TE; ribs end before the closing cap
// (S - tip_cap_len) so the final 28 mm seals C1-smoothly into a closed vase-mode wingtip.
module tip_section() if (!two_sec)
  ribbed(WINGF, s3, S, CH_TIP, neck = true, hl = HOLES_TIP, rib_z1 = S - TCAP, slots = WSLOT, sleeve = winglet);
