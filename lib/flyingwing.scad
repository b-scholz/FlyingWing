// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Bernhard Scholz
// =====================================================================
//  VASE-MODE PRANDTL ELLIPTIC FLYING WING LIBRARY
// =====================================================================
//
//  Swept elliptic flying wing with a Prandtl (1933) bell-shaped lift distribution
//  (Gamma ~ (1 - eta^2)^(3/2)) and a blended lifting body, optimised for glide ratio:
//  a pusher motor or a glider tail cone, a small fin, a V-tail, winglets or neither, elevons
//  (optionally flaperons), wing or fuselage servos; or for free flight, without
//  elevons and servos (servo_place = "none"): trimmed by its washout and its CG alone.
//
//  Every airframe part is a closed solid. Thin slits (0.05 mm) cut into the
//  solid make the single vase-mode perimeter fold inward, which produces
//  double-wall ribs, spar webs and servo bays from ONE continuous line.
//
//  Usage: a design file sets every parameter (see designs/wing1860_fin_motor.scad for
//  the full list) and then includes this file LAST:
//
//      include <../lib/flyingwing.scad>
//
//  The library contains no parameter values, only derived geometry. Including
//  it renders print_part(part) and echoes the design report.
//
//  Parts (part = "...", side = "left" | "right" for chiral parts; the list: echo "PARTS", lib/parts.scad):
//    root, mid (mid2, ...), flap, tip   wing sections (vase); 2 sections: root, outer
//    elevon, elevon_tip, flaperon (flaperon2, ...)   control surfaces (vase), slotted flat hinges, hinges (TPU)
//    winglet_root, winglet         winglets (vase)
//    servo_box, servo_cover, servo_horn (wing servos), servo_cradle (fuselage servos; pushrod: servo_mount)
//    body_nose, body_tail, body_end, hatch_nose, hatch_tail, drop_door (drop_bay), release_mount and drop_latch (drop_bay with drop_release), cam_mount (cam_mount), fin, vtail and vtail_mount (v_tail), motor_mount, joiner (left/right), joiner_base
//    assembly, exploded, exploded_flap (servo installation in the flap), report
//
//  Coordinates
//    Aircraft:   X aft (0 = wing root leading edge), Y right, Z up.
//    Wing panel: x = chord (aft), y = thickness (up), z = span from the root
//                face (outboard). As modelled this is the LEFT panel.
//    Body half:  x = X, y = Z, z = |Y| (0 = centre line, bw = wing root face).
//
//  Files (include order = dependency order). Each file uses only names from the files above it
//  (checked by tools/check_deps.py, `make lint`), so the library reads top-down in layers:
//
//    foundation   util          math, loft, bisection, height slabs, idioms (both_sides, ok)
//                 draw          labels, dashed lines, wires for the views
//    wing         layout        panel span, wing sections and joints, tip type, control surface / servo flags
//                 planform      airfoil stations, elliptic planform, Prandtl washout, section geometry, panel frame
//                 hingeaxis     straight hinge axis, hinge face / control-surface nose, elevon and flaperon spans
//                 spars         straight spar axes (panel and aircraft frame)
//                 nosebox       crash-resistant leading-edge star
//                 ribs          rib grid, spar channels and tubes, slits, hat tapers
//                 joints        flush sleeve joints (C sleeve, inset neck)
//                 holes         lightening holes
//                 servo         wing servo: bay, box, cover with arm fairing, elevon horn
//                 hinges        flat-hinge slots, TPU hinges
//                 fservo        fuselage servo drive: servo frame, servo pod and bay, the horn's slot in the control surface
//                 sections      the ribbed vase section; root, mid (mid_count), flap, tip
//                 controls      elevon and flaperon parts
//    fuselage     fuselage      fuselage shape, cavity, keel cut, ledge geometry, rib grid in plan
//                 hatch         access hatch, flush hatches, magnets
//                 body          side-wall bores and caps, body_nose / body_tail
//                 joiners       spar joiner
//                 payload       payload in the drop bay: model and fit
//                 release       payload release: servo, wire, strap mount, the door's latch
//                 tailcone      tail cone (body_end), motor mount, fin
//                 vtail         V-tail: panels and their mount in the fin's pocket
//                 alignrods     alignment rod channels across the fuselage joints
//                 fservo_mount  fuselage servos in the cavity: fits, servo cradles
//                 winglet       winglets (stub, bend, winglet)
//    analysis     estimate      area, MAC, NP, CG, mass, L/D, stability
//    fuselage     bodyribs      rib grid of the fuselage parts (slits from the cavity, smooth skin; clear of everything above)
//    output       assembly      assembly and exploded view
//                 exploded_drive  fuselage servo installation view
//                 exploded_flap   wing servo installation view
//                 parts         wing part table, print placement, print_part()
//                 bom           bill of materials (bought parts) as BOM echo lines
//                 report        design report (echo), one module per subsystem
//  (The print test for the slicer settings is generic and separate: printtest/printtest.scad, lib/printtest.scad.)
//
//  Conventions
//    Names     lower_case          design parameters (the design file) and functions of arguments;
//              UPPER_CASE          derived values (computed once, top level), grouped by a file prefix:
//                                  FS_ / FSV_ fuselage servo, ST_ its cradle,
//                                  SV_ wing servo, HS_ hinge slots, EL_ / FP_ elevon /
//                                  flaperon spans, CN_ / TT_ tail cone / tail tip, WL_ winglet, ...
//              name()              a value computed on demand (report checks, or needing later files at
//                                  call time); name_ac / name_local: geometry in the aircraft / a local frame
//    Frames    see "Coordinates"; right-side fuselage parts are modelled for Y >= 0 and doubled by
//              both_sides(); wing parts are modelled as the LEFT panel, the right one by chiral().
//    Vase      every part is one closed solid; 0.05 mm slits fold the single perimeter into webs; every
//              (print) layer must stay ONE loop: tools/check_parts.py checks it (make report).
//    Checks    report lines end in "-> OK" or a failure word (ok(cond, "TOO THIN")): tools read them.
// =====================================================================

include <util.scad>
include <draw.scad>
include <layout.scad>
include <planform.scad>
include <hingeaxis.scad>
include <spars.scad>
include <nosebox.scad>
include <ribs.scad>
include <joints.scad>
include <holes.scad>
include <servo.scad>
include <hinges.scad>
include <fservo.scad>
include <sections.scad>
include <controls.scad>
include <fuselage.scad>
include <hatch.scad>
include <dropbay.scad>
include <cammount.scad>
include <body.scad>
include <joiners.scad>
include <payload.scad>
include <release.scad>
include <tailcone.scad>
include <vtail.scad>
include <alignrods.scad>
include <fservo_mount.scad>
include <winglet.scad>
include <estimate.scad>
include <bodyribs.scad>
include <assembly.scad>
include <exploded_drive.scad>
include <exploded_flap.scad>
include <parts.scad>
include <bom.scad>
include <report.scad>

echo(str("PARTS ", ALL_PARTS));
report();
print_part(part);
