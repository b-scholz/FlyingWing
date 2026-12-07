# Vase-mode Prandtl flying wing

A parametric, 3D-printable flying wing: a swept elliptic wing with Prandtl's bell lift distribution, blended into a lifting fuselage, with a pusher motor or as a glider, a small fin or winglets. The aircraft is an OpenSCAD library (`lib/`) driven by design files (`designs/`); scripts analyse every design aerodynamically, check every printed part and write a report per design.

## Concept

* **Tailless, wingletless.** Pitch stability comes from sweep and washout; the washout follows Prandtl's (1933) bell distribution, so the outer wing runs in upwash and the elevons yaw proverse. Two elevons act as elevator and ailerons. (Winglets are an option, `winglet = true`: see `wing1m_winglet`; so are flaperons, `flaperon = true`: an inboard control surface on the elevon's hinge axis that works as camber / reflex flap and aileron: see `wing2_5m`.)
* **Blended lifting fuselage.** NACA 5-digit sections blend into the wing root; a root fairing makes the fuselage–wing junction smooth (C1 outline and thickness). An electronics cavity with a flush, stepped access hatch carries battery, flight controller, receiver and ESC; a tail cone carries the pusher motor and a small fin.
* **Printed in vase (spiral) mode.** Every wing and fuselage part prints as one continuous perimeter line per layer. The internal structure (diagonal rib grid, spar tubes, crash nose box, solid zones around hinges and horns) is cut into the solid model as 0.05 mm slits, which the slicer turns into fused double walls.
* **Simple structure.** Two straight carbon spars run through all sections and a PLA joiner (two halves and a base, glued and screwed together inside the fuselage through the hatch); the sections (2, 4, or more for large wings: `mid_count`) join with flush sleeve joints; printed TPU flat hinges carry the elevons; a servo box with a flush cover sits in the flap section.
* **Analysis built in.** A lifting-line estimate in OpenSCAD (polars from NeuralFoil), a vortex-lattice analysis (AeroSandbox) with elevon polars, flight envelope and dynamic modes, and slice-based printability checks.

## Designs

| design | | report | printable parts |
|---|---|---|---|
| `wing1_8_default` ([designs/wing1_8_default.scad](designs/wing1_8_default.scad)) | the 1.86 m reference design; also the parameter base every design includes | [report](output/wing1_8_default/report/README.md) | [output/wing1_8_default/stl](output/wing1_8_default/stl/) |
| `wing1_8_optimized` ([designs/wing1_8_optimized.scad](designs/wing1_8_optimized.scad)) | `wing1_8_default` with per-section airfoils, sweep and washout from `tools/optimize_wing.py` | [report](output/wing1_8_optimized/report/README.md) | [output/wing1_8_optimized/stl](output/wing1_8_optimized/stl/) |
| `wing1m` ([designs/wing1m.scad](designs/wing1m.scad)) | 1 m span, target 250 g: the default scaled ~0.54, two wing sections per side (`wing_sections = 2`, X1C-printable), 4/2 mm spars, coarse rib grid, micro servos, 1306 motor, 2S 450 | [report](output/wing1m/report/README.md) | [output/wing1m/stl](output/wing1m/stl/) |
| `wing1m_fs` ([designs/wing1m_fs.scad](designs/wing1m_fs.scad)) | `wing1m` with elevons over the whole span (`elevon_root`, 4 hinges per side) and two SG90 servos in the fuselage (`servo_place = "fuselage"`, `fservo_drive = "pushrod"`): upright ahead of the spar joiner, pushrods to cranks on 2 mm torque rods on the hinge axes; 14 % thick fuselage centre sections; no servo bay, cover or horn in the wing; airfoils (MH62 / MH60 / MH62) and washout (10 deg) from `tools/optimize_vlm.py`, balanced to 10 % static margin on the VLM neutral point (`np_shift`, `battery_pos`) | [report](output/wing1m_fs/report/README.md) | [output/wing1m_fs/stl](output/wing1m_fs/stl/) |
| `wing1m_glider` ([designs/wing1m_glider.scad](designs/wing1m_glider.scad)) | `wing1m_fs` as a glider (`motor = false`): no motor, mount or prop; the tail cone closes in a pointed tail tip; 2S 300 mAh + BEC for the receiver and the servos; 8.5 g of lead in the tail cone for the 10 % margin | [report](output/wing1m_glider/report/README.md) | [output/wing1m_glider/stl](output/wing1m_glider/stl/) |
| `wing1m_winglet` ([designs/wing1m_winglet.scad](designs/wing1m_winglet.scad)) | `wing1m_glider` with **winglets** instead of the fin (`winglet = true`, `fin = false`): the wing ends in a sleeve joint at the tip; a stub carries both spar rods 12 mm past the joint, a 25 mm-radius bend (60°, cant 30°) blends the section C1-smoothly from the wing airfoil into a 20 mm NACA 0008 winglet; two vase parts per side (`winglet_root`, `winglet`), each overhanging ≤ 30°. Larger tip for the rods (`ell_fill` 0.85, MH80 at the tip); no ballast | [report](output/wing1m_winglet/report/README.md) | [output/wing1m_winglet/stl](output/wing1m_winglet/stl/) |
| `wing2_5m` ([designs/wing2_5m.scad](designs/wing2_5m.scad)) | **2.5 m** span (AR 11.3, ~1.6 kg) with **winglets**, pusher motor (4S), **flaperons and elevons**: five vase sections per side (`mid_count = 2`), 10 × 8 mm main / 3 mm rear carbon spar; flaperons on the root and first mid section (`flaperon = true`, `flaperon_sections = 2`, torque rods from fuselage servos), elevons on the flap and tip sections (wing servos); airfoils MH64 / MH64 / EH2010, sweep 16°, washout 9°, dihedral 0°. Replaces a 3 m version whose printed wing fluttered (body freedom) below the dive speed | [report](output/wing2_5m/report/README.md) | [output/wing2_5m/stl](output/wing2_5m/stl/) |
| `wing1m_fpv` ([designs/wing1m_fpv.scad](designs/wing1m_fpv.scad)) | **FPV**: `wing1m_winglet3` with a pusher motor, an **FPV camera mount** on the hatch (`cam_mount = true`, part `cam_mount`: two halves, the camera pivots on its side screws), room for a **SpeedyBee F405 WING MINI** (37 × 26 × 14 mm, checked by the report: `fc_size`) and a **2S Li-ion 18650 pack** (3500 mAh, ~100 g) for long flights; wing servos instead of the fuselage servos (their place is the battery's), sweep 8° so the heavy pack balances ahead of the joiner, a 15 % fuselage and a 42 mm hatch | [report](output/wing1m_fpv/report/README.md) | [output/wing1m_fpv/stl](output/wing1m_fpv/stl/) |
| `sar2_2m` ([designs/sar2_2m.scad](designs/sar2_2m.scad)) | **search and rescue**, **2.2 m**: the wing2_5m layout shortened (winglets, elevons, no flaperons, sweep 13°, washout 11°) with a **payload drop bay**: a 500 ml water bottle (Ø 66 × 205 mm, 530 g) lies along X in a belly pod under the spar joiner, hangs from a release servo and drops through a flush belly door (`drop_bay = true`, part `drop_door`: hooks in at its front, magnets at its aft end, pushed open by the falling bottle, closed again by the airflow); ArduPilot flight controller, GPS, FPV camera + VTX as mass items (`extra_items`); 4S, ~2.2 kg; the drop moves the CG aft by under 1 % of the MAC | [report](output/sar2_2m/report/README.md) | [output/sar2_2m/stl](output/sar2_2m/stl/) |

Each design has **one annotated report** (`output/<design>/report/README.md`): renders and exploded views, key figures, configuration, weights and balance, performance (stall, minimum sink, best L/D, top speed, climb; polars), spanwise loading, stability and dynamic modes, part checks and all parameters, every section with a short aerodynamic explanation of its data.

## Building

Requirements: OpenSCAD (a recent build with the Manifold backend), Python 3 and GNU make. The Python packages (`requirements.txt`) are installed into `.venv` on first use.

```sh
make -j8                                  # default DESIGN (wing1_8_default): STLs, report, checks
make -j8 reports                          # the same for every design in designs/
make -j8 DESIGN=designs/wing1_8_optimized.scad    # one design
make help                                 # all targets
```

Everything a design produces goes to `output/<design>/`: `stl/` (all printable parts and the OpenSCAD `report.txt`) and `report/` (the report and its diagrams and data). Only what changed is rebuilt; `make` fails if a part fails a check.

| target | output |
|---|---|
| `make report` / `make reports` | the report of `DESIGN` / of every design |
| `make stl` | all printable parts and `report.txt` |
| `make diagrams` | lifting-line diagrams and `data.json` (≈ 15 s) |
| `make vlm` | vortex-lattice analysis (≈ 1 min) |
| `make fem` | structural analysis (`tools/fem_wing.py`, PyNite FEM): spars and shell, spar layout study, elevon hinges, impacts on the leading edge, tips and nose, load limits and V-n diagram → `fem.md` (≈ 6 min) |
| `make aeroelastic` | aeroelastics and hinge placement (`tools/aeroelastic.py`): p-k flutter of the wing with its elevons and the rigid body (body-freedom flutter, short period), divergence, elevon effectiveness and roll reversal, sensitivity to servo slop and elevon balance; the hinge stations searched with the FEM elevon beam on the VLM elevon loads and checked by the engine (`AE_ARGS=--apply` writes them into the design) → `aeroelastic.md` (≈ 4 min) |
| `make propulsion` | motor, propeller and battery selection for powered designs (`tools/propulsion.py`): BEMT folding-prop model, three-constant motor model (`tools/data/motors.csv`, typical class values: add your motors), battery and ESC, the trimmed polar at the resulting mass and CG; requirements (T/W for hand launch, climb, top speed below V_D, currents, prop clearance), the longest-endurance setup that meets them (`PROP_ARGS=--apply` writes it into the design) → `propulsion.md` (≈ 10 s) |
| `make flight` | flight checks (`tools/flight_checks.py`): trim, static margin and span loading on the flexible wing (tuck), servo torque from the VLM hinge moments, the CG envelope (forward: elevon at the stall with roll reserve; aft: static margin, flexible NP at V_D, short-period damping) with the battery positions, stall progression straight and in a 45° turn, adverse yaw against aileron differential, the circling polar of gliders → `flight.md` (≈ 2 min) |
| `make fc` | flight-controller parameters (`tools/fc_params.py`): an INAV CLI script, an ArduPilot Plane `.param` file and a PX4 `param set` script with `fc.md` explaining each value: stall / cruise / maximum speeds, level pitch trim and elevon reflex at cruise, bank, pitch and rate limits, feed-forward starting values (INAV, PX4), loiter radius, TECS and hand-launch settings, ArduPilot's soaring polar; the rate PIDs are left to each firmware's autotune |
| `make service` | service loads (`tools/service_loads.py`): Campbell diagram of the airframe's modes and the motor on its tail cone against the prop's orders, belly landing (sink rate the wing takes), hand launch, motor mount (torque, gyroscopic, landing), heat (flutter and load factors of a sun-warmed wing) → `service.md` (≈ 1 min) |
| `make spars` | spar sizing for flutter (`tools/spar_opt.py`): the lightest main / rear rods and end stations that pass strength and keep flutter, divergence and roll reversal above 1.2 × V_D, checked by the engine (`SPAR_ARGS=--apply` writes them) → `spars.md` (≈ 1 h; not part of `make report`) |
| `make printtest` / `make printtest-eval` | print-test pieces and procedure → `printtest/`; evaluation of the measurements → `printtest/results.md` |
| `make renders` | OpenSCAD renders: assembly, exploded view, exploded flap section (≈ 2.5 min each, parallel with `-j`) |
| `make check` | geometry and vase-mode checks of the STLs; fails if a part fails |
| `make check-geometry` | every STL closed, consistently oriented, on the bed and within the build volume; the fit checks of `report.txt` |
| `make check-vase` | every vase part sliced at each layer (`LAYER` = 0.2 mm): one island per layer after shrinking by half the line width |
| `make venv` | the Python environment (or pass `PY=/path/to/python`) |
| `make clean` / `clean-reports` / `clean-stl` / `distclean` | remove the design's report / all reports / the STLs / also `.venv` |

Top speed and climb rate need motor data (`motor_kv`, `prop_pitch`, `battery_cells`, `static_thrust`); the defaults in `designs/wing1_8_default.scad` are assumed values.

A single part by hand: `openscad -D 'part="flap"' -D 'side="right"' -o flap_right.stl designs/wing1_8_default.scad`.

### In the browser (no installation)

`make web` builds `web/dist/flyingwing.html`: one self-contained HTML file that opens from disk. Start from a design, edit
its parameters, watch the aircraft in 3D with the key figures and design checks, run the lifting-line optimiser, and download
the design as a `.scad` file and the STLs (OpenSCAD compiled to WebAssembly renders them in the browser). The library's
OpenSCAD code is compiled to JavaScript for this, so reports and parts match desktop OpenSCAD (`make web-test`).
Details: [web/README.md](web/README.md).

## Repository

```
designs/               design files: every parameter of an aircraft (variants include wing1_8_default.scad, the parameter base, and override values)
lib/flyingwing.scad    library entry: includes the files below in dependency order, renders print_part(part), echoes the report;
                       its header lists the layers and the coding conventions
lib/util.scad          math, loft, bisection, height slabs; idioms both_sides(), ok()
lib/draw.scad          labels, dashed lines, wires for the views
lib/layout.scad        panel span, wing sections and joints (mid_count), tip type, control-surface / servo flags
lib/planform.scad      airfoil stations, elliptic planform, root fairing, Prandtl washout, airfoil sections, surface helpers, panel frame
lib/hingeaxis.scad     straight hinge axis, hinge face and control-surface nose, elevon and flaperon spans
lib/spars.scad         straight spar axes
lib/nosebox.scad       crash-resistant leading-edge star
lib/ribs.scad          rib grid, spar channels and tubes, slits, hat tapers
lib/joints.scad        flush sleeve joints
lib/holes.scad         lightening holes
lib/servo.scad         wing servo: bay, servo box, flush cover with arm fairing, elevon horn
lib/hinges.scad        hinge slots in the concave hinge face and the control surfaces' convex nose, TPU hinges
lib/fservo.scad        fuselage servo drive: servo frame, torque rod, tube in the control surface (needs no fuselage)
lib/sections.scad      the ribbed vase section; root, mid (mid, mid2, ...), flap / outer, tip
lib/controls.scad      elevon and flaperon parts
lib/fuselage.scad      fuselage shape, electronics cavity, keel cut, ledge geometry
lib/hatch.scad         access hatch, flush hatches, magnets
lib/body.scad          wall rib grid, side-wall bores and caps, torque rod bushing seat, servo slot, body_nose / body_tail
lib/tailcone.scad      tail cone (body_end), motor mount, fin
lib/joiners.scad       spar joiner (halves + base)
lib/fservo_mount.scad  fuselage servos in the cavity: heights, fits, servo mounts, bushing, report
lib/winglet.scad       winglets
lib/estimate.scad      area, MAC, lifting line, NP, CG, mass, L/D, stability derivatives
lib/assembly.scad      assembly and exploded view
lib/exploded_drive.scad  fuselage servo installation view; lib/exploded_flap.scad: the wing servo installation diagram
lib/parts.scad         the wing part table (report, part selection, checks), print placement, print_part()
lib/bom.scad           bill of materials (bought parts) as BOM echo lines
lib/report.scad        OpenSCAD design report (report.txt), one module per subsystem
lib/printtest.scad     print-test geometry (generic; used by printtest/printtest.scad only)
printtest/             the print test: printtest.scad (parameters), generated stl/, README.md, measurements.csv, results.md
airfoils/              airfoil tables and their polars (NeuralFoil), NACA 5-digit generator
tools/                 analysis, report, check and study scripts (see below)
web/                   browser designer (make web): OpenSCAD -> JavaScript engine, three.js viewer, optimiser, STL export with
                       OpenSCAD WebAssembly; one self-contained HTML file in web/dist/
output/<design>/       generated: stl/ and report/
docs/                  design notes on the default design (concepts, studies, part details)
```

## Parts

Print every part marked *left/right* once as `left` and once as `right`.

| part | material, mode | print orientation | role |
|---|---|---|---|
| `root`, `mid`, `flap`, `tip` (*left/right*) | LW-PLA or PLA, vase | inboard end down | the wing sections, joined by flush sleeve joints (large wings: `mid_count` mid sections `mid`, `mid2`, ...); `flap` holds the servo bay, `flap` and `tip` end in the concave hinge face (with flaperons or `elevon_root` all sections do) |
| `outer` (*left/right*) | LW-PLA or PLA, vase | inboard end down | with `wing_sections = 2` (`wing1m`): `root` + `outer` replace the four sections above; `outer` holds the servo bay, the hinge face and the closed wingtip (the elevon is then one part, `elevon`) |
| `elevon`, `elevon_tip` (*left/right*) | LW-PLA or PLA, vase | inboard end down | the elevon in two parts, glued together and aligned by a 2 mm steel pin on the hinge axis across the joint (`elevon_pin`: tubes 25 mm into each part, `elevon_tip`'s opened through its bottom layers; the report checks it clears the hinges); convex nose, hinge slots, horn pad (with `servo_place = "fuselage"`: a printed tube on the hinge axis in `elevon`'s inboard end for the torque rod instead; open its bottom with a 1.5 mm drill if the slicer closed it) |
| `flaperon`, `flaperon2`, ... (*left/right*) | LW-PLA or PLA, vase | inboard end down | with `flaperon = true`: the inboard control surface, one part per root / mid section, glued together; the first carries the torque rod tube |
| `hinges` | TPU 95A, normal, 100 % infill | flat, groove up | the flat hinges of one wing (print twice) |
| `servo_box`, `servo_cover`, `servo_horn` (*left/right*) | PLA, normal | flat (a `servo_bulge` pod cover, as on `wing1m`: rim down, with supports) | servo tray, flush cover with arm fairing (or a streamlined pod where the wing is too thin for the servo), elevon horn |
| `servo_mount` (*left/right*) | PLA, normal | flat top down | with `servo_place = "fuselage"`: direct drive: a block between the servo and the cavity floor (shaft on the hinge axis); pushrod drive (SG90): two rails under the servo's tabs (screwed), joined by a web along the case's inboard side (one U-shaped piece; left and right meet at the centre line); with `servo_slot` (the SG90 designs: 2 mm) its underside is a key that drops into a matching slot in the cavity floor (45° ends), which locates both mounts in X and Y; glued in |
| `body_nose`, `body_tail` | LW-PLA or PLA, vase | upright (joint face / base down) | the fuselage around the electronics cavity; `body_tail` carries the joint ledge, the spar channels and the wing root faces |
| `hatch_nose`, `hatch_tail` | LW-PLA or PLA, vase | split face down | the flush access hatch: `hatch_nose` (opened often) front hook + magnets; `hatch_tail` (opened rarely) 4 M2 countersunk screws into printed sockets in the seat; its printed hole markers are drilled through (`hatch_screw[1]`); the two are not glued together |
| `cam_mount` (*left/right*) | PLA or PETG, normal | on its cheek (flat outer face down) | with `cam_mount`: the two halves of the FPV camera mount, glued onto `hatch_nose` with the camera between them (M2 side screws: the camera pivots, set the uptilt by hand); drill the camera lead's hole through `hatch_nose` behind it |
| `drop_door` | LW-PLA or PLA, vase | flat aft end down | with `drop_bay`: the flush belly door of the payload bay (pivot plate at its front, magnets at its aft end) |
| `body_end` | LW-PLA or PLA, vase (gliders: bottom layers ≥ 3, brim 5 mm) | round end down (gliders: the blunt tip's flat end, `tail_tip_d`) | tail cone to the motor, with the fin groove; gliders (`motor = false`): the cone closes in a tail tip blunted to a flat print base, joined by a 45° arc (`tail_tip_round`); its cavity runs down to that base as a small vent (`tail_vent_d`, 4 mm), so the cavity wall starts on the bed instead of in mid-air (tape over the vent if you like) |
| `fin` | LW-PLA or PLA, vase | on its flat root | glued into the tail cone's groove |
| `winglet_root` (*left/right*) | LW-PLA or PLA, vase, bottom layers 0 | root face down | with `winglet = true`: the stub (wing rib grid, tubes for both spar rods) and the first half of the bend (the stub's rib grid and nose box continued through it, bent with the shell); its inset end slides into the outer section's tip sleeve and onto the rods; C sleeve + full aft section on top |
| `winglet` (*left/right*) | LW-PLA or PLA, vase, bottom layers ≥ 3 | flat tip down | the second half of the bend and the winglet (the winglet's diagonal rib grid from the tip through the bend); its inset neck slides into `winglet_root`'s sleeve, the aft part butts against it (glue fills the small chamfer groove there) |
| `motor_mount` | PETG, normal | firewall disc down | firewall disc with heat-set inserts, glued into the cone |
| `joiner` (*left/right*) | PLA, normal, 4 walls | flat top down | one half of the spar joiner: the main and rear sleeve from the centre line to the side wall, top plate and ribs, feet and two screw bosses over `joiner_base`; goes in through the hatch on edge |
| `joiner_base` | PLA, normal, 4 walls | flat top down | joins the two halves: a plate on the cavity floor (with a drop bay: hanging under the sleeves), `hatch_w` − 2 wide so it goes in flat through the hatch; the halves' feet are glued onto it and held by 4 M2 self-tapping screws (length in the bill of materials) |

Sizes, print heights, footprints and masses of every part are in the design's report (*Parts and checks*, *Weights and balance*). The **bought parts** (carbon rods with cut lengths, torque rods and their brass bushings, pushrods, servos, screws, magnets, motor and electronics) are in each report's *Bill of materials* (section 8), generated from the design (`lib/bom.scad`).

## Print test (temperature, flow, line width, layer height)

Step-by-step instructions with illustrations: **[docs/print-test.md](docs/print-test.md)**.

The print test is generic: it belongs to no design, and its results apply to all of them. `make printtest` writes test
pieces built like a wing section (single skin, slit-fused rib webs, two rod tubes, the mid band) from
[`printtest/printtest.scad`](printtest/printtest.scad) to `printtest/stl/`, with `printtest/README.md` (the procedure:
slicer baseline, the temperature tower's G-code per band, the coupon matrix, what to measure) and `measurements.csv`:

| piece | chooses |
|---|---|
| `test_tower` | the temperature: foaming (skin thickness → expansion and density), layer adhesion (does the skin split along a layer?), fusion of the touching lines in ribs and tubes, crush strength per band |
| `test_coupon_lw*` | extrusion width, flow and layer height: the coupon's mass gives the real flow and `rho_wing` (0.60 mm: `body_lw`, `rho_body`) |
| `test_fit_d<rod>` | `spar_clearance`: one comb per rod diameter (`pt_rods`: 1.5 … 10 mm), bores at 0.1 … 0.5 mm |
| `test_slits` | `slit_w`: does the slicer keep the slit (gap closing radius!) and do its two lines fuse |
| `test_overhang` | how far a foamed wall leans (30 … 50°) |

Fill in the measurements and run `make printtest-eval`: `printtest/results.md` gives the temperature, flow, width and layer
height to print with and the parameters for the design files (`line_width`, `bridge_h`, `rho_wing`, `spar_clearance`,
`slit_w`, `rib_taper_angle`).

## Slicer settings (vase / spiral mode)

* 0.4 mm nozzle, 0.2–0.25 mm layers. Line width: `line_width` for the wing parts, `body_lw` for the fuselage parts (they must match the slicer).
* The parts are solids with 0.05 mm slits: turn off "close holes" and set "slice gap closing radius" to 0 (or 0.01), so the slicer keeps the slits.
* Bottom layers as given in the part notes of `docs/design-notes.md` (0 for sections that slide into a sleeve, 2–4 otherwise).
* Long parts may need to be turned 45° on the bed; `make check-geometry` reports how each part fits.

## Assembly

1. **Wing halves:** run the servo extension through `flap` → `mid` → `root`; glue each section's inset end into the sleeve of the next with 30-min epoxy, with the carbon spars inside for alignment; cure flat.
2. **Fuselage:** cut the hole covers at the root faces off flush. Build the joiner inside `body_tail` through the hatch slot: glue `joiner_base` onto the cavity floor (with a drop bay: hold it under the halves); lower each half on edge through the slot, turn it flat and slide it outboard onto the base until its sleeve end sits against the side wall with its ridges in the grooves; glue the feet, the centre butt and the sleeve ends, drive the 4 M2 screws through the bosses into the base, then push the spars in from the root faces to align the sleeves before the epoxy cures. Fit the electronics, then `body_nose` over `body_tail`'s ledge and screw the joint.
3. **Wings to fuselage:** glue the root faces against the fuselage side faces with the spars in the joiner.
4. **Elevons:** glue `elevon_tip` into `elevon` on a flat surface; glue the TPU hinges into the slots of `flap` and `tip`, then into the elevon (no glue on the flex zone); check free travel. Glue `servo_box` into the bay, fit the servo and screw on `servo_cover`; glue `servo_horn` onto the horn pad and connect the pushrod. With the servos in the fuselage (`wing1m_fs`, SG90, pushrod drive): cut the side-wall caps off; glue a **brass tube bushing** (3 × 2.1 mm, length in the bill of materials) into each torque rod's seat in `body_tail`'s side wall (`torque_bush`): where the wall is too thin for it at the root face (the 1 m designs) the seat is blind toward the cavity: drill it open from the cavity side with a 3 mm drill and push the tube in from there, before the tail cone goes on; on `wing2_5m` it goes in flush from the root face. The rod turns in brass instead of wearing the printed bore. Then push each 2 mm torque rod (crank bent up 5.5 mm at its inner end, tip bent inboard into a pin) from the cavity out through the bearing bore into the elevon's tube; screw each SG90 by its tabs onto its `servo_mount`, drill a 1.6 mm hole 5.5 mm from the shaft in a stock arm (pointing inboard at neutral), connect arm and crank with the 1.2 mm pushrod; centre servo and elevon, glue the rod into the elevon, then drop the two mounts side by side into the servo slot in the cavity floor (webs together at the centre line) and glue them in.
5. **Tail:** glue `body_end` into the base of `body_tail`; drop the `fin` into the tail cone's groove and glue it; glue `motor_mount` (with heat-set inserts and the motor wires through it) into the cone's end; fit the motor and a folding prop.
6. **FPV camera** (`cam_mount`, `wing1m_fpv`): screw the camera between the two `cam_mount` halves (M2, its side holes), glue the halves onto `hatch_nose` at the report's X; drill a hole for the lead through the hatch just behind the mount and fit a connector so the hatch stays removable.
7. **Drop bay** (`drop_bay`, `sar2_2m`): glue the magnets into the slot's seat and the `drop_door`'s flange (mind the polarity). Mount the release (a 9 g servo with a pin, or a commercial RC drop module) under the joiner plate over the bay, the pin's strap round the bottle. Fit the door: slide it in from below `drop_hook[0]/2` aft of its seat, push it forward so its pivot plate rests on the floor beside the slot's narrow front, swing the aft end up until the magnets catch. Load the bottle through the open door with the strap on the pin, then close the door; test the release on the ground (the bottle must push the door open).
8. **Balance:** put the battery into its bay and set the CG to the value in the report (*Weights and balance*), with nose weight if the report asks for it; start with neutral elevons. Close the hatch.
9. **Hand launch** level, holding the fuselage just ahead of the CG.

## Making a variant

* All geometry, aerodynamic and mass inputs are in the Customizer sections of `designs/wing1_8_default.scad`; the library holds no values.
* A variant is a new file in `designs/` that includes `wing1_8_default.scad` and overrides single values (the last assignment wins, every derived value follows):
  ```scad
  include <wing1_8_default.scad>
  sweep = 18;
  ```
  `make -j8 reports` then builds and reports it next to the others (`output/<variant>/`).
* Tools for design studies:
  * `tools/optimize_wing.py`: optimises airfoils per section boundary, sweep and washout for the best trimmed L/D under stability and structural constraints. With `--chord-stations`, `--sweep-stations` and `--twist-stations` it also shapes the planform station by station: a chord multiplier, a curved (bird-like) quarter-chord line and added twist at chosen span stations, blended smoothly (the design's `chord_stations`, `sweep_stations`, `twist_stations`; the carbon spars stay straight and must stay inside the section along their whole length, the planform slopes printable). It evaluates candidates with the JS engine of the browser designer (`web/cli.mjs`, ~20× faster than OpenSCAD, same results) when Node.js is installed (`--engine openscad` for desktop OpenSCAD); an infeasible start is walked towards feasibility.
  * `tools/optimize_vlm.py`: the same search judged by the vortex-lattice analysis (`tools/vlm_wing.py`, which models winglets as lifting surfaces: induced drag in a non-planar Trefftz plane) instead of the lifting line, incl. dihedral and, on winglet designs, the winglets' toe and cant (`--vars wl_toe,wl_cant` varies only them); use it to confirm or replace a lifting-line optimum (the two disagree on the neutral point and on the elevon trim). Both take `--design` and `--stations`.
  * `tools/stability_study.py`: tabulates L/D, static margin, trim and stability derivatives for parameter variants.
  * `tools/airfoil_study.py`: ranks airfoils or root/tip pairs by L/D and structural fit.
  * `tools/airfoil_import.py coords.dat --name NAME --source URL`: a new airfoil from a coordinate file (Selig or Lednicer format; sparse files are spline-resampled) → `airfoils/<name>.scad`; then `tools/airfoil_polar.py airfoils/<name>.scad`: its polar table (NeuralFoil).
  * Airfoils in `airfoils/`: MH 45, MH 49, MH 60, MH 61, MH 62, MH 64, MH 78, MH 80 – 84, HS 520, HS 522, HS 525, HS 526, HS 3.0/8.0B, HS 3.0/9.0B, HS 3.4/12B, EH 1.5/9, EH 2.0/10, EH 3.0/12, S5010, S5020, TL 54, TL 55, TL 56, RS 004a, RS 005a (+ 2 % camber variant), Sipkill 1.7/10B, E182, E184, E186, E230, E325 (swept flying-wing and tailless sections), the reflexed plank-wing sections Phoenix, CJ-5 (and Siegmann's smoothed CJ-5sm), JWL-065 and JWL-097, the symmetric RS 005a 8 % (fins, winglets), Eppler E387 (classic, not reflexed), and NACA 5-digit sections (`naca5.scad`).
  * `tools/vlm_wing.py`, `tools/plot_analysis.py`, `tools/check_parts.py`, `tools/make_report.py`: the analysis, diagram, check and report steps that `make` runs.
  * `tools/vase_check.py <part> z1 z2 …`: checks single print heights of a part directly in OpenSCAD.
  * `tools/check_deps.py` (`make lint`): keeps the library layered (no `lib/*.scad` file uses a name defined in a later one); `--graph` prints every file's dependencies.

How the default design works and why (fuselage cavity, hinges, joints, spars, servo installation, the sweep / washout / airfoil studies): [docs/design-notes.md](docs/design-notes.md).
