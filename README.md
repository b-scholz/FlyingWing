# PlankCraft

**Design, analyse and 3D-print remote-controlled flying wings, in the browser.**

PlankCraft (repository and OpenSCAD library: FlyingWing) is a web app and a tool chain for flying wings of 1 m to 2.5 m span, printed mostly in **LW-PLA** (foaming, lightweight PLA) to keep the airframe light. You choose the size, mission and equipment. The app shows the aircraft in 3D with its mass, balance, glide ratio and stability, and produces the STL files to print.

**[Open PlankCraft](https://b-scholz.github.io/FlyingWing/)** (nothing to install) · [Workflow](#workflow) · [Local server](#local-server) · [Printing](#print-test-temperature-flow-line-width-layer-height) · [Assembly](#assembly)

![The designer: parameters on the left, the aircraft in 3D, key figures and checks on the right](docs/images/designer.png)

The wings and the fuselage are printed in **vase mode**: one continuous thread of filament builds the skin *and* the ribs, spar tubes and nose reinforcement inside it. There is no infill and no retraction, so the foaming filament does not string and the parts need little clean-up.

## What an aircraft is made of

| | material | how it is made |
|---|---|---|
| Wing sections, elevons, fuselage, hatches, fin or V-tail panels, winglets | LW-PLA (plain PLA works, but is heavier) | vase mode |
| Spar joiner, servo cradles and boxes, control horns | PLA | normal printing |
| Motor mount | PETG | normal printing |
| Hinges | TPU 95A | normal printing, 100 % infill |
| Spars: main and rear rod in each wing | carbon-fibre rods | bought, cut to length |
| Radio control: transmitter, receiver, servos, battery | | bought |
| Powered designs: motor, ESC, folding propeller | | bought |
| Glue, magnets, a few screws and pins | 30-minute epoxy | bought |

The report of each design lists the exact parts, cut lengths and masses.

## Inspiration

The project was inspired by **Tom Stanton**, who showed how to print a wing with its internal ribs as one continuous line, and by others on YouTube who explain how to fold structure into a vase-mode print:

* Tom Stanton: [How I Designed a 3D Printed Wing](https://www.youtube.com/watch?v=QJjhMan6T_E), with the [printable model](https://www.printables.com/model/261434-vase-mode-wing) and a [write-up on Hackaday](https://hackaday.com/2022/08/26/a-guide-to-3d-printing-model-aircraft-wings/); earlier, [3D Printed Wing Ribs](https://www.youtube.com/watch?v=dHKDj3mqoXc)
* CNC Modeller: [Cool new Spiral 3D Print with Integral Structure and how to make it](https://www.youtube.com/watch?v=MQ3f92hDAdY)
* Ben Eadie: [3D Printing in Half the Time](https://www.youtube.com/watch?v=STNJbHJf9K0), structural vase mode for general parts ([Hackaday](https://hackaday.com/2022/05/15/3d-printing-hack-leverages-vase-mode-structurally/))
* C Brindle: [3D Printing Super Light Complex Wing Geometry!](https://www.youtube.com/watch?v=wBV-tu7XQ5Y)
* Cad Build Fly RC: [How to design a wing to 3D print in Vase mode in CAD Fusion 360](https://www.youtube.com/watch?v=0z0IHgEwNAk)

## How the structure is printed

### The basic idea: folding the line into ribs

In vase mode the slicer prints only the outline of each layer. So the part is modelled as a solid, and every rib is a **slit** 0.05 mm wide, cut in from the skin. The outline has to run into the slit and back out again. Its two lines lie side by side, touch and fuse into a double-wall rib. The slits from the upper and the lower skin stop just short of each other, so the layer stays one closed loop, and the ends of the two webs butt together there.

![A solid with slits, the slicer's single path, the fused rib, and a real layer of a wing](docs/images/tech_vase_folding.svg)

The spar tubes are made the same way: a ring-shaped slit, joined to the skins by two webs. FlyingWing builds on this idea with three further techniques.

### 1. D-box nose

The nose takes the knocks on landing, and a plain vase-mode nose is a single line of foamed plastic. Here a star of folded spokes stiffens it. One spoke runs back from the leading edge along the camber line. Two more, up and down, form a wall at about 12 % of the chord that closes the nose into a "D". In an impact the spokes buckle and spread the load over the whole nose.

![A plain nose beside the D-box nose with its three spokes](docs/images/tech_dbox.svg)

Code: [`lib/nosebox.scad`](lib/nosebox.scad); parameters `nose_box`, `nose_box_pos`, `nose_spokes`.

### 2. Staggered rib joints

Where the upper and the lower web of a rib meet, they only butt together. If that joint sits at the same height in every layer, the joints stack up into one long seam, and the rib can unzip along it. FlyingWing moves the joint up and down on **alternate layers**, so each one is covered by solid web above and below, like the joints in a brick wall.

![The joint at different heights in two consecutive layers; stacked and staggered joints from the side](docs/images/tech_rib_stagger.svg)

The spar tubes, the wall of the D-box and the closing seam of the fuselage are staggered too. Code: [`lib/ribs.scad`](lib/ribs.scad); parameters `rib_stagger`, `keel_stagger`.

### 3. Overlapping, flush joints between wing sections

A wing is longer than a printer is tall, so it is printed in sections. The skin of one section continues past its end as a **sleeve**. The next section starts with a slightly smaller **neck** that slides into it, then widens at 45° back to the full airfoil. The joint aligns itself, is flush outside, and is glued over an overlap running around the skin instead of along a thin edge.

![Sleeve and neck before gluing, joined, and in detail](docs/images/tech_sleeve_joint.svg)

Code: [`lib/joints.scad`](lib/joints.scad); parameters `joint_len`, `joint_gap`.

## What is analysed

The browser covers the first group. The rest runs on your computer, through the [local server](#local-server) or `make`.

| **In the browser**, within seconds of a change | |
|---|---|
| Aerodynamics | lifting-line span loading, lift and drag, trimmed glide ratio, stall and where it starts |
| Balance and stability | mass of every part, centre of gravity, neutral point, static margin, elevon trim, stability derivatives |
| Checks | does everything fit: print bed, servos, spars, battery, hinges |

| **Aerodynamics and flight** | |
|---|---|
| Airfoil polars | lift, drag, moment and maximum lift over Reynolds number, also with deflected elevons; cross-check with XFOIL |
| Vortex lattice (VLM) | span loading, trim, drag, elevon effect, dynamic modes (short period, phugoid, Dutch roll, roll, spiral); cross-check with AVL |
| CFD (optional) | polars of the whole aircraft from a Navier-Stokes solution with OpenFOAM, with laminar-turbulent transition: lift, drag by part, trim, neutral point; animated GIFs of the turbulent flow at high angles of attack ([docs/cfd.md](docs/cfd.md)) |
| Performance | speed polar, stall speed, minimum sink, best glide, climb, top speed |
| Flight behaviour | stall progression, roll and adverse yaw, tumbling, gust response, centre-of-gravity envelope, servo torque |
| Robustness | the effect of errors in balance and twist, of speed (Reynolds number) and of turbulent air |
| Propulsion | choice of motor, folding propeller, battery and ESC; thrust, endurance |

| **Structure** | |
|---|---|
| Spars and shell (FEM) | bending, shear and torsion, load sharing between rods and skin, size and position of the spars |
| Load limits | V-n diagram: permitted load factor over speed |
| Spar joiner | rods, joiner and centre fuselage as one model |
| Hinges and elevons | hinge loads, elevon bending, hinge positions |
| Impact | leading edge, wing tips and nose |
| Lightening holes | strength against weight of the rib webs |
| Aeroelastics | flutter, divergence, control reversal, twist of the wing under load |
| Service loads | propeller vibration, belly landing, hand launch, motor mount, softening in the sun |

| **Manufacturing** | |
|---|---|
| Printability | closed meshes, bed size, one continuous loop in every layer, overhangs |
| Documents | report (HTML, PDF), bill of materials, build instructions, starting parameters for INAV, ArduPilot and PX4 |

There are two optimisers. The **lifting-line** one is fast and also runs in the browser. The **vortex-lattice** one is more accurate and needs the local server or the command line.

These are engineering estimates, not flight tests. The results depend on the material constants, so [measure your own print](#print-test-temperature-flow-line-width-layer-height), and take care on the first flight.

## Codes and references

The analysis uses established methods and open-source codes, adapted to this project.

| code | authors | role here |
|---|---|---|
| [AVL 3.40](https://web.mit.edu/drela/Public/web/avl/) | Mark Drela, Harold Youngren | its vortex lattice is ported to Python for the lateral stability ([`tools/vlm_lat.py`](tools/vlm_lat.py)); AVL itself is an optional cross-check |
| [XFOIL 6.99](https://web.mit.edu/drela/Public/web/xfoil/) | Mark Drela, Harold Youngren | optional cross-check of the airfoil polars |
| [OpenFOAM](https://www.openfoam.com/) v2606 (Linux: v2412), [Gmsh](https://gmsh.info/) | OpenCFD Ltd and contributors; Christophe Geuzaine, Jean-François Remacle | optional: the flow solver and the mesh of the CFD polars ([`tools/cfd.py`](tools/cfd.py)) |
| [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox) | Peter Sharpe | vortex-lattice method for loads, trim and stability |
| [NeuralFoil](https://github.com/peterdsharpe/NeuralFoil) ([paper](https://arxiv.org/abs/2503.16323)) | Peter Sharpe | all airfoil polars; a neural network trained on XFOIL |
| [PyNite](https://github.com/JWock82/PyNite) | D. Craig Brinck and contributors | 3D frame finite elements |
| [OpenSCAD](https://openscad.org/) with [Manifold](https://github.com/elalish/manifold), [openscad-wasm](https://github.com/openscad/openscad-wasm) | the OpenSCAD and Manifold projects | geometry and STL files, on the desktop and in the browser |
| [three.js](https://threejs.org/) | the three.js authors | 3D view |
| NumPy, SciPy, Shapely, Matplotlib | | numerics, geometry, diagrams |

Written for this project from published methods: the lifting line, blade-element propeller model, Theodorsen flutter analysis, plane-stress model of the rib webs, tumbling and gust simulations.

[XFLR5](https://www.xflr5.tech/) is not used by the code. It combines XFOIL polars with lifting-line, vortex-lattice and panel methods, so it is a good independent tool for checking a design.

Sources for the aerodynamic design:

* Bell-shaped span loading: L. Prandtl (1933), and A. H. Bowers et al., [*On Wings of the Minimum Induced Drag*](https://ntrs.nasa.gov/citations/20160003578), NASA/TP-2016-219072
* Folding propellers: J. B. Brandt, R. W. Deters, G. K. Ananda, O. D. Dantsker and M. S. Selig, [UIUC Propeller Data Site](https://m-selig.ae.illinois.edu/props/propDB.html), volume 3; the propeller model is fitted to its measurements
* Airfoils: [Martin Hepperle](https://www.mh-aerotools.de/), [aerodesign.de](https://www.aerodesign.de/) and the [UIUC Airfoil Coordinates Database](https://m-selig.ae.illinois.edu/ads/coord_database.html); the source is given in each file in [`airfoils/`](airfoils)

## Three ways to use it

| | needs | gives |
|---|---|---|
| **Browser** | nothing | design, 3D view, key figures and checks, quick optimiser, design report, STL files |
| **Local server** | Python | all of that, plus the *Thorough* optimisation behind one **Run** button: analyse, optimise, analyse again, check that it prints, full report and build instructions (HTML, PDF) |
| **Command line** | OpenSCAD, Python; Node.js for the optimisers' speed | everything, scriptable with `make` |

### Browser

Open **[b-scholz.github.io/FlyingWing](https://b-scholz.github.io/FlyingWing/)**. The whole OpenSCAD model runs in the page: OpenSCAD itself, compiled to WebAssembly, renders the STL files. Nothing is uploaded, and your work is kept in the browser's storage. The page leads through three steps, **Design**, **Optimise** and **Print**: a few settings in plain words (every parameter is under *Expert settings*), a **Repair wizard** for what the analysis finds wrong, and one button that downloads all parts as a ZIP. The design report with its tables, charts and pictures can be viewed or saved as PDF or HTML. The full report, with stability modes, structure and flutter, comes from the local server.

The page is a single HTML file, so it also works offline. `make web` builds it as `web/dist/flyingwing.html`. Details: [web/README.md](web/README.md).

### Local server

The local server runs on your own computer and does the heavy work: vortex lattice, finite elements, flutter, the accurate optimiser. You only need [Python](https://www.python.org/downloads/) 3.11 or later (on Windows tick *Add python.exe to PATH*; on Debian or Ubuntu also install `python3-venv`).

**Set it up.** Download the script for your system and start it. The first time it fetches FlyingWing into the folder `FlyingWing` of your home folder, sets up everything in there and opens the browser; that takes a few minutes. After that it only starts the server. The setup also fetches the flow solver OpenFOAM for the optional polars and films (220 to 400 MB to download, 0.7 to 1.8 GB on disk, no administrator rights; `--no-openfoam` after the script's name leaves it out, everything else works without it).

| system | do |
|---|---|
| Windows | download [`flyingwing_server.bat`](https://raw.githubusercontent.com/b-scholz/FlyingWing/main/setup/flyingwing_server.bat) and double-click it (if Windows warns: *More info*, *Run anyway*) |
| macOS, Linux | download [`flyingwing_server.sh`](https://raw.githubusercontent.com/b-scholz/FlyingWing/main/setup/flyingwing_server.sh), then in a terminal: `sh ~/Downloads/flyingwing_server.sh` |

The designer offers the same scripts under **Optimise**, **Thorough** when no server answers. Do you have the repository already? Start `start_server.bat` (Windows), `start_server.command` (macOS) or `./start_server.sh` (Linux) in its folder instead. `--update` after the script's name fetches the newest version, your own designs stay. Ctrl-C in the window stops the server.

**Use it.** Open **<http://localhost:8765/>** (not the page on github.io: the server accepts only pages from your own computer), make or open a design and go to step 2, **Optimise**, and choose **Thorough**. Choose what to do (*optimise everything*, *rods and hinges* only, or *analyse only*; each ends with the analysis and the reports) and press **Run**:

1. **Configuration:** your design is saved and analysed as it is.
2. **Optimisation:** the wing's shape (airfoils, twist, sweep, fins), the balance, the carbon rods and the hinges. The result is a *new* design, `<name>_opt`; yours is not changed.
3. **Analysis:** the full set for the new design, and every printed part is built and checked for vase mode.
4. **Documents:** key figures before and after, the full report and the build instructions (HTML and PDF), and one ZIP with all documents. *Open the new design* brings the design into the page, where step 3, *Print*, makes the printable parts.

Two extra boxes use **OpenFOAM**, a solver of the Navier-Stokes equations, on the finished design:

* **OpenFOAM polars**: lift, drag and trim of the whole aircraft, fuselage and fin included. The report and the result card show them beside the polars of the lifting line and the vortex lattice, with what each method can and cannot tell.
* **Film the stall**: a time-dependent simulation at two high angles of attack, 4° and 9° beyond the calculated stall. The turbulent, separated flow is shown as animated GIFs.

Each adds 10 to 30 minutes on a computer with 10 fast cores, more on a slower one. What they compute and how far to trust them: [docs/cfd.md](docs/cfd.md).

A progress bar shows the step, the share done and the time left. On a 14-core computer a run takes about 10 minutes for a 1 m wing and 30 minutes for a 2.2 m wing with flaps, longer with fewer cores; you can close the page meanwhile, the server goes on. The battery always ends up inside the fuselage: where the new shape needs it further forward, the nose gets longer; shapes that would need it behind its bay are left out. The PDF needs Chrome, Chromium or Edge. The pictures of the assembly need desktop [OpenSCAD](https://openscad.org/downloads.html) (a development snapshot); without it the report leaves them out.

The same run from a terminal: `python tools/pipeline.py designs/<name>.scad` (with OpenFOAM: `--cfd`, `--cfd medium`, `--films`). The single tools are under *Advanced* there; some of them need GNU make and desktop OpenSCAD.

AVL, XFOIL and XFLR5 are never needed and never called by a run. `make avl` and `make xfoil` compare with the first two, if you build them (`bash tools/build_avl.sh`, `bash tools/build_xfoil.sh`). OpenFOAM is called only when you tick its boxes or use `make cfd`; `python tools/install_openfoam.py` installs it later.

### Command line

```sh
make -j8 DESIGN=designs/wing1000_fin_winglet_motor_fpv.scad all       # STL files, report and checks of one design
make optimize-vlm DESIGN=designs/wing1000_fin_winglet_motor_fpv.scad  # add OPT_ARGS=--apply to write the result into the design
make help                                         # all targets
```

The results are in `output/<design>/`. All targets are listed under [Building](#building).

## Workflow

```mermaid
flowchart LR
    A["1 Design<br/>browser"] --> B["2 Optimise<br/>browser or server"]
    B --> C["3 Analyse<br/>server: VLM, FEM, flutter"]
    C -. "change" .-> A
    C --> D["4 Print test<br/>printer and filament"]
    D -. "material values" .-> C
    D --> E["5 Print<br/>vase mode"]
    E --> F["6 Assemble<br/>spars, servos, radio"]
    F --> G["7 Balance and fly"]
```

1. **Design.** *New design…* asks on two pages for the wingspan (50 cm to 3 m; the wing is cut into as few printed sections as the printer's height allows: one per wing up to about 58 cm, two up to 1 m, three up to 1.5 m, then four or more), mission (sport, FPV, payload drop), motor or glider, fin or winglets, control surfaces and printer. It lengthens the nose where the battery needs a longer arm to balance the design; if the nose then becomes taller than the printer, the fuselage gets a third section (`body_mid`). Then adjust the settings; the figures and checks follow, and the **Repair wizard** shows what the analysis finds wrong (stability, balance, strength, flutter, fits) and repairs what it can: it tries larger fins, a longer tail, sweep, twist, other rods, hinge places and battery positions, and shows the figures before and after. A design whose neutral point (`np_shift`) was taken over from a wing of another size or sweep gets its own, and is balanced again.
2. **Optimise.** Improve airfoils, sweep, twist and span loading: roughly with *Quick* in the browser, more accurately with *Thorough* (local server).
3. **Analyse.** The same run analyses the result: read the report, first *Before and after*. Change the design until strength, flutter speed and stability are satisfactory.
4. **Print test.** Print the [test pieces](#print-test-temperature-flow-line-width-layer-height) once per filament and printer. They give the temperature, flow and line width, and the stiffness and strength for the FEM. Enter the values and repeat step 3.
5. **Print.** Export the STL files, the run has checked them for vase mode, and use the [slicer settings](#slicer-settings-vase--spiral-mode). **Check the slicer's preview**: the ribs must be visible. If they are missing, the slicer has closed the slits.
6. **Assemble.** Follow the build instructions of your design (from the run) or the [general steps](#assembly).
7. **Balance and fly.** Set the centre of gravity to the value in the report. A flying wing is very sensitive to it. Check the direction of the elevons, then launch into the wind.

[WORKFLOW.md](WORKFLOW.md) describes the steps in more detail.

## Ready-made designs

Start from one of these or make [your own variant](#making-a-variant). The name says what it is: `wing<span in mm>_<features>`, with the features in this order:

* `fin` a centre fin, `winglet` winglets, `vtail` a V-tail (two fixed panels on a longer tail)
* `motor` a pusher motor (without it: a glider)
* what is special about the design: `fpv` camera, `sar` payload drop for search and rescue, `flaperon` flaperons besides the elevons, `bodyservo` servos in the fuselage, `rod3` 3 mm rear rod (main: 5 mm tube), `freeflight` free flying without remote control, `opt` optimised wing

Mass is ready to fly; glide ratio is the lifting-line estimate of the design report, trimmed as built.

| design | span | mass | glide ratio | description |
|---|---|---|---|---|
| [`wing580_fin_motor_bodyservo`](designs/wing580_fin_motor_bodyservo.scad) | 0.58 m | 263 g | 13 | motor, servos in the fuselage; each wing is printed in one part |
| [`wing1000_fin_motor`](designs/wing1000_fin_motor.scad) | 1.00 m | 277 g | 13 | motor, servos in the wing |
| [`wing1000_vtail_motor`](designs/wing1000_vtail_motor.scad) | 1.00 m | 299 g | 14 | motor, V-tail in the fin's place: a wing with less reflex and washout ([what it gains](docs/v-tail.md)) |
| [`wing1000_fin_motor_bodyservo`](designs/wing1000_fin_motor_bodyservo.scad) | 1.00 m | 283 g | 15 | motor, servos in the fuselage, elevons over the whole span |
| [`wing1000_fin`](designs/wing1000_fin.scad) | 1.00 m | 253 g | 15 | glider, servos in the fuselage, elevons over the whole span |
| [`wing1000_fin_freeflight`](designs/wing1000_fin_freeflight.scad) | 1.00 m | 193 g | 13 | free-flying glider without remote control: no elevons, no servos; it trims itself |
| [`wing1000_fin_winglet`](designs/wing1000_fin_winglet.scad) | 1.00 m | 285 g | 13 | glider with winglets and a centre fin |
| [`wing1000_fin_winglet_rod3`](designs/wing1000_fin_winglet_rod3.scad) | 1.00 m | 292 g | 13 | the same with a 3 mm rear rod and airfoils designed per station |
| [`wing1000_fin_winglet_motor_fpv`](designs/wing1000_fin_winglet_motor_fpv.scad) | 1.00 m | 436 g | 13 | motor, FPV camera, long-endurance Li-ion battery, winglets and a centre fin |
| [`wing1500_fin_motor`](designs/wing1500_fin_motor.scad) | 1.50 m | 952 g | 18 | motor, servos in the wing; each wing is printed in three parts |
| [`wing1860_fin_motor`](designs/wing1860_fin_motor.scad) | 1.86 m | 1031 g | 19 | motor, lifting fuselage; the default design and the parameter base of all others |
| [`wing1860_fin_motor_opt`](designs/wing1860_fin_motor_opt.scad) | 1.86 m | 1038 g | 19 | the same with a wing optimised in the vortex lattice (designed airfoils) |
| [`wing2200_winglet_motor_sar`](designs/wing2200_winglet_motor_sar.scad) | 2.20 m | 2180 g | 20 | motor, winglets; search and rescue: a servo releases a 500 ml water bottle through the belly door |
| [`wing2500_winglet_motor_flaperon`](designs/wing2500_winglet_motor_flaperon.scad) | 2.50 m | 1745 g | 22 | motor, winglets, flaperons and elevons |

**Free flying.** Any wing can be built without remote control: *Free flying* in the wizard, or `servo_place = "none"` in a design. It keeps the spars, the joiner, the hatches, the fuselage, the fin or winglets and, if you want, the motor (stopped by a timer), and has no elevons, hinges, servos or receiver. Nothing trims such a wing in the air, so twist and centre of gravity must fit together. The wizard and the Repair wizard set the washout for the static margin (`washout`), the place of the balance point (`trim_shift`, from the vortex lattice) and the weight in the battery bay, which is a trim ballast in a glider. The build instructions explain the test glides. The VLM, FEM, flutter and flight-check tools of the desktop model control surfaces and leave these designs out; the browser estimates their stability, rods and flutter.

---

# Reference

## Building

Requirements: OpenSCAD (a recent build with the Manifold backend), Python 3 and GNU make. The Python packages are installed into `.venv` on first use, at the versions locked in `requirements.lock` (`requirements.txt` holds the ranges; `make lock` re-resolves them). `tools/start.py` does this for `make` and for the `start_server` launchers (`--setup-only`: without starting the server; `--help`: all options). The environment also holds these tools themselves and the command `flyingwing-server`.

```sh
make -j8                                  # default DESIGN (wing1860_fin_motor): STLs, report, checks
make -j8 reports                          # the report of every design in designs/
make -j8 DESIGN=designs/wing1860_fin_motor_opt.scad    # one design
make help                                 # all targets
```

Everything a design produces goes to `output/<design>/`: `stl/` (all printable parts and the OpenSCAD `report.txt`) and `report/` (the report and its diagrams and data). Only what changed is rebuilt; `make` fails if a part fails a check.

| target | output |
|---|---|
| `make run` | the *Thorough* optimisation, as the *Run* button does it (`tools/pipeline.py`): analyse, optimise, analyse the new design `<name>_opt`, check every part, write its report and build instructions; `RUN_ARGS=--keep-shape` leaves the wing's shape alone (rods and hinges only), `RUN_ARGS=--no-optimise` only analyses |
| `make report` / `make reports` | the report of `DESIGN` / of every design |
| `make stl` | all printable parts and `report.txt` |
| `make plates` | the parts as a Bambu Studio project in `output/<design>/` (`PRINTER="P1S"`; default: the X1 Carbon or A1, by the design's build volume), or for a Prusa printer (`PRINTER="MK4S"`) as PrusaSlicer projects: print plates with all settings, see [Slicer settings](#slicer-settings-vase--spiral-mode) |
| `make build-guide` | the build instructions (`tools/build_guide.py`) → `build.md` (+ `build.html` with `make report`): every printed part with its STL, material, slicer mode, orientation, bottom layers and size; the bought parts with cut lengths; tools; slicer settings (line widths, layer height, slits); the assembly steps this design needs (wing sections, control surfaces, the servo drive it has, joiner, fuselage, hatch, tail, winglets, drop bay, camera), balance (battery position, CG behind the nose tip, the CG groove), control throws and the pre-flight checks; the design's own `build_notes` |
| `make optimize` / `make optimize-vlm` | the optimisers on `DESIGN` with the design's `optimize_args` / `optimize_vlm_args` (+ `OPT_ARGS`); `OPT_ARGS=--apply` writes the result into the design file, then sizes its carbon rods and places its hinges (`make optimize-structure`; `--no-structure` leaves them) |
| `make optimize-structure` | the carbon rods, then the hinge stations of `DESIGN` (`tools/optimize_structure.py`, ≈ 3–5 min); `STRUCT_ARGS=--apply` writes both into the design, `--only rods` / `--only hinges` does one |
| `make serve` | the local server for the browser designer (below) |
| `make shutdown` | stops every running server, whatever its port or version, with its running job (macOS, Linux) |
| `make diagrams` | lifting-line diagrams and `data.json` (≈ 15 s) |
| `make vlm` | vortex-lattice analysis (≈ 1 min) |
| `make fem` | structural analysis (`tools/fem_wing.py`, PyNite FEM): spars and shell, spar layout study, elevon hinges, impacts on the leading edge, tips and nose, load limits and V-n diagram → `fem.md` (≈ 6 min) |
| `make aeroelastic` | aeroelastics and hinge placement (`tools/aeroelastic.py`): p-k flutter of the wing with its elevons and the rigid body (body-freedom flutter, short period), divergence, elevon effectiveness and roll reversal, sensitivity to servo slop and elevon balance; the hinge stations of every elevon and flaperon searched over its whole length (clear of the servo horn's slot, the servo and the part joints, evenly spread) with the FEM elevon beam on the VLM elevon loads and checked by the engine (`AE_ARGS=--apply` writes them into the design) → `aeroelastic.md` (≈ 4 min) |
| `make propulsion` | motor, propeller and battery selection for powered designs (`tools/propulsion.py`): BEMT folding-prop model calibrated to wind-tunnel data ([UIUC Propeller Data Site](https://m-selig.ae.illinois.edu/props/propDB.html)), three-constant motor model (`tools/data/motors.csv`, typical class values: add your motors), battery and ESC, the trimmed polar at the resulting mass and CG; requirements (T/W for hand launch, climb, top speed below V_D, currents, prop clearance), the longest-endurance setup that meets them (`PROP_ARGS=--apply` writes it into the design) → `propulsion.md` (≈ 10 s) |
| `make avl` | AVL cross-check (`tools/avl_check.py`): Cl_β, Cn_β, roll / yaw-rate derivatives and the spiral, Dutch roll and roll modes from AVL 3.40 beside the AeroSandbox VLM (same geometry, same fuselage / fin terms and inertias), and the tip-stall margin (outer panel's cl/cl_max when the first strip stalls); graded on MIL-F-8785C levels 1 / 2 → `avl.md` (≈ 40 s; `make avl-build` builds AVL into `.tools/avl` with gfortran and X11, without it the VLM column only) |
| `make xfoil` | XFOIL cross-check (`tools/xfoil_check.py`): every polar of the analyses is NeuralFoil (an XFOIL surrogate); this runs XFOIL 6.99 itself beside it on the design's own blended wing sections (root, 1/3, 2/3, tip) at their Re for CL 0.25 / cl_design / 0.6 (zero-lift angle, lift slope, cm, cd, cl_max) and on the elevon sections (lift-change factor, moment change, drag growth at ±5 / ±10°) → `xfoil.md` (≈ 2 min; `make xfoil-build` builds XFOIL into `.tools/xfoil`, without it the check is skipped). `tools/airfoil_polar.py <airfoil> --engine xfoil` makes a polar table from XFOIL (NeuralFoil fills the Re where XFOIL's attached branch is incomplete) |
| `make cfd` | CFD polars (`tools/cfd.py`): the whole aircraft (fuselage, tail cone, wing in its 1 g shape, elevons, winglets, fin) in a steady Navier-Stokes solution with OpenFOAM, k-ω SST with the Langtry-Menter transition model, every point at the speed of 1 g flight, at two elevon settings → lift, drag by part, moment, trimmed L/D and sink, neutral point, surface flow, all beside the VLM: `cfd.md`. What it can and cannot tell, and why OpenFOAM and not SU2: [docs/cfd.md](docs/cfd.md). `CFD_ARGS="--level coarse"`: a coarser mesh in half the time. `make cfd-install` gets OpenFOAM and Gmsh (macOS on Apple silicon, Linux and Windows on x86-64). `tools/cfd_flow.py` films the separated flow at high angles of attack (GIFs), `tools/polars.py` puts the three methods side by side |
| `make lat-validate` | our lateral lattice (`tools/vlm_lat.py`, the Dutch roll of the optimiser) against AVL and the AeroSandbox VLM on every design → `docs/lateral-vlm-validation.md` (≈ 2 min, needs AVL) |
| `make robustness` | robustness (`tools/robustness.py`): CG ±3 % MAC, tip twist ±0.5°, Reynolds number ×0.8 / ×1.25, the station polars at Ncrit 5 and 12 → L/D, trim, static margin, stall and tip stall, Dutch roll, spiral per case → `robustness.md` (≈ 2 min) |
| `make loaded` | loaded shape (`tools/loaded_shape.py`): the elastic twist at 1 g and cl_design on the FEM wing and the flexible neutral point; `LOADED_ARGS=--apply` writes `elastic_twist` and `np_flex`, so the design's twist and static margin are those of the flying wing (built: twist − elastic twist); body-freedom flutter from the aeroelastic run against 1.2 × V_D → `loaded.md` (≈ 1 min) |
| `make sweep-corr` | sweep load correction (`tools/sweep_correct.py`): the centre and tip effects of the sweep the lifting line misses, fitted from the VLM's spanwise load as `sweep_corr` (incidence per span station; the load design builds it into the twist); `SC_ARGS=--apply` → `sweep_corr.md` (≈ 2 min) |
| `make flight` | flight checks (`tools/flight_checks.py`): trim, static margin and span loading on the flexible wing (tuck), servo torque from the VLM hinge moments, the CG envelope (forward: elevon at the stall with roll reserve; aft: static margin, flexible NP at V_D, short-period damping) with the battery positions, stall progression straight and in a 45° turn, adverse yaw against aileron differential, the circling polar of gliders → `flight.md` (≈ 2 min) |
| `make fc` | flight-controller parameters (`tools/fc_params.py`): an INAV CLI script, an ArduPilot Plane `.param` file and a PX4 `param set` script with `fc.md` explaining each value: stall / cruise / maximum speeds, level pitch trim and elevon reflex at cruise, bank, pitch and rate limits, feed-forward starting values (INAV, PX4), loiter radius, TECS and hand-launch settings, ArduPilot's soaring polar; the rate PIDs are left to each firmware's autotune |
| `make service` | service loads (`tools/service_loads.py`): Campbell diagram of the airframe's modes and the motor on its tail cone against the prop's orders, belly landing (sink rate the wing takes), hand launch, motor mount (torque, gyroscopic, landing), heat (flutter and load factors of a sun-warmed wing) → `service.md` (≈ 1 min) |
| `make holes` | lightening holes of the rib webs (`tools/fem_holes.py`): strength against weight → `holes.md` |
| `make spars` | spar sizing for flutter (`tools/spar_opt.py`): the lightest main / rear rods and end stations that pass strength and keep flutter, divergence and roll reversal above 1.2 × V_D, checked by the engine (`SPAR_ARGS=--apply` writes them) → `spars.md` (≈ 2 min; part of `make report`) |
| `make printtest-page` | the print-test web page: `web/dist/printtest.html` (instructions, STL downloads, bending-shear calculator) |
| `make printtest` / `make printtest-eval` | print-test pieces and procedure → `printtest/`; evaluation of the measurements → `printtest/results.md` |
| `make html` / `make pdf` | only the HTML / the PDF version of the report (needs Node.js; the PDF also Chrome, Chromium or Edge) |
| `make web-test`, `make server-e2e`, `make report-e2e`, `make wizard-e2e`, `make printtest-e2e` | the browser engine against finished desktop STLs and reports; the designer, its report, its wizard with the optimiser and the print-test page in headless Chrome |
| `make renders` | OpenSCAD renders: assembly, exploded view, exploded flap section (≈ 2.5 min each, parallel with `-j`) |
| `make check` | geometry and vase-mode checks of the STLs; fails if a part fails |
| `make check-geometry` | every STL closed, consistently oriented, on the bed and within the build volume; the fit checks of `report.txt` |
| `make check-vase` | every vase part sliced at each layer (`LAYER` = 0.2 mm): one island per layer after shrinking by half the line width; each layer's line standing on the one below: overhangs beyond 45° (unsupported line that is not a short bridge ≤ 9 mm anchored at both ends) and unsupported islands (nothing below) fail the part (`--overhang`, `--bridge-max`) |
| `make test` | what CI runs: `make lint`, the Python smoke test, `make unit`, the local server test, `make golden` (key figures of every design against `tests/golden/*.json`; `make golden-update` after an intended change), `make report-parity` (the browser's report against `make report`'s: the same text for every design), `make flight-check` (the browser's flight, load, carbon rod and hinge estimates against closed forms and the desktop tools' results) and `make engines` (every design's report: the JS engine against a fresh desktop OpenSCAD run) |
| `make unit` | unit tests (pytest, ≈ 30 s): the Python modules (`tests/python/test_*.py`: vortex kernels and the lateral lattice against closed forms and AVL reference values, thin-airfoil terms, the vase-print support model on hand-built meshes, the optimiser's limits and trials, design-file editing, XFOIL scripting and parsing, propulsion, …) and the OpenSCAD library (`tests/scad/test_*.scad`: utilities, planform and lifting-line invariants on two designs, run on the JS engine; `make unit-openscad` also on desktop OpenSCAD). Tests of whole tools are `slow` (an engine or a solver, seconds) or `integration` (minutes: skipped unless `-m integration` or `FW_TEST_INTEGRATION=1`). An OpenSCAD test file includes `tests/scad/testlib.scad` and reports `check(name, ok)` / `check_near(name, got, want, tol)` as `TEST PASS` / `TEST FAIL` echo lines; `tests/test_scad.py` turns them into pytest results (a FAIL, an engine ERROR or WARNING fails the file) |
| `make integration` | whole tools in-process on `designs/wing1000_fin_motor.scad` (≈ 10 min, output to a temporary folder, never `--apply`): `fem_wing`, `aeroelastic`, `flight_checks`, `service_loads`, `fem_holes`, `spar_opt`, and the report chain on a copy of `output/wing1000_fin_motor/report` (`plot_analysis`, `vlm_eval`, `avl_check`, `robustness`, `propulsion`, `fc_params`, `check_parts`, `build_guide`, `make_report`) |
| `make coverage` | the unit and integration tests under coverage (`.coveragerc`): the table by missed lines and `output/coverage/index.html` |
| `make venv` | the Python environment (or pass `PY=/path/to/python`) |
| `make clean` / `clean-reports` / `clean-stl` / `distclean` | remove the design's report / all reports / the STLs / also `.venv` |

Top speed and climb rate need motor data (`motor_kv`, `prop_pitch`, `battery_cells`, `static_thrust`); the defaults in `designs/wing1860_fin_motor.scad` are assumed values.

A single part by hand: `openscad -D 'part="flap"' -D 'side="right"' -o flap_right.stl designs/wing1860_fin_motor.scad`.

### Server protocol

The server (`tools/server.py`, Python standard library, localhost only) speaks plain JSON over HTTP:

| request | does |
|---|---|
| `GET /api/info`, `/api/files`, `/api/designs`, `/api/designs/<name>` | tools found, tasks, the repository's `.scad` sources, the designs, one design's text |
| `PUT /api/designs/<name>` `{text, overwrite}` | save a design (an existing file only with `overwrite`) |
| `POST /api/jobs` `{design, task, args, apply}` | run a task: `run` (the whole run, `tools/pipeline.py`; its state has `progress`, `new`, `result`), `report-txt`, `stl`, `check`, `report`, `all`, `build-guide`, `renders`, `vlm`, `fem`, `propulsion`, `avl`, `xfoil`, `cfd`, `robustness`, `loaded`, `optimize`, `optimize-vlm`, `loaded-shape`, `sweep-corr` |
| `GET /api/jobs/<id>?since=n`, `POST /api/jobs/<id>/cancel` | state, exit code and log lines from n; cancel |
| `GET /api/outputs/<name>`, `GET /out/<name>/<path>` | the files under `output/<name>/` and each file |

### One file per design

Everything of a design is in its `.scad` file, the outputs are derived from it: the
geometry and every parameter, the options of the tools (`optimize_args`, `optimize_vlm_args`, `propulsion_args`:
the command line adds to them), notes for the build instructions (`build_notes`), and designed airfoils - the
optimiser's `--apply` writes them as a generated block into the design file (`// ==== generated: designed airfoils
====`, with the generator parameters, so a rerun starts from them) instead of separate files in `airfoils/`. A
design builds on another by `include <base.scad>`; the library airfoils come from `airfoils/` like the library
code from `lib/`.

## Repository

```
designs/               design files: every parameter of an aircraft (variants include wing1860_fin_motor.scad, the parameter base, and override values)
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
lib/fservo.scad        fuselage servo drive: servo frame, servo pod and bay, the horn's slot in the control surface
lib/sections.scad      the ribbed vase section; root, mid (mid, mid2, ...), flap / outer / wing, tip
lib/controls.scad      elevon and flaperon parts
lib/fuselage.scad      fuselage shape, electronics cavity, keel cut, ledge geometry
lib/hatch.scad         access hatch, flush hatches, magnets
lib/bodyribs.scad      rib grid of the fuselage parts: slits from the cavity, smooth skin
lib/body.scad          side-wall bores and caps, servo bays, body_nose / body_mid / body_tail
lib/tailcone.scad      tail cone (body_end), motor mount, fin
lib/vtail.scad         V-tail (two vase panels and their printed mount)
lib/alignrods.scad     alignment rod channels across the fuselage joints
lib/joiners.scad       spar joiner (halves + base)
lib/fservo_mount.scad  fuselage servos in the cavity: heights, fits, the seats in the wall, servo cradles and their feet, floor sockets, report
lib/winglet.scad       winglets
lib/payload.scad       payload drop bay: dimensions, masses, clearances; lib/dropbay.scad: its geometry and the door
lib/release.scad       payload release: servo, wire, strap mount and the door's latch, with their fit and load checks
lib/cammount.scad      FPV camera mount
lib/estimate.scad      area, MAC, lifting line, NP, CG, mass, L/D, stability derivatives
lib/assembly.scad      assembly and exploded view
lib/exploded_drive.scad  fuselage servo installation view; lib/exploded_flap.scad: the wing servo installation diagram
lib/parts.scad         the wing part table (report, part selection, checks), print placement, print_part()
lib/bom.scad           bill of materials (bought parts) as BOM echo lines
lib/report.scad        OpenSCAD design report (report.txt), one module per subsystem
lib/printtest.scad     print-test geometry (generic; used by printtest/printtest.scad only)
printtest/             the print test: printtest.scad (parameters), generated stl/, README.md, measurements.csv, results.md
airfoils/              airfoil tables and their polars (NeuralFoil), NACA 5-digit generator
tools/                 analysis, report, check and study scripts (see below); a Python package (python -m tools.<name>),
                       tools/fwrun.py runs the external commands and reports failed ones, tools/design_io.py reads a
                       design's values and options and writes results into it, tools/server.py is the local server,
                       tools/build_guide.py writes the build instructions
tests/                 unit tests (python/, scad/: make unit), golden values (tests/golden.mjs, tests/golden/<design>.json),
                       the server's smoke test
.github/workflows/     CI (ci.yml): lint, Python smoke test, golden values, JS engine vs OpenSCAD; pages.yml: on a
                       published release the designer and the print-test page are built and published to GitHub Pages (gh-pages)
web/                   browser designer (make web): OpenSCAD -> JavaScript engine, three.js viewer, optimiser, STL export with
                       OpenSCAD WebAssembly; one self-contained HTML file in web/dist/
output/<design>/       generated: stl/ and report/
docs/                  design notes on the default design (concepts, studies, part details); images/tech_*.svg are drawn by
                       tools/technique_diagrams.py from a real wing part
```

## Parts

Print every part marked *left/right* once as `left` and once as `right`.

| part | material, mode | print orientation | role |
|---|---|---|---|
| `root`, `mid`, `flap`, `tip` (*left/right*) | LW-PLA or PLA, vase | inboard end down | the wing sections, joined by flush sleeve joints (`wing_sections = 3`: no `mid`; large wings: `mid_count` mid sections `mid`, `mid2`, ...); `flap` holds the servo bay, `flap` and `tip` end in the concave hinge face (with flaperons or `elevon_root` all sections do) |
| `wing` (*left/right*) | LW-PLA or PLA, vase | root face down | with `wing_sections = 1` (`wing580_fin_motor_bodyservo`): the whole panel in one part, no wing joints; the elevon is one part along all of it |
| `outer` (*left/right*) | LW-PLA or PLA, vase | inboard end down | with `wing_sections = 2` (`wing1000_fin_motor`): `root` + `outer` replace the four sections above; `outer` holds the servo bay, the hinge face and the closed wingtip (the elevon is then one part, `elevon`) |
| `elevon`, `elevon_tip` (*left/right*) | LW-PLA or PLA, vase | inboard end down | the elevon in two parts (with `elevon_root` on 4 wing sections one part per section: `elevon`, `elevon2`, ..., `elevon_tip`), glued together and aligned by a 2 mm steel pin on the hinge axis across the joint (`elevon_pin`: tubes 25 mm into each part, `elevon_tip`'s opened through its bottom layers; the report checks it clears the hinges); convex nose, hinge slots, horn pad (with `servo_place = "fuselage"`: a slot in `elevon`'s inboard end for the cut servo horn instead) |
| `flaperon`, `flaperon2`, ... (*left/right*) | LW-PLA or PLA, vase | inboard end down | with `flaperon = true`: the inboard control surface, one part per root / mid section, glued together; the first has the slot for the cut servo horn |
| `hinges` | TPU 95A, normal, 100 % infill | flat, groove up | the flat hinges of one wing (print twice) |
| `servo_box`, `servo_cover`, `servo_horn` (*left/right*) | PLA, normal | flat (a `servo_bulge` pod cover, as on `wing1000_fin_motor`: rim down, with supports) | servo tray, flush cover with arm fairing (or a streamlined pod where the wing is too thin for the servo), elevon horn |
| `servo_cradle` (*left/right*) | PLA, normal, 20 % infill | as placed: on its inboard end, the recess open to the top, no support (with a drop bay: flat side down, support under the ear) | with `servo_place = "fuselage"`: a mount with a recess for the servo, which is screwed on by its mounting tabs with its own two screws; servo and cradle slide into the bay of `body_tail`'s pod together until the servo's top sits in its seat in the end wall, a pocket whose lip keeps it from slipping. With a drop bay two M2 self-tapping screws through the cradle's ear hold them in the cavity's ceiling, driven from below through the open door |
| `servo_foot` (*left/right*) | PLA, normal, 50 % infill | as placed: on its flat aft end, no support | holds a `servo_cradle` (not with a drop bay): its dovetail key goes into the cradle's inboard end from above, and two M2 self-tapping screws, one behind the other so that nothing can turn, hold it on the cavity floor straight below the hatch opening |
| `servo_mount` (*left/right*) | PLA, normal | flat top down | pushrod drive (SG90): two rails under the servo's tabs (screwed), joined by a web along the case's inboard side (one U-shaped piece; left and right meet at the centre line); with `servo_slot` its underside is a key that drops into a matching slot in the cavity floor (45° ends), which locates both mounts in X and Y; glued in |
| `body_mid` | LW-PLA or PLA, vase | aft joint face down, ledge up | only with `body_mid_len` > 0: a section between `body_nose` and `body_tail`, for a nose longer than the printer is high; screwed and glued like the other fuselage joint |
| `body_nose`, `body_tail` | LW-PLA or PLA, vase | upright (joint face / base down) | the fuselage around the electronics cavity; `body_tail` carries the joint ledge, the spar channels and the wing root faces. The keel cut (the top centre line's butt joint) is staggered ±`keel_stagger` on alternate layers; two 1 mm alignment rods per joint (`align_rod`) run in channels in the side walls across body_nose \| body_tail \| body_end |
| `hatch_nose`, `hatch_tail` | LW-PLA or PLA, vase | split face down | the flush access hatch: `hatch_nose` (opened often) front hook + magnets; `hatch_tail` (opened rarely) 4 M2 countersunk screws into printed sockets in the seat; its printed hole markers are drilled through (`hatch_screw[1]`); the two are not glued together |
| `cam_mount` (*left/right*) | PLA or PETG, normal | on its cheek (flat outer face down) | with `cam_mount`: the two halves of the FPV camera mount, glued onto `hatch_nose` with the camera between them (M2 side screws: the camera pivots, set the uptilt by hand); drill the camera lead's hole through `hatch_nose` behind it |
| `drop_door` | LW-PLA or PLA, vase | flat aft end down | with `drop_bay`: the flush belly door of the payload bay (pivot plate at its front, magnets at its aft end) |
| `release_mount` | PLA, normal, 4 walls | flat plate down, supports under the servo's ledges | with `drop_bay` and `drop_release`: screwed under `joiner_base`; holds the release servo (SG90), two saddles the strap pulls the bottle against, and the lugs the release wire runs through |
| `drop_latch` | PLA, normal, 100 % infill | flat outboard face down | post glued onto `drop_door`; the release wire runs into its hole and locks the door in flight |
| `body_end` | LW-PLA or PLA, vase (gliders: bottom layers ≥ 3, brim 5 mm) | round end down (gliders: the blunt tip's flat end, `tail_tip_d`) | tail cone to the motor, with the fin's pocket; gliders (`motor = false`): the cone closes in a tail tip blunted to a flat print base, joined by a 45° arc (`tail_tip_round`); its cavity runs down to that base as a small vent (`tail_vent_d`, 4 mm), so the cavity wall starts on the bed instead of in mid-air (tape over the vent if you like) |
| `fin` | LW-PLA or PLA, vase | on its flat root | glued into the pocket in the tail (about 12 mm deep, deeper where the tail falls away steeply and at least 3 mm everywhere along its floor: it holds the fin upright and in line; the report's `fin` line gives the depths) |
| `vtail` (*left/right*: the same part) | LW-PLA or PLA, vase | on its flat root | with `v_tail = true` (in the fin's place): a fixed tail panel, NACA 0008 with the fin's diagonal ribs; glued into `vtail_mount` |
| `vtail_mount` | PLA or PETG, normal, 3 perimeters | tab down | the V-tail's root: a tab that fits the pocket the fin would have, and a socket for each panel at its angle (`vt_dihedral`) and incidence (`vt_inc`) |
| `winglet_root` (*left/right*) | LW-PLA or PLA, vase, bottom layers 0 | root face down | with `winglet = true`: the stub (wing rib grid, tubes for both spar rods) and the first half of the bend (the stub's rib grid and nose box continued through it, bent with the shell); its inset end slides into the outer section's tip sleeve and onto the rods; C sleeve + full aft section on top |
| `winglet` (*left/right*) | LW-PLA or PLA, vase, bottom layers ≥ 3 | flat tip down | the second half of the bend and the winglet (the winglet's diagonal rib grid from the tip through the bend); its inset neck slides into `winglet_root`'s sleeve, the aft part butts against it (glue fills the small chamfer groove there) |
| `motor_mount` | PETG, normal | firewall disc down | firewall disc with heat-set inserts, glued into the cone |
| `joiner` (*left/right*) | PLA, normal, 4 walls | flat top down | one half of the spar joiner: the main and rear sleeve from the centre line to the side wall, top plate and ribs, feet and two screw bosses over `joiner_base`; with a drop bay, the sleeves' outer ends stand on the cavity floor with a foot each (`joiner_pad` long; glue them well, they carry the wing's load into the fuselage); goes in through the hatch on edge |
| `joiner_base` | PLA, normal, 4 walls | flat top down | joins the two halves: a plate on the cavity floor (with a drop bay: hanging under the sleeves), `hatch_w` − 2 wide so it goes in flat through the hatch; a ridge on its underside seats in a V-groove along the floor's centre line (locates it in Y; the ring grooves locate the halves in X); the halves' feet are glued onto it and held by 4 M2 self-tapping screws (length in the bill of materials) |
| `joiner_collar` (*left/right*) | PLA, solid | standing on the faces that go against the root face plates | a main and a rear collar per side: each fills its rod's hole through the side wall, carries the rod there and ends in the cavity as a socket, open at the top, that the joiner half's sleeve sits in |

Sizes, print heights, footprints and masses of every part are in the design's report (*Parts and checks*, *Weights and balance*). The **bought parts** (carbon rods with cut lengths, pushrods, servos, screws, magnets, motor and electronics) are in each report's *Bill of materials* (section 8), generated from the design (`lib/bom.scad`).

## Print test (temperature, flow, line width, layer height)

Step-by-step instructions with illustrations: **[docs/print-test.md](docs/print-test.md)**, or as a web page with the STL files and a calculator:
**[printtest.html](https://b-scholz.github.io/FlyingWing/printtest.html)** (published with each release; `make printtest-page` builds `web/dist/printtest.html`).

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
| `test_beam_l*`, `rig_*` | the bending-shear test: `E`, `G` and the strengths `st_z`, `tau` of the printed skin for the FEM (`printtest/beam.csv` → `material.json`) |

Fill in the measurements and run `make printtest-eval`: `printtest/results.md` gives the temperature, flow, width and layer
height to print with and the parameters for the design files (`line_width`, `bridge_h`, `rho_wing`, `spar_clearance`,
`slit_w`, `rib_taper_angle`).

## Slicer settings (vase / spiral mode)

* 0.4 mm nozzle, 0.2–0.25 mm layers. Line width: `line_width` for the wing parts, `body_lw` for the fuselage parts (they must match the slicer).
* **Bambu Studio:** the web app's *Print* step (with a Bambu Lab printer set as the design's *Printer*; choose the model there) or `make plates DESIGN=... [PRINTER="P1S"]` writes `<design>_bambu.3mf`: open it and slice. Every LW-PLA part is alone on a plate in spiral vase mode, with brim, skirt, line width, bottom layers and slit settings; the PLA parts share plates, TPU hinges and the PETG motor mount have their own. Printers: X1 Carbon, X1, X1E, P1S, P1P, P2S, A1, A1 mini, A2L, H2S, H2D, H2C, X2D (0.4 mm nozzle). Filament 1 is Bambu PLA Aero: with another LW-PLA choose your own filament there. TPU 95A does not run through the AMS.
* **PrusaSlicer (2.9 or later):** the web app's *Print* step with a Prusa printer set as the design's *Printer*, or `make plates DESIGN=... PRINTER="MK4S"`. PrusaSlicer has one filament and one vase setting per project, so there is one `.3mf` per material: `_lwpla` (one part per bed, at most 9 beds, then `_lwpla_2`, ...), `_pla`, `_tpu`, `_petg`. Printers: MK4S, MK4, MK3.9S, MK3.5, MK3S / MK3S+, CORE One, CORE One L, XL (one tool), MINI (0.4 mm nozzle; MK4S and CORE One with the high-flow or the standard one). PrusaSlicer has no preset for LW-PLA: the project starts from Generic PLA with 220 °C and a flow of 0.6, set your filament's own values. The parts of a design for a 256 mm bed are too high for the MK3 and MK4: choose the printer's build volume in the design first.
* The other points here are for other slicers.
* The parts are solids with 0.05 mm slits (0.02 mm at the spar tubes): turn off "close holes" and set "slice gap closing radius" to **0**, so the slicer keeps the slits. (0.01 already closes the tubes' slits: they come out as loose arcs.)
* LW-PLA parts: brim 5 mm and a skirt; one wall, no infill, no top layers; elephant foot compensation 0, "detect thin walls" off, wall generator *classic*.
* Bottom layers as given in the part notes of `docs/design-notes.md` (0 for sections that slide into a sleeve, 2–4 otherwise).
* Long parts may need to be turned 45° on the bed; `make check-geometry` reports how each part fits.

## Assembly

1. **Wing halves:** run the servo extension through `flap` → `mid` → `root`; glue each section's inset end into the sleeve of the next with 30-min epoxy, with the carbon spars inside for alignment; cure flat.
2. **Fuselage:** cut the hole covers at the root faces off flush. Build the joiner inside `body_tail` through the hatch slot: glue `joiner_base` onto the cavity floor (with a drop bay: hold it under the halves); lower each half on edge through the slot, turn it flat and slide it outboard onto the base until its sleeve end sits against the side wall with its ridges in the grooves (in the socket of its `joiner_collar`, if your design has them: push and glue the collars into the rod holes from inside first, the sockets' open side up); glue the feet, the centre butt and the sleeve ends, drive the 4 M2 screws through the bosses into the base, then push the spars in from the root faces to align the sleeves before the epoxy cures. Fit the electronics, then `body_nose` over `body_tail`'s ledge (glue the two 1 mm alignment rods into one part first; they slide into the other's channels) and screw the joint.
3. **Wings to fuselage:** glue the root faces against the fuselage side faces with the spars in the joiner.
4. **Elevons:** glue `elevon_tip` into `elevon` on a flat surface; glue the TPU hinges into the slots of `flap` and `tip`, then into the elevon (no glue on the flex zone); check free travel. Glue `servo_box` into the bay, fit the servo and screw on `servo_cover`; glue `servo_horn` onto the horn pad and connect the pushrod. With the servos in the fuselage (`servo_place = "fuselage"`) they turn the elevon or flaperon directly, there is no rod: screw each servo into its `servo_cradle` by its mounting tabs, slide both together into the bay in `body_tail` until the servo's top sits in its seat in the end wall, push the key of each `servo_foot` down into the end of its cradle and drive the foot's two screws straight down through the hatch (before the joiner goes in); cut the stock horn to the root profile of the control surface, screw it onto the servo and glue it into the slot in the inboard end when the wing goes on. The build instructions of your design have the sizes.
5. **Tail:** glue `body_end` into the base of `body_tail`; push the `fin` into its pocket down to the floor and glue it (V-tail: glue the two `vtail` panels into `vtail_mount`, then the mount into the pocket, down to its floor: it sets the tail's incidence); glue `motor_mount` (with heat-set inserts and the motor wires through it) into the cone's end (the slot in its plug over the fin's pocket); fit the motor and a folding prop.
6. **FPV camera** (`cam_mount`, `wing1000_fin_winglet_motor_fpv`): screw the camera between the two `cam_mount` halves (M2, its side holes), glue the halves onto `hatch_nose` at the report's X; drill a hole for the lead through the hatch just behind the mount and fit a connector so the hatch stays removable.
7. **Drop bay** (`drop_bay`, `wing2200_winglet_motor_sar`): glue the magnets into the slot's seat and the `drop_door`'s flange (mind the polarity). Screw `release_mount` with its servo under `joiner_base` and glue `drop_latch` onto the door: one servo pulls one spring-steel wire, first out of the door's latch, then out of the ring of the strap round the bottle. It has three positions: LOCKED (flight), LOADING (the door opens, the strap still holds) and RELEASED; the build instructions of your design describe the loading. (`drop_release = false`: mount your own release.) Fit the door: slide it in from below `drop_hook[0]/2` aft of its seat, push it forward so its pivot plate rests on the floor beside the slot's narrow front, swing the aft end up until the magnets catch. Load the bottle through the open door with the strap on the pin, then close the door; test the release on the ground (the bottle must push the door open).
8. **Balance:** put the battery into its bay and set the CG to the value in the report (*Weights and balance*), with nose weight if the report asks for it; start with neutral elevons. Close the hatch.
9. **Hand launch** level, holding the fuselage just ahead of the CG.

## Making a variant

* All geometry, aerodynamic and mass inputs are in the Customizer sections of `designs/wing1860_fin_motor.scad`; the library holds no values.
* A variant is a new file in `designs/` that includes `wing1860_fin_motor.scad` and overrides single values (the last assignment wins, every derived value follows):
  ```scad
  include <wing1860_fin_motor.scad>
  sweep = 18;
  ```
  `make -j8 reports` then builds and reports it next to the others (`output/<variant>/`).
* Tools for design studies:
  * `tools/airfoil_gen.py`: designed airfoils - a library airfoil reshaped (thickness, added camber and its position, added or removed reflex), its polar by NeuralFoil exactly as for the library; the optimiser's airfoil variables.
  * `tools/optimize_wing.py`: designs the airfoil of every station (`tools/airfoil_gen.py`, starting from the design's own airfoils; reflex rule: nearly none at the root, ≤ 0.1 % chord, non-decreasing outboard, the tip ≥ 0.3 % more - `--reflex-root-max`, `--reflex-tip-gain`; `--apply` writes the result into the design file, the designed airfoils as a generated block in it; `--library-airfoils` picks library airfoils instead) and optimises sweep and the spanwise load for the best trimmed L/D under stability and structural constraints. The load is not tied to the Prandtl bell: its variables are the sine-series coefficients A3/A1, A5/A1, A7/A1 of the lift at `cl_design` (the design parameter `load_shape`; elliptic = 0, the bell = A3/A1 −1/3), and the twist follows from them by the inverse lifting line (`lib/planform.scad`). The constraints decide how far the load moves from the bell toward the elliptic optimum: yaw in a steady roll (`--yaw-min`, adverse-yaw limit), Cn_β > 0, a neutral spiral and Cl_β ≤ −0.02 within 5° of dihedral, root-first stall at CL ≥ 0.85, and elevon trim ≤ 4° at a static margin of 8–15 %. It starts from the design's own values and from the load its twist gives; `--prandtl` restores the washout + Prandtl-polynomial variables. With `--chord-stations`, `--sweep-stations` and `--twist-stations` it also shapes the planform station by station: a chord multiplier, a curved (bird-like) quarter-chord line and added twist at chosen span stations, blended smoothly (the design's `chord_stations`, `sweep_stations`, `twist_stations`; the carbon spars stay straight and must stay inside the section along their whole length, the planform slopes printable). It evaluates candidates with the JS engine of the browser designer (`web/cli.mjs`, ~20× faster than OpenSCAD, same results) when Node.js is installed (`--engine openscad` for desktop OpenSCAD); an infeasible start is walked towards feasibility.
  * `tools/optimize_vlm.py` (AeroSandbox VLM + NeuralFoil, `tools/vlm_eval.py` per candidate): the multi-point optimiser. It starts from the design (designed airfoils with their parameters) and maximises the weighted mean trimmed L/D (or sink, `--objective sink`) over several CL points (`--cl-points 0.25,design,0.6 --cl-weights 1,2,1`), each trimmed with the outboard elevons and, on designs with flaperons, with the best inboard camber-flap setting per point (`--flaps`); the load stays between the bell and the elliptic (`--load-bounds -0.3333,0`); it designs each station's airfoil (`--turbulators` also places a turbulator strip: forced transition, NeuralFoil `xtr_upper`, listed in the build instructions); `--tip-margin 0.1` requires a tip-stall margin. Otherwise it is the same search judged by the vortex-lattice analysis (`tools/vlm_wing.py`, which models winglets as lifting surfaces: induced drag in a non-planar Trefftz plane) instead of the lifting line, incl. dihedral and, on winglet designs, the winglets' toe, cant and height (`--vars wl_toe,wl_cant,wl_h`), on fin designs the fin size (`--vars fin`, `--fin-scale`); the Dutch roll must keep ζ ≥ `--dr-zeta` 0.08 and ζω ≥ `--dr-zwn` 0.15 rad/s on the derivatives of our own lateral lattice (`--dr-model py`, `tools/vlm_lat.py`: AVL's vortex-lattice model in numpy, within 1 % of AVL on every design, `docs/lateral-vlm-validation.md`; `avl` uses AVL itself, `vlm` the AeroSandbox VLM, which misses the chordwise-leg forces and about half of Cl_β; a start below them is held to no worse, `--dr-walk` walks it towards them); `--objective endurance` / `range` judge the powered endurance (min) or range (km) on the design's own motor, prop and battery (`tools/propulsion.py`); `--robust "ncrit=5,12;cg=3"` puts the robustness cases into the objective (`--robust-mode mean` or `worst`), each of which must still trim the design point; use it to confirm or replace a lifting-line optimum (the two disagree on the neutral point and on the elevon trim). Both take `--design` and `--stations`.
  * `tools/stability_study.py`: tabulates L/D, static margin, trim and stability derivatives for parameter variants.
  * `tools/airfoil_study.py`: ranks airfoils or root/tip pairs by L/D and structural fit.
  * `tools/airfoil_import.py coords.dat --name NAME --source URL`: a new airfoil from a coordinate file (Selig or Lednicer format; sparse files are spline-resampled) → `airfoils/<name>.scad`; then `tools/airfoil_polar.py airfoils/<name>.scad`: its polar table (NeuralFoil).
  * Airfoils in `airfoils/`: MH 45, MH 49, MH 60, MH 61, MH 62, MH 64, MH 78, MH 80 – 84, HS 520, HS 522, HS 525, HS 526, HS 3.0/8.0B, HS 3.0/9.0B, HS 3.4/12B, EH 1.5/9, EH 2.0/10, EH 3.0/12, S5010, S5020, TL 54, TL 55, TL 56, RS 004a, RS 005a (+ 2 % camber variant), Sipkill 1.7/10B, E182, E184, E186, E230, E325 (swept flying-wing and tailless sections), the reflexed plank-wing sections Phoenix, CJ-5 (and Siegmann's smoothed CJ-5sm), JWL-065 and JWL-097, the symmetric RS 005a 8 % (fins, winglets), Eppler E387 (classic, not reflexed), and NACA 5-digit sections (`naca5.scad`).
  * `tools/vlm_wing.py`, `tools/plot_analysis.py`, `tools/check_parts.py`, `tools/make_report.py`: the analysis, diagram, check and report steps that `make` runs.
  * `tools/vase_check.py <part> z1 z2 …`: checks single print heights of a part directly in OpenSCAD.
  * `tools/check_deps.py` (`make lint`): keeps the library layered (no `lib/*.scad` file uses a name defined in a later one); `--graph` prints every file's dependencies.

How the default design works and why (fuselage cavity, hinges, joints, spars, servo installation, the sweep / washout / airfoil studies): [docs/design-notes.md](docs/design-notes.md).

## License

FlyingWing is free software: GNU General Public License, version 3 or (at your option) any later version
([LICENSE](LICENSE), `SPDX-License-Identifier: GPL-3.0-or-later` at the top of every OpenSCAD and Python file outside `airfoils/`;
`tools/license_headers.py` adds the header to new files, `make lint` checks it).

* `tools/vlm_lat.py` ports parts of AVL 3.40 (Mark Drela, Harold Youngren; GPL version 2 or later).
* The browser designer (`web/dist/flyingwing.html`) bundles OpenSCAD compiled to WebAssembly (`openscad-wasm`, GPL) and
  three.js (MIT).
* `web/src/bambu_profiles.json` holds the printer, print and filament settings of Bambu Studio's own presets (AGPL-3.0), read by `tools/bambu_profiles.py`; `web/src/prusa_profiles.json` those of PrusaSlicer (AGPL-3.0), read by `tools/prusa_profiles.py`.
* The Python tools use AeroSandbox and NeuralFoil (MIT), numpy, scipy, matplotlib, shapely, Pillow and PyNiteFEA
  (permissive licenses); AVL and XFOIL (GPL) are downloaded, built and run as separate programs, not distributed here;
  so are OpenFOAM (GPL), Gmsh (GPL, through its Python package) and, on Windows, Microsoft MPI (its license is put beside it).
* The airfoil files in `airfoils/` carry no license header: the coordinates are the named authors' data (UIUC Airfoil
  Coordinates Database, aerodesign.de, Martin Hepperle and others, as stated in each file) and keep their terms.
* STL files, reports and build instructions generated with FlyingWing are program output and not covered by the GPL
  (unless they contain parts of the source).
