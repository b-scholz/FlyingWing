# CFD polars and flow films: OpenFOAM, and why not SU2

`make cfd DESIGN=designs/<name>.scad` computes polars of the whole aircraft from a steady Navier-Stokes solution (RANS) and writes `output/<name>/report/cfd.md`. This page says what the calculation does, how the solver was chosen, and how far the numbers can be trusted.

```sh
make cfd-install                                                         # once: OpenFOAM and Gmsh (or: python tools/install_openfoam.py)
make cfd DESIGN=designs/wing1000_fin_motor.scad                          # about 15 minutes on a 14-core computer
make cfd DESIGN=designs/wing1000_fin_motor.scad CFD_ARGS="--level coarse"   # about 9 minutes
```

In the designer: **Optimise**, **Thorough**, the boxes *OpenFOAM polars* and *Film the stall*. From a terminal without `make`: `python tools/pipeline.py designs/<name>.scad --cfd --films`. A stopped `make cfd` goes on where it was. Nothing else in the project needs OpenFOAM: without it the task is skipped.

## Installation

The launchers of the local server install OpenFOAM the first time (`--no-openfoam`: not); `python tools/install_openfoam.py` does it later. Everything goes into `.tools/` and `.venv`, nothing needs administrator rights, and every download is checked against a SHA-256 written in the script.

| system | what | download / disk |
|---|---|---|
| macOS, Apple silicon | OpenFOAM v2606, the app of [gerlero/openfoam-app](https://github.com/gerlero/openfoam-app) | 260 MB / 1.3 GB |
| Linux, x86-64 | OpenFOAM v2412 and Gmsh from [conda-forge](https://conda-forge.org/), set up by micromamba | 400 MB / 1.8 GB |
| Windows, x86-64 | OpenFOAM v2606, unpacked from [OpenCFD's Windows package](https://www.openfoam.com/download/install-binary-windows-mingw.php) without running it; Microsoft MPI from conda-forge | 215 MB / 0.7 GB |
| Intel Mac, ARM Linux, ARM Windows | nothing ready-made; an OpenFOAM you installed yourself is found (`OPENFOAM=` its start script or folder) | |

If MPI does not work on a computer, the solver runs on one core and takes hours.

## Lifting line, vortex lattice, OpenFOAM

The report (chapter 4) and the result card show the polars of all three, trimmed and about the same CG.

| | Lifting line | Vortex lattice (VLM) | OpenFOAM |
|---|---|---|---|
| used for | the browser's figures, the *Quick* optimiser | the *Thorough* optimiser, trim, CG, stability, loads | a check of the finished design |
| the wing is | one line of lift with the airfoils' polars | a sheet of vortex panels with its true sweep and twist | the real surface, with fuselage, elevons, winglets, fin or V-tail |
| profile drag | airfoil polars (NeuralFoil) | airfoil polars (NeuralFoil) | computed; too high at high lift |
| neutral point | rough on a swept wing | good for the wing | with the fuselage's share |
| time | under a second | about a minute | 10 to 30 minutes |

## What is computed

| | |
|---|---|
| Geometry | the outer surface from the library's own functions: fuselage with the servo bulges, tail cone, wing in its 1 g shape, elevons deflected, winglets, fin or V-tail. Half the aircraft, with a symmetry plane |
| Mesh | 28 layers of cells from the surface outwards, the first 0.02 mm high (y+ below 1), then tetrahedra to a far field 10 spans away. Coarse, medium and fine: about 0.3, 0.5 and 0.9 million cells for a 1 m wing |
| Equations | `simpleFoam`: steady, incompressible; k-ω SST with the Langtry-Menter γ-Re_θ transition model (`kOmegaSSTLM`), free-stream turbulence 0.1 %, second-order convection |
| Points | five angles with the elevons at 0°, three at a second setting, each at the speed of 1 g flight |
| Results | lift, drag by part, moment; the trimmed polar between the two elevon settings; the neutral point from dCm/dCL; pressure and friction on the surface |

Not in the model: motor and propeller, hinge gaps, pushrods and horns, hatch joints, print roughness, a glider's rounded tail tip. Where a servo box stands proud of the wing at the root face, its step is eased over 1.6 times its height.

## OpenFOAM or SU2?

Both have the transition model these aircraft need: at Re 50 000 to 300 000 the flow is laminar over much of the chord and separates in bubbles. They were compared on the Eppler 387 airfoil, a standard case for this range, with the **same mesh and the same turbulence and transition model**, against the wind tunnel of the University of Illinois ([UIUC low-speed airfoil tests](https://m-selig.ae.illinois.edu/uiuc_lsat.html), volume 5). XFOIL and NeuralFoil, which the rest of this project uses, are there for comparison.

Drag coefficient at Re 200 000:

| angle | wind tunnel | OpenFOAM medium / fine | SU2 medium / fine | XFOIL | NeuralFoil |
|---:|---:|---:|---:|---:|---:|
| 0° | 0.0106 | 0.0123 / - | 0.0125 / - | 0.0100 | 0.0098 |
| 2° | 0.0118 | 0.0126 / 0.0138 | 0.0135 / 0.0126 | 0.0113 | 0.0110 |
| 4° | 0.0135 | 0.0148 / - | 0.0175 / - | 0.0124 | 0.0123 |
| 6° | 0.0140 | 0.0191 / 0.0174 | 0.0258 / 0.0211 | 0.0126 | 0.0130 |
| 8° | 0.0167 | 0.0290 / 0.0231 | 0.0463 / - | 0.0230 | 0.0191 |

Drag coefficient at Re 100 000:

| angle | wind tunnel | OpenFOAM medium / fine | SU2 medium / fine | XFOIL | NeuralFoil |
|---:|---:|---:|---:|---:|---:|
| 0° | 0.0206 | 0.0204 / - | 0.0182 / - | 0.0160 | 0.0155 |
| 2° | 0.0257 | 0.0214 / 0.0197 | 0.0200 / - | 0.0191 | 0.0180 |
| 4° | 0.0273 | 0.0217 / - | 0.0256 / - | 0.0225 | 0.0205 |
| 6° | 0.0209 | 0.0276 / 0.0269 | 0.0438 / 0.0345 | 0.0195 | 0.0213 |
| 8° | 0.0207 | 0.0435 / 0.0382 | 0.0586 / - | 0.0237 | 0.0209 |

Lift coefficient at Re 200 000:

| angle | wind tunnel | OpenFOAM medium / fine | SU2 medium |
|---:|---:|---:|---:|
| 0° | 0.362 | 0.382 / - | 0.365 |
| 2° | 0.565 | 0.601 / 0.594 | 0.580 |
| 4° | 0.768 | 0.822 / - | 0.785 |
| 6° | 0.970 | 1.030 / 1.021 | 0.956 |
| 8° | 1.147 | 1.181 / 1.198 | 1.043 |

What decided it:

* **Drag on an affordable mesh.** On the same mesh OpenFOAM is closer in 9 of the 10 points, clearly so from 6° on. SU2 needs a limiter to stay stable with second-order convection here, and the limiter smears the suction peak; on a finer mesh the gap narrows. SU2 is a little closer in lift up to 6°.
* **It runs well on a Mac.** OpenFOAM comes as a native Apple-silicon app; SU2's macOS release is for Intel processors only.
* **The cost per step is about the same.**

This is one airfoil at two Reynolds numbers, with our settings. It is not a verdict on the codes: SU2's own [transition validation](https://su2code.github.io/vandv/LM_transition/) gets good agreement on the same airfoil, and OpenFOAM studies of the E387 exist too ([Fluids 2025, 10(9), 230](https://www.mdpi.com/2311-5521/10/9/230)). We found no published comparison of the two below Re 200 000.

**Neither beats XFOIL or NeuralFoil for the drag of a plain airfoil in this range.** What the Navier-Stokes solution adds is the rest of the aircraft: the fuselage's lift and wake, the corners between wing, fuselage and fin, the winglets' interference, separation in three dimensions.

## How much the mesh matters

`wing1000_fin_motor`, elevons at 0°, lift and drag coefficient:

| angle | coarse, 0.31 M cells | medium, 0.52 M | fine, 0.93 M | VLM |
|---:|---:|---:|---:|---:|
| 3.1° | 0.155 / 0.0236 | 0.157 / 0.0225 | 0.157 / 0.0215 | 0.120 / 0.0198 |
| 5.0° | 0.328 / 0.0317 | 0.327 / 0.0311 | 0.331 / 0.0296 | 0.280 / 0.0260 |
| 7.0° | 0.470 / 0.0455 | 0.470 / 0.0437 | 0.489 / 0.0410 | 0.440 / 0.0346 |
| 9.2° | 0.598 / 0.0676 | 0.630 / 0.0640 | 0.647 / 0.0580 | 0.620 / 0.0475 |
| 11.2° | 0.679 / 0.0992 | 0.738 / 0.0901 | 0.775 / 0.0796 | 0.780 / 0.0673 |
| static margin | 13.7 % | 12.3 % | 12.1 % | 8.6 % |
| time, 10 fast cores | 9 min, with trim | 15 min, with trim | under 30 min, without trim | 1 min |

The drag still falls with a finer mesh, by 5 to 7 % from medium to fine in cruise and by 10 to 13 % near the stall, and the lift near the stall still rises: read a polar of the coarse or medium mesh as a little pessimistic. The neutral point of the whole aircraft lies 4 mm further back than the VLM's on the medium mesh, 4 mm on the fine one.

Computed in parts, one per processor core. No part's border may cut a stack of boundary-layer cells: these cells are up to a thousand times longer than high, and a case that runs well in 5 parts diverged in 10 when a border did. `decomposePar` therefore keeps every stack whole (the face zone `stacked`).

## Films of the turbulent flow

The polars are steady solutions: nothing moves in them. `tools/cfd_flow.py` computes the flow in time at two high angles of attack (4° and 9° beyond the VLM's stall, or `--alpha 12,17`) and writes `flow_<angle>deg.gif`.

| | |
|---|---|
| Equations | `pimpleFoam` with k-ω SST DDES, a detached-eddy simulation: the attached boundary layers are modelled, the large eddies of the separated flow are computed |
| Mesh | as for the polars, with finer cells above and behind the wing |
| Time | steps of 0.01 mean chords of flow; 5 chords to shake off the start, 4 chords of film in 48 pictures |
| Pictures | surfaces of equal vortex strength (Q criterion) coloured by the speed along the flight path (blue: the flow comes back, red: faster than the aircraft), and the speed in three sections of the wing |

Read them as a picture of where and how the flow separates, not as a measurement: one half of the aircraft is computed and mirrored, so left and right shed their eddies together; the boundary layers are turbulent from the nose on, without laminar bubbles; eddies smaller than a few millimetres are modelled; and 4 chords are too short for a good mean of lift and drag.
