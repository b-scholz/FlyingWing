# Print test: finding the print parameters

The airframe is printed in **spiral vase mode** from **LW-PLA** (foaming PLA). The slicer settings decide the weight
and the strength of every part, and three of them are worth measuring rather than guessing: the **nozzle temperature**,
the **flow**, the **extrusion width** and the **layer height**. This document explains the test pieces, how to print
and measure them, and how the results turn into slicer settings and design parameters. A last test, bending and shear,
measures the stiffness and strength of your LW-PLA for the structural analysis (FEM).

The same instructions with the STL files to download and a calculator for the last test:
**[b-scholz.github.io/FlyingWing/printtest.html](https://b-scholz.github.io/FlyingWing/printtest.html)** (published with each release; `make
printtest-page` builds it as `web/dist/printtest.html`).

<!-- page: download all -->

The test is **generic**: it does not belong to an aircraft design. Its parameters are in
[`printtest/printtest.scad`](../printtest/printtest.scad) (temperatures, widths, rods, clearances, slits, angles); the
results are the settings and parameters that every design file then uses.

Three things matter for LW-PLA in these airframes:

* **Foaming.** The hotter the nozzle, the more the filament foams: the bead grows (up to ~2.5× at 270 °C for eSUN
  LW-PLA) and the part gets lighter. The flow must come down by the same factor, or the walls get thick, the slits
  close and the bores get tight.
* **Adhesion between the layers.** The wing sections print standing on their root face, so spanwise bending pulls
  *across* the layers. Too cold, or too much foam, and the skin splits along a layer line.
* **Adhesion where two lines touch.** Every rib web, tube wall and sleeve is two vase lines side by side across a
  0.05 mm slit. They must fuse into one wall; if they don't, the ribs and spar tubes are just loose lines.

![The test pieces](images/printtest_pieces.png)

## What you need

* the test STLs: `make printtest` writes them to `printtest/stl/`, together with a generated `printtest/README.md`
  (the band table and layer numbers) and `printtest/measurements.csv`;
* a scale reading **0.01 g** (for the coupons) and a **kitchen scale** reading 1 g (for the crush test);
* **calipers**, a **blunt 5 mm rod** (a drill shank, back end), a **knife** and a **needle**;
* the **carbon rods** of your designs (e.g. 4 mm and 2 mm for the 1 m wings, 10 and 5 mm for the 3 m wing), to try
  in their fit combs;
* for the bending-shear test: a clamp, epoxy or CA glue, thread, and **weights** up to about 1 kg (a bag filled with water or
  sand on the scale will do).

## The test section

Every test piece is built like a slice of the wing, so the test exercises exactly what the airframe needs:

![The test section](images/printtest_section.png)

* the **single skin** (one vase line) — its thickness with calipers tells how much the bead foamed;
* **rib webs** — 0.05 mm slits from both skins, along which the vase line folds in and back out: two lines that must
  fuse (right);
* the **rod tubes** (4 and 2 mm rods, `pt_section_rods`) — an annular slit around the bore, slit to both skins, the
  same construction as the wing's spar tubes;
* the **mid band** — the slits stop short of the centre line, so every layer stays one closed loop (vase mode can only
  print one loop per layer).

| piece | size (mm) | tests | decides |
|---|---|---|---|
| `test_tower` | 56 × 18 × 70 | 7 bands, 270 → 210 °C | temperature (foaming, layer adhesion, fusion) |
| `test_coupon_lw040` … `lw060` | 56 × 18 × 25 | extrusion width 0.40 … 0.60 mm (tubes and band follow the width) | width, flow, layer height; `rho_wing` (0.60: `body_lw`, `rho_body`) |
| `test_fit_d1.5` … `test_fit_d10` | one comb per rod (`pt_rods`), e.g. 50 × 9 × 15 for 4 mm | bores at clearance 0.1 … 0.5 mm, left to right | `spar_clearance` |
| `test_slits` | 48 × 14 × 15 | slit width 0.02 … 0.2 mm, left to right | `slit_w`, the slicer's gap closing radius |
| `test_overhang` | 66 × 14 × 40 | aft wall leaning 30 / 40 / 45 / 50°, bottom up | how far a foamed wall can lean |
| `test_beam_l60`, `test_beam_l160` | tube, ⌀ 16.4 × 84 / 184 | bending and twist, stiffness and strength | the FEM's `E`, `G`, `st_z`, `tau` |
| `rig_root`, `rig_bar` | 30 × 16 × 72, 216 × 16 × 20 | (the test's end fittings, plain PLA) | |

## Workflow

![Workflow](images/printtest_workflow.png)

### 0  Slicer baseline (every piece)

| setting | value | why |
|---|---|---|
| spiral vase | **on** | the parts are designed for it |
| bottom / top layers | **0 / 0** | like the wing sections; the coupon's mass is then the extruded line alone |
| layer height | 0.2 mm (step 2 also tries 0.15 and 0.25) | |
| line width (outer wall, first layer) | 0.45 mm (`pt_line_width`); the coupons their own | |
| **slice gap closing radius** | **0** | Orca / Bambu Studio default 0.049 mm closes the 0.05 mm slits: ribs and tubes vanish; 0.01 mm still closes the tubes' 0.02 mm slits |
| detect thin walls / ironing / fuzzy skin | off | |
| several pieces on a plate | print sequence *by object* | vase mode prints one object at a time |

Check each piece in the **slicer preview** before printing: the slits must show as the line folding in and back out.
If a slit is missing, set the gap closing radius to 0.

### 1  Temperature tower

<!-- page: download test_tower -->

![Temperature tower: bands, G-code and measurements](images/printtest_tower.png)

**Print** `test_tower.stl` at **flow 0.5** and 0.45 mm width. The nozzle temperature changes at the start of each
band: in the slicer preview, move the layer slider to the band's first layer, right-click and choose *Add custom G-code*:

| band | Z (mm) | temperature | insert at (0.2 mm layers) | G-code |
|---|---|---|---|---|
| 1 | 0 – 10 | 270 °C | start temperature | `M104 S270` |
| 2 | 10 – 20 | 260 °C | layer 51 | `M104 S260` |
| 3 | 20 – 30 | 250 °C | layer 101 | `M104 S250` |
| 4 | 30 – 40 | 240 °C | layer 151 | `M104 S240` |
| 5 | 40 – 50 | 230 °C | layer 201 | `M104 S230` |
| 6 | 50 – 60 | 220 °C | layer 251 | `M104 S220` |
| 7 | 60 – 70 | 210 °C | layer 301 | `M104 S210` |

(The generated `printtest/README.md` lists the layers for the band height `pt_band_h`; a 0.4 mm groove marks each
band on the part.)

**Measure** each band in its middle (enter one row per band in `measurements.csv`):

1. `skin_mm` — skin thickness with calipers on both flat sides, averaged → the foaming;
2. `crush_g` — lay the tower on its flat side on the kitchen scale and press the middle of the band with the blunt rod
   until the skin cracks; note the peak reading;
3. `crack` — `across` if the skin broke across the layers, `layer` if it split along a layer line (weak layer adhesion);
4. `rib_fused` — cut the band open: can the two lines of a rib web or tube wall be parted with a needle? `y` = one wall,
   `n` = two loose lines;
5. `surface` — 1 (rough, blobs, gaps) … 5 (smooth); stringing and zits under `notes`.

**What to expect.** At one fixed flow the bead changes with the temperature:

![Bead shapes](images/printtest_beads.png)

The hot bands come out thick and rough, the cold ones thin and gappy — that is the point: each band's skin thickness
gives its **expansion** E = skin / (flow × width), and with it the flow that prints the bead at its nominal width,
1 / E, and the printed density:

![Foaming, flow and density over temperature (illustrative)](images/printtest_foam.png)

*The curves are an illustration of the shape, not measurements; the tower measures your filament.*

The cold bands are **under-extruded** at flow 0.5. Ribs that don't fuse there may be the flow's fault, not the
temperature's: if the coldest usable band is in doubt, print the tower again at a higher flow and compare.

### 2  Coupons: extrusion width, flow, layer height

<!-- page: download test_coupon_ -->

Print the coupons at the temperature step 1 chose and at the flow `evaluate` gives for it (1 / E):

1. one coupon per width (`test_coupon_lw040` … `lw060`), layer height 0.2 mm;
2. the best width again at **0.15** and **0.25 mm** layers;
3. that one again at its flow **± 0.03**.

Add a row to `measurements.csv` for every coupon you print (its `temp_C`, `flow`, `line_width`, `layer_h`). Measure
`mass_g` (0.01 g scale), `skin_mm`, `rib_fused`, `crush_g`, `crack`, `surface`. With 0 bottom layers the coupon is
nothing but the extruded line, so its mass gives the **real** flow and the printed density the design uses
(`rho_wing`).

### 3  Fit, slits, overhang

<!-- page: download test_fit_ test_slits test_overhang -->

Print these at the chosen settings:

* **`test_fit_d<rod>`** — print the combs of the rods your designs use and push the rod into each bore from the top:
  `fit` = `tight` (needs force or does not go in), `snug` (slides with light force, no play), `loose` (play). Leave the
  rows of the combs you did not print empty.
* **`test_slits`** — `slicer_kept` (does the slit show in the preview?) and `rib_fused` per width. The narrowest slit
  that survives the slicer *and* fuses is the one to design with.
* **`test_overhang`** — `overhang_ok` per band: `n` where the leaning wall sags, curls or leaves gaps. The library keeps
  its overhangs at ≤ 42–45° (rib tapers, the tip caps, each half of the winglet bend); this tells you whether your
  settings allow that.

### 4  Evaluate the settings

```sh
make printtest-eval
# or: .venv/bin/python tools/print_test.py evaluate --dir printtest
```

`printtest/results.md` lists every band and coupon with its expansion, density, flow and rating, and ends with the
settings to print with and the parameters to set in the design file. It decides like this:

* **temperature**: of the bands whose ribs fuse, whose skin does not split along a layer and whose surface is ≥ 3, the
  one with the most **crush strength per density** — the airframe needs strength per gram, not just low weight;
* **flow** for it: 1 / E;
* **width and layer height**: of the coupons whose skin is 0.9–1.2 × their width, whose ribs fuse and which don't split,
  the one with the most crush per gram;
* **`spar_clearance`**: the smallest *snug* clearance per rod; a design takes the larger of those of its two rods;
* **`slit_w`**: the narrowest slit that is kept and fuses;
* **`rib_taper_angle`**: the overhang limit (max. 45°).

Example of the last section of `results.md` (from a dry run with invented numbers):

```
* nozzle 240 °C, flow 0.45 (as printed on the chosen coupon)
* extrusion width 0.45 mm, layer height 0.2 mm

line_width     = 0.45;
bridge_h       = 0.90;     // >= 2 x line_width
rho_wing       = 0.57;     // g/cm3 per nominal width (measured on the coupon)
spar_clearance = 0.3;
slit_w         = 0.05;
rib_taper_angle = 40;   // <= the measured overhang limit
```

Put these into the design files (or once into `designs/wing1860_fin_motor.scad`, the parameter base every design includes)
and rebuild (`make DESIGN=designs/<design>.scad`): the masses, the balance and the FEM
use `rho_wing`; the tubes, bands and sleeves follow `line_width`, `bridge_h`, `slit_w` and `spar_clearance`.

### 5  Bending-shear test: constants for the FEM

<!-- page: download test_beam_ rig_ -->

The structural analysis (`make fem`) needs four numbers for the printed skin, and without a test it uses typical values:

| constant | meaning | book value (MPa) | governs |
|---|---|---:|---|
| `E` | stiffness across the layers | 1100 | bending of the shell, skin buckling |
| `G` | shear stiffness of the skin | 400 | twist of the wing, flutter |
| `st_z` | tensile strength across the layers | 7 | the skin splitting along a layer in a pull-up |
| `tau` | shear strength | 6 | torsion, hard elevon deflections |

The specimen is a round tube of one vase line, printed standing like a wing section, so bending pulls across its layers.
One end is glued to a tongue clamped to the table, the other to a crossbar. A weight at the **centre** of the crossbar bends the
tube. The same weight on one **arm** bends and twists it. The bending gives `E`, the twist gives `G`. Two tube
lengths separate the tube from the give of the clamp and the glue.

![The bending-shear test](images/beam_test.svg)

**Print**, after steps 1 to 3, at the settings they chose:

* two each of `test_beam_l60.stl` and `test_beam_l160.stl`: LW-PLA, vase mode, 0 bottom layers, `line_width` 0.45 mm, brim 5 mm
  (the long one is tall and thin: print it slowly);
* one `rig_root` and one `rig_bar` per tube: plain PLA, normal print, no supports, 4 walls, 40 % infill.

If your chosen width is not 0.45 mm, export the tubes for it:
`openscad -D 'part="test_beam_l160"' -D pt_line_width=0.5 -o test_beam_l160.stl printtest/printtest.scad`.

**Glue** the spigots 12 mm into the tube ends, up to the shoulder, and let the glue cure fully. Turn the crossbar so that its long side is parallel to the
tongue's wide face: it is then level when the tongue lies flat on the table. Weigh a crossbar (`bar_g`).

**Set up.** Clamp the tongue flat on the table with the whole tube past the edge. Put a flat, fixed surface (a box or a
stool) below the crossbar and measure **down to it** from both ends of the bar at the outer notches, with the depth rod of the
calipers.

**Stiffness**, without breaking anything, for every tube:

| tube | weight F | expected drop, step A | expected step B (right minus left) |
|---|---:|---:|---:|
| `test_beam_l160` | 150 g | about 3 mm | about 9 mm |
| `test_beam_l60` | 300 g | about 0.4 mm | about 7 mm |

1. Read both bar ends without the weight.
2. **Step A:** hang F at the centre notch, wait 30 s, read both ends. The drops are `drop_l0` and `drop_r0`.
3. Take the weight off and check that the bar comes back to within 0.1 mm. If it does not, the glue or the clamp moved: repeat.
4. **Step B:** hang F on the right arm's notch, wait 30 s, read both ends: `drop_l` (negative when that end rises) and `drop_r`.
5. Do it three times and enter the averages. The short tube's drop in step A is small, so read it to 0.05 mm.

**Strength**, afterwards. Hang a bag, add water or sand slowly (about 10 g a second) and weigh what broke the tube
(`break_g`, without the crossbar). Put something soft underneath and keep your hands clear.

* **Long tubes: load at the centre** (`break_at` = `centre`), expected around 350 g. It breaks by bending: `st_z`.
* **Short tubes: load on the arm** (`break_at` = `arm`), expected around 750 g. It breaks by bending and shear together; with
  `st_z` known, the rest is `tau`.

Discard a tube that failed in the glue, or that buckled (a dent before the crack): its number is only a lower limit.

<!-- page: calculator -->

**Evaluate.** Enter one row per tube in `printtest/beam.csv` (`t` is the line width the tube was printed with) and run `make
printtest-eval`, or use the calculator on the web page and save its `material.json` to `printtest/`. The FEM and
the aeroelastic analysis load that file from then on: `make fem DESIGN=designs/<design>.scad`. Delete it to go back to the book values.

With readings good to 0.05 mm, two tubes of each length give `E` to about ±4 % and `G` to about ±1 %; the strengths
scatter more, 10 to 20 % between prints is normal. The test does not measure the strengths **along** the lines
(`st_in`) or in compression (`sc`): those keep their book values.

## Troubleshooting

| symptom | likely cause | try |
|---|---|---|
| slits / ribs / tubes missing in the slicer preview | gap closing radius ≥ the slit | gap closing radius 0, or a wider `slit_w` |
| ribs don't fuse (two loose lines) | too little flow or too cold; slit too wide | more flow, hotter, narrower slit |
| skin splits along a layer line | too cold, too much fan, or too much foam | hotter (or one band colder if very foamy), less fan |
| thick, rough, blobby skin; bores too tight | over-extruded for the foaming at that temperature | lower the flow (1 / E), or a cooler band |
| thin skin, gaps, weak | under-extruded | raise the flow |
| a rod won't go in any bore | over-extrusion or too little clearance | fix the flow first, then `spar_clearance` |
| leaning wall sags or curls | too hot / too little cooling for that angle | more fan on overhangs, or keep the design's overhangs below the limit |

## Background: the numbers behind it

* The extruder feeds a volume flow × width × layer per mm of path, of unfoamed PLA. Foaming expands it by **E**; the
  layer height stays, so the bead width is E × flow × width. A skin of thickness *t* printed at flow *f* and width *w*
  gives **E = t / (f w)**, and the flow that prints the bead at exactly its width is **1 / E**.
* The printed density is ρ_PLA / E (ρ_PLA ≈ 1.24 g/cm³ unfoamed). The design's mass model computes a shell as
  perimeter × `line_width` × height × `rho_wing`, so **`rho_wing` = m / (L × H × w)** for a coupon of mass *m*, path
  length per layer *L* (from the STL; `printtest/README.md` lists it), height *H* and width *w* — equal to ρ_PLA × flow.
* The crush test is a comparison between bands and coupons of the same piece, not an absolute strength.
* The bending-shear test uses thin-tube theory with r = 8 mm (the line's centre) and t = `line_width`, the wall the FEM uses:
  I = π r³ t, J = 2 π r³ t, A = 2 π r t. With e = 4 mm from the tube's end to the notches and the arm a = 100 mm, the drop at the centre is
  F [((L+e)³ − e³) / 3EI + 2L / GA + c₁ (L+e)²] and the bar's rotation is F a [L / GJ + c₂]; c₁ and c₂ are the
  give of the clamp. At the break σ = F (L+e) r / I and τ = F a / (2 π r² t), and `tau` follows from
  (σ / `st_z`)² + (τ / `tau`)² = 1 (`tools/material.py`).

The test pieces come from `printtest/printtest.scad` (parameters `pt_*`: temperatures, band height, widths, rods,
clearances, slits, angles; geometry in `lib/printtest.scad`); `tools/print_test.py` exports them, writes the plan and evaluates the measurements;
`tools/print_test_figures.py` draws the figures in this document.
