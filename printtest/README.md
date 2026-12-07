# Print test

Test pieces for the slicer settings of the vase parts of every design (`make printtest`, `printtest/printtest.scad`; instructions with figures: [docs/print-test.md](../docs/print-test.md)). The STLs are in `stl/`. Each is built like a wing section: a single skin, rib webs made by 0.05 mm slits (the perimeter folds in and two lines must fuse), two rod tubes (4 / 2 mm rods) and the mid band that keeps every layer one loop. Three things decide the settings for LW-PLA:

* **foaming** — hotter prints foam more: lighter, but the flow must drop by the expansion, or the walls get thick and the slits close up;
* **adhesion between the layers** — the wing's spanwise bending pulls across the layers: too cold (or too much foam) and the skin splits along a layer line;
* **adhesion where two lines touch** — every rib web, tube wall and sleeve is two vase lines side by side (0.05 mm apart in the model): they must fuse into one wall.

| file | what it tests |
|---|---|
| `test_tower.stl` | temperature: 7 bands of 10 mm (270, 260, 250, 240, 230, 220, 210 °C bottom up), a 0.4 mm groove between them |
| `test_coupon_lw*.stl` | extrusion width 0.40, 0.45, 0.50, 0.55, 0.60 mm (the tubes and the band follow the width); flow and layer height per coupon |
| `test_fit_d*.stl` | rod fit, one comb per rod (1.5, 2, 3, 4, 5, 6, 8, 10 mm; print the ones your designs use): bores at clearance 0.1, 0.2, 0.3, 0.4, 0.5 mm, left to right |
| `test_slits.stl` | slit width 0.02, 0.05, 0.1, 0.15, 0.2 mm, left to right (top and bottom pair each) |
| `test_overhang.stl` | the aft wall leans 30, 40, 45, 50° in bands of 10 mm, bottom up |

## Slicer baseline (all pieces)

* **Spiral vase** on, **bottom layers 0** (as the wing sections: the coupon's mass is then the extruded line alone), top layers 0.
* Layer height 0.2 mm, outer wall / first layer line width = the width of the piece (0.45 mm for all but the coupons).
* **Slice gap closing radius ≤ 0.02 mm** (Orca / Bambu Studio default 0.049): a larger radius closes the 0.05 mm slits and the ribs, tubes and sleeves vanish. Check every piece in the preview: the slits must show as lines folding in.
* Detect thin walls off, no ironing, no fuzzy skin; fan as for the wing parts; brim 3 mm if the bed adhesion is marginal.
* Several pieces on one plate: print sequence *by object* (vase mode prints one object at a time).

## 1 Temperature tower

Print `test_tower.stl` at **flow 0.5** (a mid value for foaming LW-PLA; for plain PLA use 1.0 and a 230 → 180 °C range in `pt_temps`) and the nominal width. Change the nozzle temperature at the start of each band: in the slicer preview, right-click the layer slider at that layer → *Add custom G-code*:

*One flow cannot suit the whole range: the hottest bands foam to ~2–2.5× and come out over-extruded (thick, rough), the coldest hardly foam and come out under-extruded (thin skin, gaps). That is expected — the skin thickness of each band gives its own expansion and so the flow for it. But in an under-extruded band, ribs that do not fuse or a skin that splits may be the flow's fault, not the temperature's: if the coldest usable band is in doubt, print the tower a second time at a higher flow (just set the flow in the slicer) and compare.*

| band | Z (mm) | temperature | insert at | G-code |
|---|---|---|---|---|
| 1 | 0 – 10 | 270 °C | (start temperature) | `M104 S270` |
| 2 | 10 – 20 | 260 °C | layer 51 (Z 10.20) | `M104 S260` |
| 3 | 20 – 30 | 250 °C | layer 101 (Z 20.20) | `M104 S250` |
| 4 | 30 – 40 | 240 °C | layer 151 (Z 30.20) | `M104 S240` |
| 5 | 40 – 50 | 230 °C | layer 201 (Z 40.20) | `M104 S230` |
| 6 | 50 – 60 | 220 °C | layer 251 (Z 50.20) | `M104 S220` |
| 7 | 60 – 70 | 210 °C | layer 301 (Z 60.20) | `M104 S210` |

(with 0.2 mm layers; each band takes ≈ 0.97 g of filament at flow 0.5.)

Measure **per band** (mid band, on the flat side):

* `skin_mm` — skin thickness with calipers (both flat sides, average);
* `rib_fused` — y / n: look into the open top / cut the band open with a knife: are the two lines of each rib web and tube wall one wall (y), or can they be parted with a needle (n)?
* `crush_g` — lay the tower on its flat side on a kitchen scale and press the band's middle with a blunt 5 mm rod until the skin cracks; note the peak reading (g);
* `crack` — `layer` if the skin split along a layer line (poor layer adhesion), `across` if it broke across the layers;
* `surface` — 1 (rough, blobs, gaps) … 5 (smooth), and stringing / zits in `notes`.

## 2 Extrusion width, flow and layer height (coupons)

Print at the temperature step 1 chose (`evaluate` gives the flow to start from: 1 / expansion). One coupon per width; then the best width again at layer heights 0.15 / 0.25 mm and at that flow ± 0.03 (add rows to `measurements.csv`). Measure **per coupon**: `mass_g` (0.01 g scale), `skin_mm`, `rib_fused`, `crush_g`, `crack`, `surface`.

| coupon | path per layer (mm) | expected mass at flow 1 (g) |
|---|---:|---:|
| `test_coupon_lw040` | 349 | 4.33 |
| `test_coupon_lw045` | 348 | 4.86 |
| `test_coupon_lw050` | 348 | 5.39 |
| `test_coupon_lw055` | 347 | 5.92 |
| `test_coupon_lw060` | 347 | 6.45 |

## 3 Fit, slits and overhang (at the chosen settings)

* `test_fit_d*`: push the rod into each bore from the top: `fit` = `tight` (needs force / does not go), `snug` (slides with light force, no play), `loose` (play).
* `test_slits`: `slicer_kept` y / n (does the slit show in the slicer preview?) and `rib_fused` y / n per width.
* `test_overhang`: `overhang_ok` y / n per band (n: the leaning wall sags, curls or leaves gaps).

## 4 Evaluate

Fill in `measurements.csv` (leave the rows of pieces you did not print empty) and run `make printtest-eval` (or `tools/print_test.py evaluate --dir printtest`): `results.md` gives the settings and the parameters to set in every design.
