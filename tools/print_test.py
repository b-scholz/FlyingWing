#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Print test for the vase parts (generic, for every design): plan the test prints, then evaluate the measurements.

The test parts and their parameters are printtest/printtest.scad (geometry: lib/printtest.scad); no aircraft
design is involved. The results are the slicer settings and the parameters every design file takes over.

  export    every test STL into <dir>/stl/ (the fixed pieces at the nominal settings, one coupon per pt_lws,
            one fit comb per pt_rods)
  plan      writes <dir>/README.md (the procedure: slicer baseline, the temperature tower's band table with the
            G-code to insert, the coupon matrix, how to measure) and <dir>/measurements.csv (one row per test
            piece, to fill in). Path lengths per layer are taken from the STLs (lib/printtest.scad parts).
  evaluate  reads the filled measurements.csv (and beam.csv, the bending-shear test: tools/material.py) and writes
            <dir>/results.md and, from beam.csv, <dir>/material.json (E, G, st_z, tau of the FEM): the temperature, flow, extrusion width
            and layer height to print with, and the design parameters that follow (line_width, bridge_h,
            rho_wing, spar_clearance, slit_w, the overhang limit).

Physics (LW-PLA foams in the nozzle; hotter = more foam):
  * expansion E = bead width / (flow x nominal width): the skin thickness t of a band printed at flow f and
    width w gives E = t / (f w). The flow that prints the bead at its nominal width is 1/E.
  * every part prints with 0 bottom layers, so a coupon's mass is the extruded line alone:
    actual flow f = m / (rho_PLA x w x L x H) (L path length per layer, H height) and the design's printed
    density rho_wing = m / (L x H x w) = rho_PLA x f (lib/estimate.scad: shell mass = perimeter x line_width x
    height x rho_wing).

usage: tools/print_test.py export   [--scad printtest/printtest.scad] [--dir printtest]
       tools/print_test.py plan     [--scad printtest/printtest.scad] [--dir printtest] [--flow 0.5] [--layer 0.2]
       tools/print_test.py evaluate [--dir printtest]
(make printtest / make printtest-eval)
"""
import argparse, csv, json, math, os, re, subprocess, sys, tempfile
from fwrun import run          # subprocess.run that reports failed commands

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import check_parts as C                                    # STL loading and slicing
import material as MT                                      # the bending-shear test

RHO_PLA = 1.24          # g/cm3, unfoamed (LW-PLA unfoamed ~1.2; set --rho if your datasheet differs)
FIELDS = ["id", "piece", "temp_C", "flow", "line_width", "layer_h", "mass_g", "skin_mm", "rib_fused", "crush_g", "crack",
          "surface", "fit", "slicer_kept", "overhang_ok", "notes"]
BEAM_FIELDS = ["id", "L", "t", "tube_g", "bar_g", "F_g", "drop_l0", "drop_r0", "drop_l", "drop_r", "break_g", "break_at", "notes"]


ROOT = os.path.dirname(HERE)
SCAD = os.path.join(ROOT, "printtest", "printtest.scad")
NAMES = ["pt_temps", "pt_band_h", "pt_coupon_h", "pt_lws", "pt_clearances", "pt_slits", "pt_angles", "line_width", "slit_w",
         "bridge_h", "clearance", "rods", "section_rods", "parts", "beam_d", "beam_l", "beam_glue", "beam_arm", "bar_t"]


def params(scad):
    """the pt_* parameters of the print test (its PTJSON echo)"""
    with tempfile.TemporaryDirectory() as t:
        echo = os.path.join(t, "p.echo")
        run(["openscad", "-o", echo, "-D", 'part="none"', os.path.abspath(scad)], capture_output=True)
        m = re.search(r"PTJSON (\[.*\])\"", open(echo).read()) if os.path.exists(echo) else None
    if not m:
        sys.exit(f"could not read the print-test parameters of {scad}")
    return dict(zip(NAMES, json.loads(m.group(1))))


def dtag(d):
    return f"{d:g}"


def stl(d, name):
    return os.path.join(d, "stl", f"{name}.stl")


def path_length(stl, z):
    """total perimeter path of the layer at height z (all loops: the vase line runs along every edge)"""
    T = C.load_stl(stl)
    loops = C.slice_loops(T, T[:, :, 2].min() + z + 0.0137)
    L = 0.0
    for l in loops:
        for i in range(len(l)):
            a, b = l[i], l[(i + 1) % len(l)]
            L += math.hypot(b[0] - a[0], b[1] - a[1])
    return L


def lwtag(w):
    return f"{w:.2f}".replace(".", "")


# ---------------------------------------------------------------- export
def export(a):
    """all test STLs: the fixed pieces and the fit combs at the nominal settings, one coupon per extrusion width (pt_lws)"""
    P = params(a.scad); os.makedirs(os.path.join(a.dir, "stl"), exist_ok=True)
    jobs = [(p, stl(a.dir, p), []) for p in P["parts"] if p != "test_coupon"]
    jobs += [("test_coupon", stl(a.dir, f"test_coupon_lw{lwtag(w)}"), ["-D", f"pt_line_width={w}", "-D", f"pt_bridge={2*w}"])
             for w in P["pt_lws"]]
    efs = [tempfile.TemporaryFile() for _ in jobs]
    procs = [subprocess.Popen(["openscad", "--backend=Manifold", "-q", "-o", out, "-D", f'part="{p}"', *extra, a.scad],
                              stdout=subprocess.DEVNULL, stderr=ef) for (p, out, extra), ef in zip(jobs, efs)]
    errs = []
    for pr, ef, (p, out, extra) in zip(procs, efs, jobs):                 # (stderr to files: no pipe can fill up)
        pr.wait(); ef.seek(0); errs.append((p, ef.read(), pr.returncode)); ef.close()
    for p, err, rc in errs:
        if rc:
            print(f"[fwrun] STL export of {p} failed (exit {rc}):\n" + err.decode("utf-8", "replace")[-3000:], file=sys.stderr)
    if any(rc for _, _, rc in errs):
        sys.exit("STL export failed")
    for p, out, extra in jobs:
        print(f"-> {out}")


# ---------------------------------------------------------------- plan
def plan(a):
    P = params(a.scad); d = a.dir
    lw, h = P["line_width"], a.layer
    Ltow = path_length(stl(d, "test_tower"), P["pt_band_h"]/2)
    Lcp = {w: path_length(stl(d, f"test_coupon_lw{lwtag(w)}"), P["pt_coupon_h"]/2) for w in P["pt_lws"]}
    info = dict(layer=h, L_tower=Ltow, L_coupon={f"{w:.2f}": L for w, L in Lcp.items()}, P=P, rho_pla=a.rho)
    json.dump(info, open(os.path.join(d, "plan.json"), "w"), indent=1)
    f0 = a.flow
    rows = []
    for k, T in enumerate(P["pt_temps"]):
        rows.append(dict(id=f"T{T}", piece="test_tower band", temp_C=T, flow=f0, line_width=lw, layer_h=h))
    for w in P["pt_lws"]:
        rows.append(dict(id=f"C{lwtag(w)}", piece=f"test_coupon_lw{lwtag(w)}", line_width=w, layer_h=h))
    for rod in P["rods"]:
        for c in P["pt_clearances"]:
            rows.append(dict(id=f"F{dtag(rod)}_{c:g}", piece=f"test_fit_d{dtag(rod)} (clearance {c:g})", line_width=lw, layer_h=h))
    for s in P["pt_slits"]:
        rows.append(dict(id=f"S{s:g}", piece=f"test_slits (slit {s:g} mm)", line_width=lw, layer_h=h))
    for g in P["pt_angles"]:
        rows.append(dict(id=f"O{g:g}", piece=f"test_overhang (band {g:g} deg)", line_width=lw, layer_h=h))
    out = os.path.join(d, "measurements.csv")
    if os.path.exists(out) and not a.force:
        print(f"{out} exists (keeping it; --force overwrites)")
    else:
        with open(out, "w", newline="") as f:
            wr = csv.DictWriter(f, FIELDS); wr.writeheader()
            for r in rows:
                wr.writerow(r)
    # bending-shear test: two tubes of each length (one of each pair to break at the centre / on the arm)
    out = os.path.join(d, "beam.csv")
    if not os.path.exists(out) or a.force:
        with open(out, "w", newline="") as f:
            wr = csv.DictWriter(f, BEAM_FIELDS); wr.writeheader()
            for Lb in P["beam_l"]:
                for n in "ab":
                    wr.writerow(dict(id=f"B{Lb:g}{n}", L=f"{Lb:g}", t=lw, F_g=300 if Lb == min(P["beam_l"]) else 150,
                                     break_at="arm" if Lb == min(P["beam_l"]) else "centre"))
    # band table
    bt = []
    for k, T in enumerate(P["pt_temps"]):
        z0 = k*P["pt_band_h"]; lay = int(round(z0/h)) + 1
        bt.append(f"| {k + 1} | {z0:g} – {z0 + P['pt_band_h']:g} | {T} °C | {'(start temperature)' if k == 0 else f'layer {lay} (Z {z0 + h:.2f})'} | "
                  f"`M104 S{T}` |")
    m_band = a.rho*f0*lw*Ltow*P["pt_band_h"]/1000
    L = ["# Print test", "",
         "Test pieces for the slicer settings of the vase parts of every design (`make printtest`, `printtest/printtest.scad`; "
         "instructions with figures: [docs/print-test.md](../docs/print-test.md)). The STLs are in `stl/`. "
         "Each is built like a wing section: a single skin, rib webs made by 0.05 mm slits (the perimeter folds in and two lines "
         f"must fuse), two rod tubes ({P['section_rods'][0]:g} / {P['section_rods'][1]:g} mm rods) and the mid band that keeps every layer one loop. "
         "Three things decide the settings for LW-PLA:", "",
         "* **foaming** — hotter prints foam more: lighter, but the flow must drop by the expansion, or the walls get thick and the "
         "slits close up;",
         "* **adhesion between the layers** — the wing's spanwise bending pulls across the layers: too cold (or too much foam) and the "
         "skin splits along a layer line;",
         "* **adhesion where two lines touch** — every rib web, tube wall and sleeve is two vase lines side by side (0.05 mm apart in the "
         "model): they must fuse into one wall.", "",
         "| file | what it tests |", "|---|---|",
         f"| `test_tower.stl` | temperature: {len(P['pt_temps'])} bands of {P['pt_band_h']:g} mm ({', '.join(str(t) for t in P['pt_temps'])} °C bottom up), a 0.4 mm groove between them |",
         f"| `test_coupon_lw*.stl` | extrusion width {', '.join(f'{w:.2f}' for w in P['pt_lws'])} mm (the tubes and the band follow the width); flow and layer height per coupon |",
         f"| `test_fit_d*.stl` | rod fit, one comb per rod ({', '.join(dtag(r) for r in P['rods'])} mm; print the ones your designs use): bores at clearance {', '.join(f'{c:g}' for c in P['pt_clearances'])} mm, left to right |",
         f"| `test_slits.stl` | slit width {', '.join(f'{s:g}' for s in P['pt_slits'])} mm, left to right (top and bottom pair each) |",
         f"| `test_overhang.stl` | the aft wall leans {', '.join(f'{g:g}' for g in P['pt_angles'])}° in bands of {P['pt_band_h']:g} mm, bottom up |", "",
         "## Slicer baseline (all pieces)", "",
         "* **Spiral vase** on, **bottom layers 0** (as the wing sections: the coupon's mass is then the extruded line alone), top layers 0.",
         f"* Layer height {h:g} mm, outer wall / first layer line width = the width of the piece ({lw:g} mm for all but the coupons).",
         "* **Slice gap closing radius ≤ 0.02 mm** (Orca / Bambu Studio default 0.049): a larger radius closes the 0.05 mm slits and the "
         "ribs, tubes and sleeves vanish. Check every piece in the preview: the slits must show as lines folding in.",
         "* Detect thin walls off, no ironing, no fuzzy skin; fan as for the wing parts; brim 3 mm if the bed adhesion is marginal.",
         "* Several pieces on one plate: print sequence *by object* (vase mode prints one object at a time).", "",
         "## 1 Temperature tower", "",
         f"Print `test_tower.stl` at **flow {f0:g}** (a mid value for foaming LW-PLA; for plain PLA use 1.0 and a 230 → 180 °C range in "
         "`pt_temps`) and the nominal width. Change the nozzle temperature at the start of each band: in the slicer preview, right-click "
         "the layer slider at that layer → *Add custom G-code*:", "",
         "*One flow cannot suit the whole range: the hottest bands foam to ~2–2.5× and come out over-extruded (thick, rough), the coldest "
         "hardly foam and come out under-extruded (thin skin, gaps). That is expected — the skin thickness of each band gives its own "
         "expansion and so the flow for it. But in an under-extruded band, ribs that do not fuse or a skin that splits may be the flow's "
         "fault, not the temperature's: if the coldest usable band is in doubt, print the tower a second time at a higher flow "
         "(just set the flow in the slicer) and compare.*", "",
         f"| band | Z (mm) | temperature | insert at | G-code |", "|---|---|---|---|---|"] + bt + [
         "", f"(with {h:g} mm layers; each band takes ≈ {m_band:.2f} g of filament at flow {f0:g}.)", "",
         "Measure **per band** (mid band, on the flat side):", "",
         "* `skin_mm` — skin thickness with calipers (both flat sides, average);",
         "* `rib_fused` — y / n: look into the open top / cut the band open with a knife: are the two lines of each rib web and tube "
         "wall one wall (y), or can they be parted with a needle (n)?",
         "* `crush_g` — lay the tower on its flat side on a kitchen scale and press the band's middle with a blunt 5 mm rod until the "
         "skin cracks; note the peak reading (g);",
         "* `crack` — `layer` if the skin split along a layer line (poor layer adhesion), `across` if it broke across the layers;",
         "* `surface` — 1 (rough, blobs, gaps) … 5 (smooth), and stringing / zits in `notes`.", "",
         "## 2 Extrusion width, flow and layer height (coupons)", "",
         "Print at the temperature step 1 chose (`evaluate` gives the flow to start from: 1 / expansion). One coupon per width; then the "
         "best width again at layer heights 0.15 / 0.25 mm and at that flow ± 0.03 (add rows to `measurements.csv`). Measure "
         "**per coupon**: `mass_g` (0.01 g scale), `skin_mm`, `rib_fused`, `crush_g`, `crack`, `surface`.", "",
         "| coupon | path per layer (mm) | expected mass at flow 1 (g) |", "|---|---:|---:|"] + [
         f"| `test_coupon_lw{lwtag(w)}` | {Lcp[w]:.0f} | {a.rho*w*Lcp[w]*P['pt_coupon_h']/1000:.2f} |" for w in P["pt_lws"]] + [
         "", "## 3 Fit, slits and overhang (at the chosen settings)", "",
         "* `test_fit_d*`: push the rod into each bore from the top: `fit` = `tight` (needs force / does not go), `snug` (slides with light "
         "force, no play), `loose` (play).",
         "* `test_slits`: `slicer_kept` y / n (does the slit show in the slicer preview?) and `rib_fused` y / n per width.",
         "* `test_overhang`: `overhang_ok` y / n per band (n: the leaning wall sags, curls or leaves gaps).", "",
         "## 4 Bending-shear test (FEM constants)", "",
         f"Print two each of {', '.join(f'`test_beam_l{x:g}`' for x in P['beam_l'])} at the chosen settings (vase, brim 5 mm) and, in PLA, a `rig_root` and a "
         "`rig_bar` per tube (normal print, 4 walls, 40 % infill). Set-up, loads and readings: "
         "[docs/print-test.md](../docs/print-test.md#5--bending-shear-test-constants-for-the-fem); enter them in `beam.csv`.", "",
         "## 5 Evaluate", "", "Fill in `measurements.csv` (leave the rows of pieces you did not print empty) and run `make printtest-eval` "
         f"(or `tools/print_test.py evaluate --dir {d}`): `results.md` gives the settings and the parameters to set in every design.", ""]
    open(os.path.join(d, "README.md"), "w").write("\n".join(L))
    print(f"print test -> {d}/README.md, measurements.csv")


# ---------------------------------------------------------------- evaluate
def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def beam(d, P):
    """the bending-shear test (beam.csv) -> report lines; writes material.json when it gives constants"""
    f = os.path.join(d, "beam.csv")
    if not os.path.exists(f) or "beam_d" not in P:
        return []
    rows = []
    for r in csv.DictReader(open(f)):
        q = {k: num(r.get(k)) for k in BEAM_FIELDS if k not in ("id", "break_at", "notes")}
        q["break_at"] = (r.get("break_at") or "centre").strip().lower()
        if q["L"] and q["t"] and (q["break_g"] or q["drop_l0"] is not None or q["drop_l"] is not None):
            rows.append(q)
    if not rows:
        return []
    m = MT.evaluate(rows, dict(d=P["beam_d"], e=P["bar_t"]/2, arm=P["beam_arm"]))
    got = {k: round(m[k], 2) for k in MT.KEYS if k in m}
    name = dict(E="E, across the layers", G="G, in the skin", st_z="tension across the layers", tau="shear")
    L = ["## 6 Bending-shear test (constants of the FEM)", "", "| constant | MPa |", "|---|---:|"] + \
        [f"| {name[k]} (`{k}`) | {v:g} |" for k, v in got.items()] + [""] + [f"* {n}" for n in m["notes"]]
    if got:
        json.dump(dict(lwpla=got, source="bending-shear test (docs/print-test.md, step 5)", tubes=len(rows)),
                  open(os.path.join(d, "material.json"), "w"), indent=1)
        L += ["", "Written to `material.json`: `make fem DESIGN=...` uses them from now on (delete the file for the book values)."]
    return L + [""]


def evaluate(a):
    d = a.dir; info = json.load(open(os.path.join(d, "plan.json"))); P = info["P"]
    rows = list(csv.DictReader(open(os.path.join(d, "measurements.csv"))))
    yes = lambda r, k: (r.get(k) or "").strip().lower() in ("y", "yes", "1", "true")
    out = ["# Print test results", ""]
    rec = {}
    # ---- temperature tower
    tw = []
    for r in rows:
        if not r["id"].startswith("T"):
            continue
        t, f, w = num(r["skin_mm"]), num(r["flow"]), num(r["line_width"])
        if t is None or not f or not w:
            continue
        E = t/(f*w)
        tw.append(dict(T=num(r["temp_C"]), E=E, rho=info["rho_pla"]/E, fopt=1/E, fused=yes(r, "rib_fused"), crush=num(r["crush_g"]),
                       crack=(r["crack"] or "").strip().lower(), surface=num(r["surface"]) or 0, flow=f))
    if tw:
        out += ["## 1 Temperature", "", "| T (°C) | skin / width → expansion | printed density (g/cm³) | flow for the nominal width | ribs fused | "
                "crush (g) | crack | surface | usable |", "|---:|---:|---:|---:|:---:|---:|---|---:|:---:|"]
        for q in tw:
            q["ok"] = q["fused"] and q["crack"] != "layer" and q["surface"] >= 3
            out.append(f"| {q['T']:.0f} | {q['E']:.2f} | {q['rho']:.2f} | {q['fopt']:.2f} | {'y' if q['fused'] else 'n'} | "
                       f"{q['crush']:.0f} | {q['crack'] or '–'} | {q['surface']:g} | {'✓' if q['ok'] else '✗'} |" if q['crush'] is not None else
                       f"| {q['T']:.0f} | {q['E']:.2f} | {q['rho']:.2f} | {q['fopt']:.2f} | {'y' if q['fused'] else 'n'} | – | {q['crack'] or '–'} | "
                       f"{q['surface']:g} | {'✓' if q['ok'] else '✗'} |")
        ok = [q for q in tw if q["ok"]]
        if ok:
            # strength per weight (crush / printed density) decides; without crush readings, the lightest usable band
            best = max(ok, key=lambda q: ((q["crush"] or 0)/q["rho"], -q["rho"]))
            rec.update(temp=best["T"], flow=best["fopt"], E=best["E"])
            out += ["", f"**{best['T']:.0f} °C** (expansion {best['E']:.2f}, {best['rho']:.2f} g/cm³): of the bands whose ribs fuse, whose skin does "
                    "not split along a layer and whose surface is acceptable, the one with the most crush strength per density — "
                    f"the airframe needs strength per gram. Print the coupons at **flow ≈ {best['fopt']:.2f}** (the bead then has its "
                    "nominal width).", ""]
        else:
            out += ["", "No band passes (ribs fused, no layer split, surface ≥ 3): try a lower range or a lower flow.", ""]
    # ---- coupons
    cp = []
    for r in rows:
        if not r["id"].startswith("C"):
            continue
        m, w, t = num(r["mass_g"]), num(r["line_width"]), num(r["skin_mm"])
        Ls = info["L_coupon"].get(f"{w:.2f}") if w else None
        if m is None or not Ls:
            continue
        H = P["pt_coupon_h"]
        rho = m/(Ls*H*w)*1000                                   # g/cm3 per nominal width (= rho_wing)
        cp.append(dict(id=r["id"], w=w, h=num(r["layer_h"]), T=num(r["temp_C"]), f_set=num(r["flow"]), f_act=rho/info["rho_pla"], rho=rho,
                       ratio=(t/w) if t else None, fused=yes(r, "rib_fused"), crush=num(r["crush_g"]), crack=(r["crack"] or "").strip().lower(),
                       surface=num(r["surface"]) or 0, m=m))
    if cp:
        out += ["## 2 Extrusion width, flow, layer height", "", "| coupon | width | layer | T | flow set / actual | rho_wing (g/cm³) | skin / width | "
                "ribs fused | crush (g) | crush per g | crack | surface | usable |", "|---|---:|---:|---:|---|---:|---:|:---:|---:|---:|---|---:|:---:|"]
        for q in cp:
            q["ok"] = q["fused"] and q["crack"] != "layer" and q["surface"] >= 3 and (q["ratio"] is None or 0.9 <= q["ratio"] <= 1.2)
            out.append(f"| {q['id']} | {q['w']:.2f} | {q['h'] or '–'} | {q['T'] or '–'} | {q['f_set'] or '–'} / {q['f_act']:.2f} | {q['rho']:.2f} | "
                       f"{q['ratio']:.2f} | {'y' if q['fused'] else 'n'} | {f"{q['crush']:.0f}" if q['crush'] is not None else '–'} | "
                       f"{(q['crush'] or 0)/q['m']:.0f} | {q['crack'] or '–'} | {q['surface']:g} | {'✓' if q['ok'] else '✗'} |"
                       if q["ratio"] is not None else
                       f"| {q['id']} | {q['w']:.2f} | {q['h'] or '–'} | {q['T'] or '–'} | {q['f_set'] or '–'} / {q['f_act']:.2f} | {q['rho']:.2f} | – | "
                       f"{'y' if q['fused'] else 'n'} | {f"{q['crush']:.0f}" if q['crush'] is not None else '–'} | – | {q['crack'] or '–'} | {q['surface']:g} | "
                       f"{'✓' if q['ok'] else '✗'} |")
        ok = [q for q in cp if q["ok"]]
        if ok:
            best = max(ok, key=lambda q: ((q["crush"] or 0)/q["m"], -q["rho"]))
            rec.update(lw=best["w"], layer=best["h"], rho=best["rho"], flow_set=best["f_set"], temp_c=best["T"])
            out += ["", f"**{best['id']}**: the strongest per gram (crush / mass) of the usable coupons — skin within 0.9–1.2 × its width, "
                    "ribs fused, no layer split.", ""]
        else:
            out += ["", "No coupon passes: adjust the flow (skin / width outside 0.9–1.2 or ribs not fused) and repeat.", ""]
    # ---- fit
    fits = {}
    for rod in P["rods"]:
        pre = f"F{dtag(rod)}_"
        rr = [(num(r["id"][len(pre):]), (r["fit"] or "").strip().lower()) for r in rows if r["id"].startswith(pre)]
        rr = [x for x in rr if x[0] is not None and x[1]]
        snug = sorted(c for c, f in rr if f == "snug")
        if snug:
            fits[rod] = snug[0]
        elif rr:
            loose = sorted(c for c, f in rr if f == "loose")
            fits[rod] = loose[0] if loose else None
    if fits:
        out += ["## 3 Rod fit", ""] + [f"* {rod:g} mm rod: smallest snug clearance **{c:g} mm**" if c is not None else f"* {rod:g} mm rod: no bore fits"
                                       for rod, c in fits.items()] + [""]
        rec["fits"] = {r: c for r, c in fits.items() if c is not None}
    # ---- slits
    sl = [(num(r["id"][1:]), yes(r, "slicer_kept"), yes(r, "rib_fused")) for r in rows if r["id"].startswith("S") and (r["slicer_kept"] or r["rib_fused"])]
    if sl:
        good = sorted(s for s, kept, fused in sl if kept and fused)
        out += ["## 4 Slits", "", "| slit (mm) | kept by the slicer | lines fused |", "|---:|:---:|:---:|"] + \
               [f"| {s:g} | {'y' if k else 'n'} | {'y' if f else 'n'} |" for s, k, f in sl] + [""]
        if good:
            rec["slit"] = good[0]
            out += [f"Narrowest slit that survives slicing and fuses: **{good[0]:g} mm**.", ""]
    # ---- overhang
    ov = [(num(r["id"][1:]), yes(r, "overhang_ok")) for r in rows if r["id"].startswith("O") and r["overhang_ok"]]
    if ov:
        okg = [g for g, o in ov if o]
        if okg:
            rec["overhang"] = max(okg)
            out += ["## 5 Overhang", "", f"The wall prints cleanly up to **{max(okg):g}°** from vertical "
                    "(the library keeps its overhangs at ≤ 42–45°: rib tapers `rib_taper_angle`, tip caps, winglet bend halves).", ""]
    out += beam(d, P)
    # ---- summary
    out += ["## Settings and design parameters", ""]
    s = []
    if rec.get("temp_c") and rec.get("flow_set"):          # the coupon that passed: its settings are the validated ones
        s.append(f"* nozzle **{rec['temp_c']:.0f} °C**, flow **{rec['flow_set']:.2f}** (as printed on the chosen coupon)")
    elif "temp" in rec:
        s.append(f"* nozzle **{rec['temp']:.0f} °C**, flow **{rec['flow']:.2f}** (from the tower; confirm on a coupon)")
    if "lw" in rec:
        s.append(f"* extrusion width **{rec['lw']:.2f} mm**, layer height **{rec['layer'] or info['layer']:g} mm**")
    s += ["", "Set in every design file (they print with these settings):", "", "```"]
    if "lw" in rec:
        s += [f"line_width     = {rec['lw']:.2f};", f"bridge_h       = {2*rec['lw']:.2f};     // >= 2 x line_width",
              f"rho_wing       = {rec['rho']:.2f};     // g/cm3 per nominal width (measured on the coupon)"]
    if rec.get("fits"):
        s.append(f"spar_clearance = {max(rec['fits'].values()):g};     // the larger of the snug clearances of the rods of the design: "
                 + ", ".join(f"{r:g} mm -> {c:g}" for r, c in rec["fits"].items()))
    if "slit" in rec:
        s.append(f"slit_w         = {max(rec['slit'], 0.03):g};")
    if "overhang" in rec:
        s.append(f"rib_taper_angle = {min(rec['overhang'], 45):g};   // <= the measured overhang limit")
    s += ["```", "", "Then rebuild (`make DESIGN=...`): the masses, the CG and the FEM use `rho_wing`, the tubes and bands the widths."]
    out += s + [""]
    open(os.path.join(d, "results.md"), "w").write("\n".join(out))
    print(f"results -> {d}/results.md")


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("plan"); p.add_argument("--scad", default=SCAD); p.add_argument("--dir", default=os.path.join(ROOT, "printtest"))
    p.add_argument("--flow", type=float, default=0.5, help="flow for the temperature tower (LW-PLA: ~0.5; PLA: 1.0)")
    p.add_argument("--layer", type=float, default=0.2); p.add_argument("--rho", type=float, default=RHO_PLA)
    p.add_argument("--force", action="store_true", help="overwrite measurements.csv")
    x = sub.add_parser("export"); x.add_argument("--scad", default=SCAD); x.add_argument("--dir", default=os.path.join(ROOT, "printtest"))
    e = sub.add_parser("evaluate"); e.add_argument("--dir", default=os.path.join(ROOT, "printtest"))
    a = ap.parse_args()
    {"plan": plan, "export": export, "evaluate": evaluate}[a.cmd](a)


if __name__ == "__main__":
    main()
