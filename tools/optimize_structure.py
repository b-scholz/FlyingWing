#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Structure optimiser: the carbon rods, then the hinges of the elevons and flaperons of a design.

  1  tools/spar_opt.py     the lightest main / rear rods and end stations that carry the loads, fit the airfoil and the rest of the
                           design, and keep flutter, divergence and roll reversal above 1.2 x V_D
  2  tools/aeroelastic.py  the hinge stations from the control surface's beam under the VLM's loads (--quick: without the sensitivity runs)

--apply writes both results into the design file (rods first: step 2 then reports the flutter speed with them); without it they are
printed. tools/optimize_wing.py and tools/optimize_vlm.py --apply run this after the wing's shape is settled (--no-structure: not).

usage: tools/optimize_structure.py designs/x.scad [--apply] [--only rods|hinges] [--vd 25] [--margin 1.2] [--jobs N] [--out DIR]
"""
import argparse, json, os, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def structure(design, apply=False, only=None, vd=25.0, margin=1.2, jobs=None, out=None):
    """runs the steps; returns the number of those that failed"""
    out = out or os.path.join(ROOT, "output", os.path.splitext(os.path.basename(design))[0], "report")
    common = ["--out", out, "--vd", f"{vd:g}", "--margin", f"{margin:g}"] + (["--apply"] if apply else [])
    steps = [("rods", "spar_opt.py", ["--jobs", str(jobs)] if jobs else []), ("hinges", "aeroelastic.py", ["--quick"])]
    bad = 0
    for name, tool, extra in steps:
        if only and only != name:
            continue
        print(f"== {name}", flush=True)
        r = subprocess.run([sys.executable, "-u", os.path.join(ROOT, "tools", tool), design, *common, *extra], cwd=ROOT)
        bad += r.returncode != 0
    lines = []
    for f, get in (("spars.json", lambda X: X.get("params") if X.get("best") else {}), ("aeroelastic.json", lambda X: X.get("params") or {})):
        p = os.path.join(out, f)
        if not bad and os.path.exists(p) and only != ("hinges" if f == "spars.json" else "rods"):
            lines += [f"{k} = {v};" if not isinstance(v, float) else f"{k} = {v:g};" for k, v in (get(json.load(open(p))) or {}).items()]
    if bad:
        print("a step failed: see above", flush=True)
    elif not lines:
        print("rods and hinges: the design keeps its own (see spars.md, aeroelastic.md)", flush=True)
    else:
        print(("written into the design:" if apply else "design lines (paste into the design, or run with --apply):") + "\n" + "\n".join(lines), flush=True)
    return bad


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("design"); ap.add_argument("--apply", action="store_true"); ap.add_argument("--only", choices=["rods", "hinges"])
    ap.add_argument("--vd", type=float, default=25.0); ap.add_argument("--margin", type=float, default=1.2)
    ap.add_argument("--jobs", type=int, default=None); ap.add_argument("--out", default=None)
    a = ap.parse_args()
    import design_io; design_io.need_controls(a.design)  # noqa: E702
    sys.exit(1 if structure(a.design, a.apply, a.only, a.vd, a.margin, a.jobs, a.out) else 0)


if __name__ == "__main__":
    main()
