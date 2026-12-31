#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Sweep load correction: the centre and tip effects of the sweep for the lifting line, from the vortex lattice.

The lifting line of lib/estimate.scad is a straight swept lifting line (cos(sweep) on the section lift slope): it misses
the loss of lift at the swept centre (the kink: the wing's two halves induce downwash on each other's root) and the
extra load toward the tips of a swept-back wing. This tool compares the spanwise cl at cl_design (elevon 0) of the
lifting line with the AeroSandbox VLM's (tools/vlm_wing.py, the same geometry, the loaded shape) and fits the design
parameter sweep_corr = [[eta, deg], ...]: the incidence the lifting line adds so that its load matches the VLM's
(lib/planform.scad sweep_corr_at, lib/estimate.scad ll_tw). The load design (load_shape) builds it into the twist, so
the target load is then what the VLM - the real wing - carries; the stability, trim and stall estimates of the lifting
line use the corrected load. Fixed-point iteration on a temporary copy (designs/_sweep_<pid>.scad):
  corr += relax * (cl_VLM - cl_LL) / a,  a = LL_A2 (per deg)
until the RMS difference is below --tol.

  python3 tools/sweep_correct.py designs/wing1000_fin_winglet_rod3.scad [--apply] [--iter 5] [--out output/<name>/report]
"""
import argparse, os, sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design_io as D  # noqa: E402
import vlm_wing as VW  # noqa: E402

ROOT = D.ROOT
ETAS = [0, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.85, 0.9, 0.95, 1.0]
EXPR = {"g": "[for (q = LL_G) [q[0], q[4]]]", "b2": "span/2", "a2": "LL_A2", "sc": "sweep_corr", "E": "LL_E", "NP": "NP",
        "de": "DE_TRIM", "cg": "CG_TGT", "ld": "LD_TGT", "a3": "LL_A[1]/LL_A[0]", "a5": "LL_A[2]/LL_A[0]"}


def ll(design):
    v, _ = D.evaluate(design, EXPR)
    g = np.array(v["g"], float)
    return v, g[:, 0]/v["b2"], g[:, 1]


def vlm(design):
    m = VW.Model(design, 12, 48, flap=False)
    sc = m.sc
    L = m.lin(sc["CG_TGT"])
    al = 2.0 + (sc["cl_design"] - L["base"]["CL"])/L["da"]["CL"]
    X = m.state(L, al, 0.0)
    y = np.abs(L["s"]["y"])/(sc["span"]/2); cl = np.asarray(X["strip_cl"])
    o = np.argsort(y)
    return y[o], cl[o]


def on_grid(eta, cl, grid):
    """cl on the grid: mean of the samples in a window round each grid point (both wing halves)"""
    out = []
    for i, u in enumerate(grid):
        h = 0.03 if u not in (0, 1) else 0.04
        u0 = min(u, 0.97)
        k = (eta >= u0 - h) & (eta <= u0 + h)
        out.append(float(np.mean(cl[k])) if k.any() else float(np.interp(u0, eta, cl)))
    return np.array(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("design")
    ap.add_argument("--apply", action="store_true")
    ap.add_argument("--iter", type=int, default=6)
    ap.add_argument("--relax", type=float, default=1.8, help="over-relaxation (the local cl answers an incidence change only partly: induced feedback)")
    ap.add_argument("--tol", type=float, default=0.005, help="RMS cl difference to stop at")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    import design_io; design_io.need_controls(a.design)  # noqa: E702
    name = os.path.splitext(os.path.basename(a.design))[0]
    out = a.out or os.path.join(ROOT, "output", name, "report")
    tmp = os.path.join(ROOT, "designs", f"_sweep_{os.getpid()}.scad")
    v0, _, _ = ll(a.design)
    corr = np.array([float(np.interp(u, [p[0] for p in v0["sc"]], [p[1] for p in v0["sc"]])) if v0["sc"] else 0.0 for u in ETAS])
    hist = []
    try:
        for it in range(a.iter + 1):
            txt = f"include <{os.path.basename(a.design)}>\nsweep_corr = [{', '.join(f'[{u:g}, {c:.4f}]' for u, c in zip(ETAS, corr))}];\n"
            open(tmp, "w").write(txt)
            rel = os.path.relpath(tmp, ROOT)
            v, el, cll = ll(rel)
            ev, clv = vlm(rel)
            gl, gv = on_grid(el, cll, ETAS), on_grid(ev, clv, ETAS)
            d = gv - gl
            rms = float(np.sqrt(np.mean(d[1:-1]**2)))
            hist.append(dict(it=it, corr=corr.copy(), d=d, rms=rms, v=v, gl=gl, gv=gv))
            print(f"{name}: iteration {it}: RMS cl difference VLM - LL {rms:.4f}; LL e {v['E']:.3f}, NP {v['NP']:.1f}, "
                  f"trim {v['de']:+.2f}, A3/A1 {v['a3']:+.3f}", flush=True)
            if rms < a.tol or it == a.iter: break
            corr = corr + a.relax*d/(v["a2"]*np.pi/180)
            corr[-1] = corr[-2]                                   # (the tip itself: as next to it)
    finally:
        if os.path.exists(tmp): os.remove(tmp)
    best = min(hist, key=lambda h: h["rms"])
    val = "[" + ", ".join(f"[{u:g}, {c:.3f}]" for u, c in zip(ETAS, best["corr"])) + "]"
    h0 = hist[0]
    md = [f"# Sweep load correction: {name}", "",
          f"Spanwise cl at cl_design (elevon 0): lifting line vs VLM; sweep_corr fitted in {len(hist) - 1} iterations "
          f"(RMS difference {h0['rms']:.4f} -> {best['rms']:.4f}).", "",
          "| eta | " + " | ".join(f"{u:g}" for u in ETAS) + " |", "|---|" + "---:|"*len(ETAS),
          "| cl VLM | " + " | ".join(f"{x:.3f}" for x in best["gv"]) + " |",
          "| cl LL, uncorrected | " + " | ".join(f"{x:.3f}" for x in h0["gl"]) + " |",
          "| cl LL, corrected | " + " | ".join(f"{x:.3f}" for x in best["gl"]) + " |",
          "| sweep_corr (deg) | " + " | ".join(f"{x:+.2f}" for x in best["corr"]) + " |", "",
          "| lifting line | before | corrected |", "|---|---:|---:|"]
    for k, lab, f in (("E", "span efficiency e", "{:.3f}"), ("NP", "neutral point X (mm)", "{:.1f}"), ("cg", "target CG X (mm)", "{:.1f}"),
                      ("de", "elevon trim (deg)", "{:+.2f}"), ("ld", "trimmed L/D", "{:.2f}"), ("a3", "load A3/A1", "{:+.3f}")):
        md.append(f"| {lab} | {f.format(h0['v'][k])} | {f.format(best['v'][k])} |")
    md += ["", f"`sweep_corr = {val};`" + (" **applied**" if a.apply else " (`--apply` writes it into the design)"), ""]
    if a.apply:
        path = a.design if os.path.isabs(a.design) else os.path.join(ROOT, a.design)
        D.set_values(path, {"sweep_corr": val}, tag="tools/sweep_correct.py --apply")
        print(f"applied to {a.design}: sweep_corr")
    else:
        print(f"sweep_corr = {val};")
    os.makedirs(out, exist_ok=True)
    open(os.path.join(out, "sweep_corr.md"), "w").write("\n".join(md) + "\n")
    print(f"-> {os.path.relpath(os.path.join(out, 'sweep_corr.md'), ROOT)}")


if __name__ == "__main__":
    main()
