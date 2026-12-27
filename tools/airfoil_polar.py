#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Polar table for an airfoil file, used by lib/estimate.scad.

Reads airfoils/<name>.scad (rows [x%, upper y%, lower y%]), runs NeuralFoil (a neural
surrogate of XFOIL, https://github.com/peterdsharpe/NeuralFoil) over an alpha sweep at
several Reynolds numbers and writes airfoils/<name>_polar.scad:

  function airfoil_<NAME>_polar() =
    [t_c %, cm_ac, alpha0 deg, [Re ...], [cl ...], [[cd(cl) at Re0], [cd(cl) at Re1], ...], [cl_max at Re ...]];

cd beyond the attached-flow range is extrapolated with a steep penalty, so the estimate
never picks a stalled section silently.

Engines (--engine): neuralfoil (default); xfoil: XFOIL 6.99 itself (tools/xfoil.py, tools/build_xfoil.sh) over a
0.5 deg sweep - per Re where XFOIL's attached branch is incomplete (too few converged points, no zero lift, or no
maximum inside the sweep) NeuralFoil fills in; the header says which Re came from which.

usage: python3 tools/airfoil_polar.py airfoils/mh60.scad [--ncrit 9] [--xtr 0.4] [--engine xfoil]   (--xtr: turbulator, upper surface)
       (needs `pip install neuralfoil`; e.g. in a venv: python3 -m venv /tmp/nf && /tmp/nf/bin/pip install neuralfoil)
"""
import os, re, sys
import numpy as np
import neuralfoil as nf

RE = [30e3, 50e3, 75e3, 100e3, 150e3, 200e3, 300e3, 500e3]
CL = [round(c, 3) for c in np.arange(-0.2, 1.201, 0.05)]
ALPHA = np.arange(-8, 14.01, 0.25)


def load(fn):
    txt = open(fn).read()
    name = re.search(r"function\s+airfoil_(\w+)_slice", txt).group(1)
    rows = np.array([[float(v) for v in m] for m in
                     re.findall(r"\[\s*(-?[\d.eE+-]+)\s*,\s*(-?[\d.eE+-]+)\s*,\s*(-?[\d.eE+-]+)\s*\]", txt)])
    coords, tc = coords_of(rows)
    return name, coords, tc


def coords_of(rows):
    """Selig-order coordinates (cosine-resampled) and t/c % of slice rows [x %, upper y %, lower y %]"""
    rows = np.asarray(rows, float)
    rows = rows[np.argsort(rows[:, 0])]
    x, yu, yl = rows[:, 0]/100, rows[:, 1]/100, rows[:, 2]/100
    # Selig order: upper TE -> LE -> lower TE, cosine-resampled
    t = np.linspace(0, np.pi, 81); xs = (1 - np.cos(t))/2
    u = np.interp(xs, x, yu); l = np.interp(xs, x, yl)
    coords = np.concatenate([np.stack([xs[::-1], u[::-1]], 1), np.stack([xs[1:], l[1:]], 1)])
    return coords, 100*np.max(u - l)


TURB_CD = 0.0004      # device drag of a turbulator strip (zig-zag tape ~0.3 mm on a 100 - 250 mm chord), added to cd


XF_ALPHA = np.arange(-8, 14.01, 0.5)


def xfoil_ok(p):
    """XFOIL's sweep usable as the attached branch: enough points, zero lift crossed, cl_max inside the sweep"""
    a, cl = p["alpha"], p["CL"]
    if len(a) < 20 or cl.min() > 0 or cl.max() < 0.3:
        return False
    k1 = int(np.argmax(cl))
    return a[k1] < a[-1] - 0.75 and a[-1] - a[0] > 12


def sweeps(coords, ncrit=9.0, xtr=1.0, engine="neuralfoil"):
    """per Re: (alpha, cl, cd, cm, confidence, source)"""
    out = [None]*len(RE)
    if engine == "xfoil":
        import xfoil as XF
        for j, p in enumerate(XF.polars(coords, RE, XF_ALPHA, ncrit, (xtr, 1.0))):
            if xfoil_ok(p):
                out[j] = (p["alpha"], p["CL"], p["CD"] + (TURB_CD if xtr < 1 else 0.0), p["CM"], 1.0, "xfoil")
    for j, re_ in enumerate(RE):
        if out[j] is None:
            a = nf.get_aero_from_coordinates(coords, alpha=ALPHA, Re=re_, n_crit=ncrit, xtr_upper=xtr, model_size="xlarge")
            out[j] = (ALPHA, np.asarray(a["CL"]), np.asarray(a["CD"]) + (TURB_CD if xtr < 1 else 0.0), np.asarray(a["CM"]),
                      np.asarray(a["analysis_confidence"]), "neuralfoil")
    return out


def table(coords, ncrit=9.0, xtr=1.0, engine="neuralfoil"):
    """polar of Selig-order coordinates: (cm_ac, alpha0, cd[Re][cl], cl_max[Re], confidence[Re], source[Re]).
    xtr < 1: transition forced on the upper surface at xtr (a turbulator there; its device drag TURB_CD added)"""
    cds, clmax, conf, src = [], [], [], []
    a0, cm_ac = 0.0, 0.0
    for re_, (al, cl, cd, cm, cf_, so) in zip(RE, sweeps(coords, ncrit, xtr, engine)):
        k1 = int(np.argmax(cl))                      # attached branch: up to cl_max
        k0 = int(np.argmin(cl[:k1 + 1]))
        clb, cdb = cl[k0:k1 + 1], cd[k0:k1 + 1]
        o = np.argsort(clb, kind="stable") if so == "xfoil" else np.arange(len(clb))   # (XFOIL: kinks of a laminar bubble)
        clb, cdb = clb[o], cdb[o]
        row = []
        for c in CL:
            if c < clb[0]:   row.append(float(cdb[0] + 0.2*(clb[0] - c)**2 + 0.05*(clb[0] - c)))
            elif c > clb[-1]: row.append(float(cdb[-1] + 0.5*(c - clb[-1]) + 2*(c - clb[-1])**2))
            else:            row.append(float(np.interp(c, clb, cdb)))
        cds.append(row); clmax.append(float(cl[k1])); src.append(so)
        conf.append(float(np.mean(np.asarray(cf_)[k0:k1 + 1])) if np.ndim(cf_) else float(cf_))
        if re_ == 150e3:
            a0 = float(np.interp(0, clb, al[k0:k1 + 1][o]))
            sel = (cl[k0:k1 + 1] > 0.15) & (cl[k0:k1 + 1] < 0.65)
            cm_ac = float(np.mean(cm[k0:k1 + 1][sel]))
    return cm_ac, a0, cds, clmax, conf, src


def polar_text(name, tc, cm_ac, a0, cds, clmax, conf, ncrit, src, xtr=1.0, engines=None):
    f = lambda v: "[" + ", ".join(f"{x:.5g}" for x in v) + "]"
    trip = f", turbulator at {100*xtr:g} % (upper surface)" if xtr < 1 else ""
    nx = sum(e == "xfoil" for e in engines or [])
    eng = ("NeuralFoil xlarge (XFOIL surrogate)" if not nx else "XFOIL 6.99" if nx == len(engines) else
           "XFOIL 6.99 at Re " + ", ".join(f"{r/1e3:g}k" for r, e in zip(RE, engines) if e == "xfoil") + ", NeuralFoil xlarge at the others")
    return (f"// {name} polar table, {eng}, n_crit {ncrit:g}{trip}; generated by\n"
            f"// {src}. Mean analysis confidence per Re{' (NeuralFoil; XFOIL 1)' if nx else ''}: {f(conf)}\n"
            f"// [t/c %, cm_ac, alpha0 deg, Re list, cl list, cd[Re][cl], cl_max per Re]\n"
            f"function airfoil_{name}_polar () = [{tc:.3f}, {cm_ac:.5f}, {a0:.3f},\n  {f(RE)},\n  {f(CL)},\n  [\n"
            + ",\n".join("   " + f(r) for r in cds) + f"\n  ],\n  {f(clmax)}];\n")


def main():
    args = sys.argv[1:]; ncrit = 9.0; xtr = 1.0; engine = "neuralfoil"
    if "--engine" in args:
        i = args.index("--engine"); engine = args[i + 1]; del args[i:i + 2]
    if "--ncrit" in args:
        i = args.index("--ncrit"); ncrit = float(args[i + 1]); del args[i:i + 2]
    if "--xtr" in args:
        i = args.index("--xtr"); xtr = float(args[i + 1]); del args[i:i + 2]
    fn = args[0]
    name, coords, tc = load(fn)
    cm_ac, a0, cds, clmax, conf, src = table(coords, ncrit, xtr, engine)
    out = os.path.join(os.path.dirname(fn), os.path.basename(fn).replace(".scad", "_polar.scad"))
    cmd = f"tools/airfoil_polar.py {fn}" + (f" --engine {engine}" if engine != "neuralfoil" else "")
    open(out, "w").write(polar_text(name, tc, cm_ac, a0, cds, clmax, conf, ncrit, cmd, xtr, src))
    f = lambda v: "[" + ", ".join(f"{x:.5g}" for x in v) + "]"
    print(f"{name}: t/c {tc:.2f} %, cm_ac {cm_ac:+.4f}, alpha0 {a0:+.2f} deg, cl_max {f(clmax)}, confidence {f(conf)}, "
          f"{sum(e == 'xfoil' for e in src)}/{len(src)} Re from XFOIL -> {out}")


if __name__ == "__main__":
    main()
