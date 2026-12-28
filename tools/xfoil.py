#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""XFOIL driver: viscous polars of an airfoil (Selig-order coordinates) by Mark Drela's XFOIL 6.99.

XFOIL: $XFOIL, else .tools/xfoil (tools/build_xfoil.sh builds it), else `xfoil` on the PATH (available() says whether
one is there). One XFOIL process per Reynolds number (run in parallel): 200 panels (PPAR), Ncrit (VPAR N), forced
transition (VPAR XTR, upper / lower), 300 iterations per point; the alpha sweep runs up from 0 and, restarted at 0, down,
so the boundary layer is always carried over from a converged neighbour. Unconverged points are simply missing.

  polar(coords, re, alphas, ncrit=9, xtr=(1, 1)) -> dict(alpha, CL, CD, CM, xtr_top) (numpy arrays, sorted by alpha)
  polars(coords, res, alphas, ...) -> [polar per Re] (parallel)

  python3 tools/xfoil.py airfoils/mh60.scad 100000        # quick look: the polar at one Re
"""
import os
import shutil
import subprocess
import tempfile
import concurrent.futures as cf

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def exe():
    if os.environ.get("FW_EXTERNAL") == "0":             # (the standard run, tools/pipeline.py)
        return None
    for p in (os.environ.get("XFOIL"), os.path.join(ROOT, ".tools", "xfoil"), shutil.which("xfoil")):
        if p and os.path.isfile(p) and os.access(p, os.X_OK):
            return p
    return None


def available():
    return exe() is not None


def _seq(a0, a1, da):
    n = int(round(abs(a1 - a0)/da))
    return [a0 + np.sign(a1 - a0)*da*k for k in range(1, n + 1)]


def commands(re, alphas, ncrit=9.0, xtr=(1.0, 1.0)):
    """the XFOIL keystrokes for one viscous polar of a.dat into p.txt: from alpha 0 up through the positive alphas,
    then re-initialised from 0 down through the negative ones (both branches start attached)"""
    alphas = np.asarray(sorted(alphas), float)
    up = [a for a in alphas if a > 0]
    dn = [a for a in alphas[::-1] if a < 0]
    cmd = ["PLOP", "G F", "", "LOAD a.dat", "PPAR", "N 200", "", "",
           "OPER", f"VISC {re:.0f}", "VPAR", f"N {ncrit:g}", f"XTR {xtr[0]:g} {xtr[1]:g}", "", "ITER 300",
           "PACC", "p.txt", "", "ALFA 0"]
    cmd += [f"ALFA {a:g}" for a in up]
    cmd += ["INIT", "ALFA 0"] + [f"ALFA {a:g}" for a in dn]
    return cmd + ["PACC", "", "QUIT"]


def dat_text(coords, name="af"):
    """an airfoil file (Selig order) as XFOIL reads it"""
    return name + "\n" + "".join(f"{p[0]:.6f} {p[1]:.6f}\n" for p in coords)


EMPTY = ("alpha", "CL", "CD", "CM", "xtr_top")


def parse_polar(text):
    """XFOIL's saved polar (PACC) -> dict of arrays alpha, CL, CD, CM, xtr_top, sorted by alpha, one row per alpha"""
    rows = []
    for line in text.splitlines():
        v = line.split()
        if len(v) >= 7:
            try:
                rows.append([float(t) for t in v[:7]])
            except ValueError:
                pass
    if not rows:
        return {k: np.array([]) for k in EMPTY}
    r = np.array(rows)
    _, k = np.unique(np.round(r[:, 0], 4), return_index=True)        # (alpha 0 is there twice)
    r = r[k]; r = r[np.argsort(r[:, 0])]
    return dict(alpha=r[:, 0], CL=r[:, 1], CD=r[:, 2], CM=r[:, 4], xtr_top=r[:, 5])


def polar(coords, re, alphas, ncrit=9.0, xtr=(1.0, 1.0), timeout=120):
    """XFOIL polar at one Re over the alphas (a regular grid, containing values both sides of 0 is best)"""
    x = exe()
    if x is None:
        raise RuntimeError("no XFOIL (tools/build_xfoil.sh, or set $XFOIL)")
    with tempfile.TemporaryDirectory() as d:                   # (relative names: XFOIL truncates long paths)
        open(os.path.join(d, "a.dat"), "w").write(dat_text(coords))
        try:
            subprocess.run([x], input="\n".join(commands(re, alphas, ncrit, xtr)) + "\n", text=True, cwd=d,
                           capture_output=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            pass
        pol = os.path.join(d, "p.txt")
        return parse_polar(open(pol).read() if os.path.exists(pol) else "")


def polars(coords, res, alphas, ncrit=9.0, xtr=(1.0, 1.0), jobs=None):
    with cf.ThreadPoolExecutor(jobs or min(len(res), os.cpu_count() or 4)) as ex:
        return list(ex.map(lambda re_: polar(coords, re_, alphas, ncrit, xtr), res))


if __name__ == "__main__":
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import airfoil_polar as AP
    name, coords, tc = AP.load(sys.argv[1])
    p = polar(coords, float(sys.argv[2]), np.arange(-6, 14.01, 0.5))
    print(f"{name} t/c {tc:.2f} % Re {float(sys.argv[2]):.0f}: {len(p['alpha'])} points")
    for a, cl, cd, cm in zip(p["alpha"], p["CL"], p["CD"], p["CM"]):
        print(f"  {a:6.2f}  {cl:7.4f}  {cd:8.5f}  {cm:+.4f}")
