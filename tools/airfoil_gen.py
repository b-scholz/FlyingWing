#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Designed airfoils for the optimiser (tools/optimize_wing.py, move "afgen"): a library airfoil reshaped.

An airfoil is {"base", "t", "m", "p", "r"}:
  base  the library airfoil it starts from (airfoils/<base>.scad: its leading edge, thickness distribution and camber
        line - so a designed airfoil keeps the base's low-Re behaviour, and the start of a search flies exactly like it)
  t     thickness (% chord): the base's half-thickness scaled to it
  m, p  camber added: a NACA 4-digit mean line m % high at p (0.15 .. 0.5 of the chord; m < 0 takes camber away)
  xt    (optional) turbulator: transition forced on the upper surface at xt (fraction of the chord; 1 or absent =
        free transition); the polar is NeuralFoil's with xtr_upper = xt plus the strip's device drag
        (tools/airfoil_polar.py TURB_CD); the build guide lists the strip positions
  r     reflex added: the aft camber line bent up - an S-tail, r % deep at 2/3 of the way from REFLEX_X to the trailing
        edge, zero height and slope where it starts, rising to the trailing edge with an upward slope (r < 0: reflex
        taken away); R(u) = 27/4 u^2 (1 - u), u = (x - REFLEX_X)/(1 - REFLEX_X)
The result's reflex (reflex_of: the depth of the camber line below the chord from x = 0.6 to the trailing edge, % of the
chord - 0 for a plain cambered section such as the E387, 0.2 - 0.5 for the MH flying-wing sections, 0.7 - 0.8 for the
E186 / CJ5) is what the optimiser's reflex rule judges. The surfaces are the camber line +- the half thickness (vertical),
at the base's resampled stations; the polar is NeuralFoil's, exactly as tools/airfoil_polar.py makes it for the library.

  gen(P, name, dir)   writes <dir>/<name lower>.scad + _polar.scad (cached: skipped if present), returns the slice path
  name_of(P)          G<hash>: the name of a candidate
  reflex_of(P)        its reflex (% chord)

usage: tools/airfoil_gen.py --base MH45 --t 10 --m 0.3 --p 0.3 --r -0.3 --name WING_ROOT [--dir airfoils]
       tools/airfoil_gen.py --reflex MH45,MH80,E387     (the reflex of library airfoils)
"""
import argparse, hashlib, json, os, re, threading
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REFLEX_X = 0.6
N = 81
_lock = threading.Lock()
_busy = {}
_base = {}


def base_rows(name):
    """the base airfoil, resampled at N cosine-spaced stations: x, camber line, half thickness (fractions of the chord)"""
    if name not in _base:
        txt = open(os.path.join(ROOT, "airfoils", name.lower() + ".scad")).read()
        R = np.array([[float(v) for v in m] for m in re.findall(r"\[\s*(-?[\d.eE+-]+)\s*,\s*(-?[\d.eE+-]+)\s*,\s*(-?[\d.eE+-]+)\s*\]", txt)])
        R = R[np.argsort(R[:, 0], kind="stable")]
        x0, yu, yl = R[:, 0]/100, R[:, 1]/100, R[:, 2]/100
        t = np.linspace(0, np.pi, N); x = (1 - np.cos(t))/2
        u, l = np.interp(x, x0, yu), np.interp(x, x0, yl)
        _base[name] = (x, (u + l)/2, (u - l)/2)
    return _base[name]


def base_t(name):
    x, yc, yt = base_rows(name)
    return 100*float(np.max(2*yt))


def mean_line(x, m, p):
    m = m/100
    return np.where(x < p, m/p**2*(2*p*x - x*x), m/(1 - p)**2*(1 - 2*p + 2*p*x - x*x))


def reflex_shape(x):
    u = np.clip((x - REFLEX_X)/(1 - REFLEX_X), 0, 1)
    return 27/4*u*u*(1 - u)


def start(base):
    """the base airfoil itself as a designed one (nothing added)"""
    return {"base": base, "t": round(base_t(base), 2), "m": 0.0, "p": 0.3, "r": 0.0}


def shape(P):
    x, yc0, yt0 = base_rows(P["base"])
    yc = yc0 + mean_line(x, P["m"], P["p"]) - P["r"]/100*reflex_shape(x)
    yt = yt0*P["t"]/base_t(P["base"])
    return x, yc + yt, yc - yt


def camber_reflex(x, yc, x0=0.6):
    xx = np.linspace(x0, 1, 81); y = np.interp(xx, x, yc)
    line = y[0] + (y[-1] - y[0])*(xx - x0)/(1 - x0)
    return 100*max(0.0, float(np.max(line - y)))


def reflex_of(P):
    x, yu, yl = shape(P)
    return camber_reflex(x, (yu + yl)/2)


KEYS = ("base", "t", "m", "p", "r", "xt")


def xt_of(P):
    """the turbulator position (fraction of the chord), 1.0 = none"""
    return float(P.get("xt", 1.0)) if not isinstance(P, str) else 1.0


def params(P):
    """the generator parameters to store (xt only with a turbulator)"""
    return {k: P[k] for k in KEYS if k in P and not (k == "xt" and xt_of(P) >= 1)}


def name_of(P, ncrit=9.0):
    key = {"base": P["base"], **{k: round(float(P[k]), 4) for k in "tmpr"}}
    if xt_of(P) < 1: key["xt"] = round(xt_of(P), 4)            # (names without a turbulator stay as they were)
    if ncrit != 9.0: key["ncrit"] = ncrit
    return "G" + hashlib.md5(json.dumps(key, sort_keys=True).encode()).hexdigest()[:8].upper()


def describe(P):
    return (f"{P['base']} reshaped: t {P['t']:g} %, camber {P['m']:+g} % at {P['p']:g}, reflex {P['r']:+g} % -> reflex {reflex_of(P):.2f} %"
            + (f", turbulator at {100*xt_of(P):g} %" if xt_of(P) < 1 else ""))


def gen(P, name, d, ncrit=9.0):
    """the slice and polar files of airfoil P as <d>/<name>.scad, <name>_polar.scad (cached: skipped if present);
    ncrit: the polar's NeuralFoil n_crit (9: the design polars; others for tools/robustness.py)"""
    fs = os.path.join(d, name.lower() + ".scad"); fp = fs[:-5] + "_polar.scad"
    with _lock:
        ev = _busy.get(name)
        if ev is None:
            if os.path.exists(fp):
                return fs
            ev = _busy[name] = threading.Event(); mine = True
        else:
            mine = False
    if not mine:
        ev.wait(); return fs
    try:
        import airfoil_polar as ap                 # (NeuralFoil: imported on first use)
        x, yu, yl = shape(P)
        rows = "\n".join(f"    {',' if i else ' '}[ {100*a:.6f}, {100*b:.6f}, {100*c:.6f} ]" for i, (a, b, c) in enumerate(zip(x, yu, yl)))
        os.makedirs(d, exist_ok=True)
        tmp = fs + f".{os.getpid()}.{threading.get_ident()}.tmp"
        open(tmp, "w").write(f"// {name}: designed airfoil (tools/airfoil_gen.py), {describe(P)}. Rows: [x%, upper y%, lower y%]\n"
                             f"// params {json.dumps(params(P))}\n"
                             f"function airfoil_{name}_slice () = [\n{rows}\n];\n")
        os.replace(tmp, fs)
        coords = np.concatenate([np.stack([x[::-1], yu[::-1]], 1), np.stack([x[1:], yl[1:]], 1)])
        tc = 100*float(np.max(yu - yl))
        cm_ac, a0, cds, clmax, conf, _ = ap.table(coords, ncrit, xt_of(P))
        tmp = fp + f".{os.getpid()}.{threading.get_ident()}.tmp"
        open(tmp, "w").write(ap.polar_text(name, tc, cm_ac, a0, cds, clmax, conf, ncrit, f"tools/airfoil_gen.py ({describe(P)})",
                                           xt_of(P)))
        os.replace(tmp, fp)
        return fs
    finally:
        with _lock:
            _busy.pop(name, None)
        ev.set()


def polar_head(fp):
    """t/c, cm_ac, alpha0 of a polar file"""
    m = re.search(r"_polar\s*\(\)\s*=\s*\[\s*([-\d.eE+]+),\s*([-\d.eE+]+),\s*([-\d.eE+]+)", open(fp).read())
    return [float(v) for v in m.groups()]


def main():
    ap_ = argparse.ArgumentParser()
    ap_.add_argument("--base"); ap_.add_argument("--t", type=float); ap_.add_argument("--m", type=float, default=0)
    ap_.add_argument("--p", type=float, default=0.3); ap_.add_argument("--r", type=float, default=0)
    ap_.add_argument("--xt", type=float, default=1.0, help="turbulator: forced transition (upper surface) at this chord fraction")
    ap_.add_argument("--name"); ap_.add_argument("--dir", default="airfoils")
    ap_.add_argument("--reflex", help="print the reflex (%% chord) of these library airfoils (comma list)")
    a = ap_.parse_args()
    if a.reflex:
        for n in a.reflex.split(","):
            x, yc, yt = base_rows(n)
            print(f"{n}: reflex {camber_reflex(x, yc):.3f} %, t/c {base_t(n):.2f} %")
        return
    P = {"base": a.base, "t": a.t if a.t else round(base_t(a.base), 2), "m": a.m, "p": a.p, "r": a.r, "xt": a.xt}
    fs = gen(P, a.name, a.dir if os.path.isabs(a.dir) else os.path.join(ROOT, a.dir))
    print(a.name, describe(P), "-> t/c, cm_ac, alpha0", polar_head(fs[:-5] + "_polar.scad"), fs)


if __name__ == "__main__":
    import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    main()
