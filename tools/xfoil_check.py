#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""XFOIL cross-check of the NeuralFoil polars: the design's own wing sections and elevon sections, at its flight Re.

Every airfoil number of the analyses (lib/estimate.scad's polar tables, tools/vlm_wing.py's strip drag, cl_max and
elevon polars, the optimisers) comes from NeuralFoil, a neural-network surrogate of XFOIL. It is least certain at low Re
(laminar separation bubbles), where the 1 m designs fly. This check runs XFOIL 6.99 itself (tools/xfoil.py) beside
NeuralFoil on the sections the VLM actually uses (tools/vlm_wing.export: the blended section of each strip):

  * wing sections at eta 0, 1/3, 2/3 and the tip (elevon undeflected), at the strip's Re for CL 0.25, cl_design and 0.6:
    zero-lift angle, lift slope, cm at cl 0.3, cd at cl 0.2 / 0.4 / 0.6 (each at its own CL point's Re), cl_max;
  * the elevon sections (inboard and outboard elevon end) at the cruise Re: the lift change of +-5 / +-10 deg at the
    section's cl 0.35 incidence as a fraction of thin-airfoil theory (the VLM's effective-deflection factor), the moment
    change, and the drag growth cd(delta)/cd(0) at cl 0.35.

Flags (DIFF): |d alpha0| > 0.5 deg, |d cm| > 0.01, cd off by > 15 %, |d cl_max| > 0.1, elevon factor off by > 15 %;
points where XFOIL does not converge are shown as "-". The verdict says whether the tables should come from XFOIL
(tools/airfoil_polar.py --engine xfoil).

  python3 tools/xfoil_check.py designs/wing1000_fin_motor_bodyservo.scad --out output/wing1000_fin_motor_bodyservo/report      # -> xfoil.md, xfoil.json
"""
import argparse
import json
import os
import sys

import numpy as np
import neuralfoil as nf

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlm_wing as VW  # noqa: E402
import xfoil as XF  # noqa: E402

ALPHA = np.arange(-6, 14.01, 0.5)
LIM = dict(a0=0.5, cm=0.01, cd=0.15, clmax=0.1, eta=0.15)
DEFL = [-10, -5, 5, 10]
CL_REF = 0.35


def coords(r, d=0.0):
    return VW.deflect(r[12], r[13], r[5], d) if d else VW.deflect(r[12], r[13], 1.0, 0.0)


def nf_polar(c, re):
    a = nf.get_aero_from_coordinates(c, alpha=ALPHA, Re=re, n_crit=9, model_size="xlarge")
    return dict(alpha=ALPHA, CL=np.asarray(a["CL"]), CD=np.asarray(a["CD"]), CM=np.asarray(a["CM"]))


def attached(p):
    """the attached branch (zero lift .. cl_max) of a polar, sorted by cl"""
    a, cl, cd, cm = p["alpha"], p["CL"], p["CD"], p["CM"]
    if len(a) < 6:
        return None
    k1 = int(np.argmax(cl)); k0 = int(np.argmin(cl[:k1 + 1]))
    if k1 - k0 < 4:
        return None
    s = slice(k0, k1 + 1); o = np.argsort(cl[s], kind="stable")
    return dict(alpha=a[s][o], CL=cl[s][o], CD=cd[s][o], CM=cm[s][o], clmax=float(cl[k1]), a_max=float(a[k1]))


def metrics(p):
    b = attached(p)
    if b is None:
        return None
    cl, a = b["CL"], b["alpha"]
    at = lambda v, k: float(np.interp(v, cl, b[k])) if cl[0] <= v <= cl[-1] else None
    a0 = at(0.0, "alpha")
    sel = (a >= (a0 if a0 is not None else 0)) & (a <= (a0 if a0 is not None else 0) + 4)
    cla = float(np.polyfit(a[sel], cl[sel], 1)[0]) if sel.sum() >= 3 else None
    return dict(a0=a0, cla=cla, cm=at(0.3, "CM"), cd={c: at(c, "CD") for c in (0.2, 0.4, 0.6)}, clmax=b["clmax"])


def flight_re(sc, c_mm, CL):
    W = sc["AUW"]/1000*VW.G0
    V = np.sqrt(2*W/(VW.RHO*sc["AREA"]/1e6*CL))
    return V*c_mm/1000/sc["NU"]


def elevon_factor(r, base, defl):
    """per deflection: (viscous lift change / thin-airfoil, dcm, cd ratio) for NeuralFoil and XFOIL (polars given)"""
    out = {}
    for eng in ("nf", "xf"):
        b0 = attached(base[eng])
        if b0 is None or not (b0["CL"][0] <= CL_REF <= b0["CL"][-1]):
            out[eng] = None; continue
        a_ref = float(np.interp(CL_REF, b0["CL"], b0["alpha"])); cm0 = float(np.interp(CL_REF, b0["CL"], b0["CM"]))
        cd0 = float(np.interp(CL_REF, b0["CL"], b0["CD"]))
        rows = []
        for d, p in zip(DEFL, defl[eng]):
            b = attached(p)
            ok = b is not None and b["alpha"].min() <= a_ref <= b["alpha"].max()
            if not ok:
                rows.append(None); continue
            o = np.argsort(b["alpha"])
            dcl = float(np.interp(a_ref, b["alpha"][o], b["CL"][o])) - CL_REF
            dcm = float(np.interp(a_ref, b["alpha"][o], b["CM"][o])) - cm0
            cdr = float(np.interp(CL_REF, b["CL"], b["CD"]))/cd0 if b["CL"][0] <= CL_REF <= b["CL"][-1] else None
            rows.append(dict(eta=dcl/(VW.thin_dcl(r[5])*np.radians(d)), dcm=dcm, cdr=cdr))
        out[eng] = rows
    return out


def check(design, jobs=None):
    """all XFOIL runs (sections x CL points, elevon sections x deflections) in one pool"""
    import concurrent.futures as cf
    st, pol, sc, mp = VW.export(design, 32)
    S = sc["span"]/2 - sc["bw"]
    wing = [r for r in st if r[0] >= sc["bw"] - 1e-6]
    pick = lambda eta: min(wing, key=lambda r: abs((r[0] - sc["bw"])/S - eta))
    cls = [0.25, sc["cl_design"], 0.6]
    er = [r for r in wing if r[6] == 1]
    ex = cf.ThreadPoolExecutor(jobs or os.cpu_count() or 4)
    secs = []
    for eta in (0.0, 1/3, 2/3, 0.97):
        r = pick(eta); c = coords(r)
        res = [flight_re(sc, r[2], CL) for CL in cls]
        secs.append((r, c, res, [ex.submit(XF.polar, c, re_, ALPHA) for re_ in res]))
    els = []
    for r in ([er[0], er[-1]] if er else []):
        re_ = flight_re(sc, r[2], sc["cl_design"])
        els.append((r, re_, ex.submit(XF.polar, coords(r), re_, ALPHA),
                    [ex.submit(XF.polar, coords(r, d), re_, np.arange(-10, 16.01, 0.5)) for d in DEFL]))
    out_s = []
    for r, c, res, fx in secs:
        rows = [dict(CL=CL, re=re_, nf=metrics(nf_polar(c, re_)), xf=(lambda xp: metrics(xp) if len(xp["alpha"]) else None)(f.result()))
                for CL, re_, f in zip(cls, res, fx)]
        out_s.append(dict(eta=(r[0] - sc["bw"])/S, y=r[0], chord=r[2], rows=rows))
    out_e = []
    for r, re_, f0, fd in els:
        base = {"nf": nf_polar(coords(r), re_), "xf": f0.result()}
        defl = {"nf": [nf_polar(coords(r, d), re_) for d in DEFL], "xf": [f.result() for f in fd]}
        out_e.append(dict(eta=(r[0] - sc["bw"])/S, chord=r[2], hinge=r[5], re=re_, f=elevon_factor(r, base, defl)))
    ex.shutdown()
    return dict(design=design, cl_design=sc["cl_design"], sections=out_s, elevons=out_e)


def rel(a, b):
    return None if a is None or b is None or b == 0 else (a - b)/abs(b)


def diffs(R):
    """flags: (what, nf, xf)"""
    out = []
    for s in R["sections"]:
        for row in s["rows"]:
            n, x = row["nf"], row["xf"]
            if n is None or x is None:
                continue
            where = f"eta {s['eta']:.2f}, Re {row['re']/1e3:.0f}k"
            if n["a0"] is not None and x["a0"] is not None and abs(n["a0"] - x["a0"]) > LIM["a0"]:
                out.append((f"{where}: zero-lift angle", f"{n['a0']:+.2f}", f"{x['a0']:+.2f}"))
            if n["cm"] is not None and x["cm"] is not None and abs(n["cm"] - x["cm"]) > LIM["cm"]:
                out.append((f"{where}: cm at cl 0.3", f"{n['cm']:+.4f}", f"{x['cm']:+.4f}"))
            c = {0.25: 0.2, 0.6: 0.6}.get(row["CL"], 0.4)       # cd at this CL point's own cl
            e = rel(n["cd"][c], x["cd"][c])
            if e is not None and abs(e) > LIM["cd"]:
                out.append((f"{where}: cd at cl {c}", f"{n['cd'][c]:.5f}", f"{x['cd'][c]:.5f}"))
            if abs(n["clmax"] - x["clmax"]) > LIM["clmax"]:
                out.append((f"{where}: cl_max", f"{n['clmax']:.2f}", f"{x['clmax']:.2f}"))
    for e in R["elevons"]:
        if not e["f"].get("nf") or not e["f"].get("xf"):
            continue
        for d, n, x in zip(DEFL, e["f"]["nf"], e["f"]["xf"]):
            if n and x and abs(rel(n["eta"], x["eta"])) > LIM["eta"]:
                out.append((f"elevon eta {e['eta']:.2f}, {d:+d} deg: lift-change factor", f"{n['eta']:.2f}", f"{x['eta']:.2f}"))
    return out


def report(R):
    f = lambda v, fmt: "-" if v is None else format(v, fmt)
    L = [f"# XFOIL cross-check: {os.path.basename(R['design'])}", "",
         "NeuralFoil (xlarge, the analyses' polars) against XFOIL 6.99 (n_crit 9, 200 panels) on the design's own blended "
         "sections (tools/vlm_wing.export), at each strip's Re for CL 0.25, cl_design and 0.6. \"-\": no converged "
         "attached branch there.", "", "## Wing sections", "",
         "| section | CL (Re) | alpha0 NF / XF | cl_a /deg NF / XF | cm(0.3) NF / XF | cd(0.2 / 0.4 / 0.6) NF | XF | cl_max NF / XF |",
         "|---|---|---|---|---|---|---|---|"]
    for s in R["sections"]:
        for row in s["rows"]:
            n, x = row["nf"] or {}, row["xf"] or {}
            cd = lambda m: " / ".join(f(m.get("cd", {}).get(c), ".4f") for c in (0.2, 0.4, 0.6)) if m else "-"
            L.append(f"| eta {s['eta']:.2f} (c {s['chord']:.0f} mm) | {row['CL']:.2f} ({row['re']/1e3:.0f}k) | "
                     f"{f(n.get('a0'), '+.2f')} / {f(x.get('a0'), '+.2f')} | {f(n.get('cla'), '.4f')} / {f(x.get('cla'), '.4f')} | "
                     f"{f(n.get('cm'), '+.4f')} / {f(x.get('cm'), '+.4f')} | {cd(n)} | {cd(x)} | "
                     f"{f(n.get('clmax'), '.2f')} / {f(x.get('clmax'), '.2f')} |")
    if R["elevons"]:
        L += ["", "## Elevon sections (cruise Re)", "",
              "Lift change at the section's cl 0.35 incidence as a fraction of thin-airfoil theory (the VLM's effective-"
              "deflection factor), moment change, drag growth cd(delta)/cd(0) at cl 0.35.", "",
              "| section | deflection | factor NF / XF | dcm NF / XF | cd ratio NF / XF |", "|---|---:|---|---|---|"]
        for e in R["elevons"]:
            n = e["f"].get("nf") or [None]*len(DEFL); x = e["f"].get("xf") or [None]*len(DEFL)
            for d, a, b in zip(DEFL, n, x):
                a, b = a or {}, b or {}
                L.append(f"| eta {e['eta']:.2f} (c {e['chord']:.0f} mm, hinge {100*e['hinge']:.0f} %, Re {e['re']/1e3:.0f}k) | {d:+d}° | "
                         f"{f(a.get('eta'), '.2f')} / {f(b.get('eta'), '.2f')} | {f(a.get('dcm'), '+.4f')} / {f(b.get('dcm'), '+.4f')} | "
                         f"{f(a.get('cdr'), '.2f')} / {f(b.get('cdr'), '.2f')} |")
    D = diffs(R)
    L += ["", "## Verdict", ""]
    if not D:
        L.append("- OK: NeuralFoil within the limits of XFOIL everywhere checked")
    else:
        L.append(f"- DIFF in {len(D)} values (NeuralFoil -> XFOIL):")
        L += [f"  - {w}: {a} -> {b}" for w, a, b in D]
        L.append("- The polar tables of these airfoils can come from XFOIL: `tools/airfoil_polar.py airfoils/<name>.scad --engine xfoil`.")
    L += ["", f"*Limits: zero-lift angle {LIM['a0']} deg, cm {LIM['cm']}, cd {100*LIM['cd']:.0f} %, cl_max {LIM['clmax']}, "
          f"elevon factor {100*LIM['eta']:.0f} %.*", ""]
    return "\n".join(L), D


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("designs", nargs="+")
    ap.add_argument("--out", default=None, help="report directory (xfoil.md, xfoil.json); default: print")
    a = ap.parse_args()
    if not XF.available():
        print("xfoil_check: XFOIL not found (tools/build_xfoil.sh, or set $XFOIL): skipped", file=sys.stderr)
        if a.out:
            os.makedirs(a.out, exist_ok=True)
            open(os.path.join(a.out, "xfoil.md"), "w").write("# XFOIL cross-check\n\nSkipped: XFOIL not found (`make xfoil-build`).\n")
        return
    for d in a.designs:
        R = check(d)
        md, D = report(R)
        if a.out:
            os.makedirs(a.out, exist_ok=True)
            open(os.path.join(a.out, "xfoil.md"), "w").write(md)
            json.dump(dict(R, diffs=D), open(os.path.join(a.out, "xfoil.json"), "w"), indent=1, default=float)
            print(f"xfoil check -> {a.out}/xfoil.md ({'OK' if not D else f'{len(D)} DIFF'})")
        else:
            print(md)


if __name__ == "__main__":
    main()
