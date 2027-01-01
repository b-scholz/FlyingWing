#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Robustness of a design to build and model errors: CG, twist, Reynolds number and transition (Ncrit).

The design on the AeroSandbox VLM with the NeuralFoil station polars (tools/vlm_wing.py, the loaded shape), the CG
placed for target_sm on the nominal VLM neutral point and then held (it is where the builder balanced it). Cases:
  CG         the CG off by -/+ --cg (% MAC; - = forward)
  twist      the tip twisted -/+ --twist deg (+ nose down, linear from the root face: a warped build, a wrong jig)
  Re         the Reynolds number x 0.8 / 1.25 (air temperature / altitude, a lighter or heavier build; viscous terms)
  Ncrit      the station polars made again at n_crit 5 (turbulent air, rough surface) and 12 (calm air, smooth skin)
             instead of 9 (NeuralFoil; designed airfoils keep their turbulator)
Per case: trimmed L/D and elevon at cl_design, static margin, the trimmed stall CL with its first-stall station,
the tip-stall margin, Dutch roll damping, spiral time to double. Flags: elevon beyond +-trim limit, static margin below
--sm-min, first stall outboard of eta 0.7 or tip margin below 0.05, Dutch roll zeta < 0.02, spiral doubling < 8 s.

  python3 tools/robustness.py designs/wing1000_fin_motor_bodyservo.scad [--out output/wing1000_fin_motor_bodyservo/report]    -> robustness.md
"""
import argparse, copy, os, sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlm_wing as VW           # noqa: E402
import avl_check as AC          # noqa: E402
import design_io as D           # noqa: E402

ROOT = D.ROOT


def ncrit_polars(design, m, ncrit):
    """the station polars (m.pol order) made again at ncrit"""
    import airfoil_polar as ap
    import optimize_wing as ow
    v, _ = D.evaluate(design, {"rows": "[for (a = airfoils) a[1]]"})
    try:
        afs, _ = ow.design_start(os.path.relpath(design, ROOT) if os.path.isabs(design) else design)
        xts = [float(a.get("xt", 1.0)) if isinstance(a, dict) else 1.0 for a in afs["af"]]
    except Exception:
        xts = []
    out = []
    for i, rows in enumerate(v["rows"]):
        coords, tc = ap.coords_of(rows)
        xt = xts[i] if i < len(xts) else 1.0
        cm_ac, a0, cds, clmax, conf, _ = ap.table(coords, ncrit, xt)
        out.append([tc, cm_ac, a0, list(ap.RE), list(ap.CL), cds, clmax])
    return out


def metrics(m, cg, trim_max):
    sc = m.sc; CL = sc["cl_design"]
    P = m.perf(CL, cg)
    xnp, _ = m.np_x(cg)
    D_ = VW.derivs(m, CL, cg); M = VW.modes(m, cg, CL, D_)
    S = AC.lat_summary(M)
    ts = AC.tip_stall(m, cg)
    r = dict(LD=P["LD"], de=P["de"], sm=(xnp - cg)/sc["MAC"]*100, clst=ts["CL_stall"], eta=ts["eta_first"],
             tip=ts["margin"], dr=S["dr_zeta"], sp=S["spiral_t2"])
    flags = []
    if abs(r["de"]) > trim_max: flags.append("trim")
    if r["eta"] >= AC.ETA_TIP or r["tip"] < 0.05: flags.append("tip stall")
    if r["dr"] < 0.02: flags.append("Dutch roll")
    if r["sp"] < 8: flags.append("spiral")
    r["flags"] = flags
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("design")
    ap.add_argument("--out", default=None)
    ap.add_argument("--cg", type=float, default=3.0, help="CG error (%% MAC)")
    ap.add_argument("--twist", type=float, default=0.5, help="tip twist error (deg)")
    ap.add_argument("--re", default="0.8,1.25", help="Reynolds number factors")
    ap.add_argument("--ncrit", default="5,12")
    ap.add_argument("--trim-max", type=float, default=6.0, help="elevon trim flag (deg)")
    ap.add_argument("--sm-min", type=float, default=4.0)
    ap.add_argument("--nc", type=int, default=10)
    ap.add_argument("--ns", type=int, default=32)
    a = ap.parse_args()
    import design_io; design_io.need_controls(a.design)  # noqa: E702
    name = os.path.splitext(os.path.basename(a.design))[0]
    out = a.out or os.path.join(ROOT, "output", name, "report")
    m0 = VW.Model(a.design, a.nc, a.ns, flap=False); sc = m0.sc
    sm = sc["target_sm"]
    xnp, _ = m0.np_x(sc["CG_TGT"]); xnp, _ = m0.np_x(xnp - sm/100*sc["MAC"])
    cg = xnp - sm/100*sc["MAC"]
    cases = [("nominal", m0, cg)]
    for d in (-a.cg, a.cg):
        cases.append((f"CG {d:+g} % MAC ({'aft' if d > 0 else 'forward'})", m0, cg + d/100*sc["MAC"]))
    tmp = os.path.join(ROOT, "designs", f"_robust_{os.getpid()}.scad")
    try:
        for d in (-a.twist, a.twist):
            open(tmp, "w").write(f"include <{os.path.basename(a.design)}>\n"
                                 f"function twist_dt(s) = spline(twist_stations, s/S, 0) + ({d})*max(0, s)/S;\n")
            mt = VW.Model(os.path.relpath(tmp, ROOT), a.nc, a.ns, flap=False)
            cases.append((f"tip twist {d:+g} deg (+ nose down)", mt, cg))
    finally:
        if os.path.exists(tmp): os.remove(tmp)
    for k in [float(x) for x in a.re.split(",") if x]:
        mr = copy.copy(m0); mr.sc = dict(m0.sc, NU=m0.sc["NU"]/k)
        mr.el = VW.ElevonPolars(mr.st, mr.V(sc["cl_design"]), mr.sc["NU"])
        cases.append((f"Re x {k:g}", mr, cg))
    for nc in [float(x) for x in a.ncrit.split(",") if x]:
        mn = copy.copy(m0); mn.pol = ncrit_polars(a.design, m0, nc)
        cases.append((f"Ncrit {nc:g}", mn, cg))
    rows = []
    for lab, m, x in cases:
        r = metrics(m, x, a.trim_max)
        if r["sm"] < a.sm_min: r["flags"].append("static margin")
        rows.append((lab, r))
        print(f"{name}: {lab}: L/D {r['LD']:.2f}, elevon {r['de']:+.1f}, SM {r['sm']:.1f} %, stall CL {r['clst']:.2f} at eta "
              f"{r['eta']:.2f}, tip margin {r['tip']:.2f}, Dutch roll zeta {r['dr']:+.3f}, spiral {AC.fmt_t(r['sp'])}"
              + (f"  [{', '.join(r['flags'])}]" if r["flags"] else ""), flush=True)
    n0 = rows[0][1]
    md = [f"# Robustness: {name}", "",
          f"VLM + NeuralFoil polars (tools/vlm_wing.py), cl_design {sc['cl_design']:g}; the CG balanced for {sm:g} % static "
          f"margin on the nominal neutral point (X {cg:.1f} mm) and held in every case except the CG cases.", "",
          "| case | L/D | elevon (°) | static margin (%) | stall CL (eta) | tip margin | Dutch roll ζ | spiral doubling | flags |",
          "|---|---:|---:|---:|---:|---:|---:|---:|---|"]
    for lab, r in rows:
        md.append(f"| {lab} | {r['LD']:.2f} ({r['LD'] - n0['LD']:+.2f}) | {r['de']:+.1f} | {r['sm']:.1f} | {r['clst']:.2f} ({r['eta']:.2f}) | "
                  f"{r['tip']:.2f} | {r['dr']:+.3f} | {AC.fmt_t(r['sp'])} | {', '.join(r['flags']) or 'OK'} |")
    bad = [(lab, r["flags"]) for lab, r in rows if r["flags"]]
    md += ["", "## Verdict", ""]
    md += [f"- WARN {lab}: {', '.join(f)}" for lab, f in bad] or ["- OK: no case leaves the limits"]
    md += ["", f"*Limits: elevon trim within ±{a.trim_max:g}°, static margin ≥ {a.sm_min:g} %, first stall inboard of eta "
           f"{AC.ETA_TIP} and tip margin ≥ 0.05, Dutch roll ζ ≥ 0.02, spiral doubling ≥ 8 s (MIL-F-8785C level 2). The elevon "
           "polars stay at n_crit 9 in the Ncrit cases.*", ""]
    os.makedirs(out, exist_ok=True)
    open(os.path.join(out, "robustness.md"), "w").write("\n".join(md) + "\n")
    print(f"robustness -> {os.path.relpath(os.path.join(out, 'robustness.md'), ROOT)} ({len(bad)} cases flagged)")


if __name__ == "__main__":
    main()
