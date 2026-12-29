#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Multi-point evaluation of a design on the AeroSandbox VLM with the NeuralFoil station polars (tools/vlm_wing.py):
the worker of tools/optimize_vlm.py (one process per candidate), also usable on its own.

With the CG at --sm % static margin on the VLM neutral point, every CL point is trimmed with the outboard elevons;
designs with flaperons (inboard camber flaps, flaperon = true) also pick the best flap setting per point from --flaps
(real deg, + TE down) - the camber flap as a cruise / thermal flap, the elevons trimming. Per point: L/D, sink, elevon,
flap, highest strip cl / cl_max. Objective: the weighted mean L/D of the points (--objective ld) or the weighted mean
sink rate (--objective sink, reported negative so that larger is better).
At cl_design: lateral derivatives and modes (Dutch roll, spiral), yaw per unit roll rate, untrimmed stall and, with
--tip, the tip-stall margin (tools/avl_check.py); with --lat also the modes from our own lateral lattice (tools/vlm_lat.py:
the AeroSandbox VLM misses the chordwise-leg forces and about half of Cl_beta / Cn_beta; ours reproduces AVL to < 1 % on
every design, docs/lateral-vlm-validation.md), with --avl from AVL's derivatives (tools/avl_check.py).
Powered objectives (--objective endurance / range, --power: the design's motor, prop and battery, tools/propulsion.py
own_setup): per point the battery current for the trimmed drag at the point's speed (part throttle, the propulsion
model), the endurance (min) and the range (km) on the usable capacity; their weighted mean.
Robustness (--robust "ncrit=5,12;cg=3", tools/robustness.py's cases): the objective also with the station polars made at
those Ncrit and with the CG -/+ that % MAC (held, not re-balanced); --robust-mode mean (the mean of the nominal and every
case) or worst (the smallest); every case must trim the design point within --trim-max-off without a stalled strip.

  python3 tools/vlm_eval.py designs/wing1000_fin_motor_bodyservo.scad --sm 10 --cls 0.25,design,0.6 --weights 1,2,1 [--tip] [--lat] [--avl] [--json]
"""
import argparse, json, os, sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlm_wing as VW  # noqa: E402


def cl_list(txt, sc):
    """--cls: comma list, "design" = the design's cl_design, "best" = vlm_wing.CLS (the best of them counts)"""
    if txt == "best": return list(VW.CLS), "best"
    return [sc["cl_design"] if x.strip() == "design" else float(x) for x in txt.split(",")], "points"


def point(m, CL, cg, flaps, trim_max):
    """the trimmed point with the best flap setting: (record, all flap records)"""
    recs = []
    for df in flaps:
        try:
            P = m.perf(CL, cg, df=df)
        except Exception as e:                          # (no trim)
            recs.append(dict(df=df, ok=False, why=f"trim: {e}")); continue
        ok = P["stall"] < 1 and abs(P["de"]) <= trim_max
        recs.append(dict(df=df, ok=ok, LD=float(P["LD"]), de=float(P["de"]), alpha=float(P["alpha"]), V=float(P["V"]),
                         sink=float(P["V"]/P["LD"]), stall=float(P["stall"]), CDI=float(P["CDI"]), CL=float(P["CL"])))
    good = [r for r in recs if r["ok"]]
    best = max(good, key=lambda r: r["LD"]) if good else min((r for r in recs if "LD" in r), key=lambda r: abs(r["de"]),
                                                              default=dict(df=0, ok=False, LD=0, de=99, stall=9, sink=99, V=0))
    return dict(best, CL=CL), recs


def objective_of(pts, objective, m, power):
    """the weighted objective of trimmed points (larger is better); powered: adds I / endurance / range to the points"""
    W = sum(p["w"] for p in pts)
    if objective in ("endurance", "range"):
        for p in pts:
            I = battery_current(power, p.get("V", 0.0), m.W/max(p.get("LD", 1e-6), 1e-6), m) if p.get("LD") else float("nan")
            p["I"] = float(I)
            p["endurance"] = float(power["usable_ah"]/I*60) if np.isfinite(I) and I > 0 else 0.0
            p["range"] = float(p["endurance"]/60*p.get("V", 0.0)*3.6)
        return sum(p["w"]*p[objective] for p in pts)/W
    if objective == "sink":
        return -sum(p["w"]*p["sink"] for p in pts)/W
    return sum(p["w"]*p["LD"] for p in pts)/W


_PW = {}


def battery_current(power, V, D, m):
    """battery current (A) for thrust D (N) at V (m/s) with the design's own motor / prop / battery (tools/propulsion.py)"""
    import propulsion as PR
    k = json.dumps(power, sort_keys=True)
    if k not in _PW:
        a = argparse.Namespace(li_ion=power["li_ion"], cell_v=power["cell_v"])
        _PW[k] = (PR.Power(power["motor"], power["cells"], power["cap"], a), PR.Prop(power["d_in"], power["p_in"]))
    pw, prop = _PW[k]
    I, _ = pw.part(prop, np.array([V]), np.array([D]), power["install"])
    return float(I[0])


def evaluate(design, sm=None, cls="0.25,design,0.6", weights="1,2,1", flaps="-4,-2,0,2,4,6,8", trim_max=4.0,
             trim_max_off=10.0, nc=10, ns=32, objective="ld", tip=False, avl=False, power=None, robust="", robust_mode="mean",
             lat=False):
    sc0 = None
    fl = [float(x) for x in flaps.split(",")] if flaps else [0.0]
    m = VW.Model(design, nc, ns, flap=True); sc = sc0 = m.sc
    if not (sc.get("flaperon") and m.fp is not None): fl = [0.0]
    sm = sc["target_sm"] if sm is None else sm
    xnp, _ = m.np_x(sc["CG_TGT"]); xnp, cla = m.np_x(xnp - sm/100*sc["MAC"])
    cg = xnp - sm/100*sc["MAC"]
    CLs, mode = cl_list(cls, sc)
    w = [float(x) for x in weights.split(",")] if mode == "points" else [1.0]*len(CLs)
    w = (w + [w[-1]]*len(CLs))[:len(CLs)]
    if objective in ("endurance", "range") and not power:
        raise SystemExit("vlm_eval: --objective endurance / range needs --power (tools/propulsion.py own_setup)")

    def points(mm, x, lim_all=None):
        out = []
        for i, CL in enumerate(CLs):
            lim = lim_all if lim_all is not None else trim_max if (mode == "best" or abs(CL - sc["cl_design"]) < 1e-6) else trim_max_off
            p, _ = point(mm, CL, x, fl, lim)
            p["w"] = w[i]; p["trim_lim"] = lim
            out.append(p)
        return out
    # a robustness case must trim the design point (within the off-design elevon limit, no stalled strip); the other
    # points are in its objective (a stalled point there costs only its L/D)
    design_ok = lambda pr: min(pr, key=lambda p: abs(p["CL"] - sc["cl_design"]))["ok"]
    pts = points(m, cg)
    if mode == "best":
        okp = [p for p in pts if p["ok"]]
        b = max(okp, key=lambda p: p["LD"]) if okp else min(pts, key=lambda p: abs(p["de"]))
        obj, feas = b["LD"], bool(okp)
        ld, cl_b, trim = b["LD"], b["CL"], b["de"]
    else:
        obj = objective_of(pts, objective, m, power)
        feas = all(p["ok"] for p in pts)
        dp = min(pts, key=lambda p: abs(p["CL"] - sc["cl_design"]))
        ld, cl_b, trim = dp["LD"], dp["CL"], dp["de"]
    # robustness cases: the objective with Ncrit polars / a CG error; each must trim every point (off-design limit)
    rob, rob_ok = [], True
    if robust and mode != "best":
        import copy
        import robustness as RB
        for part in [q for q in robust.split(";") if q.strip()]:
            key, vals = part.split("=")
            for v in [float(x) for x in vals.split(",") if x.strip()]:
                if key.strip() == "ncrit":
                    mm = copy.copy(m); mm.pol = RB.ncrit_polars(design, m, v); x, lab = cg, f"Ncrit {v:g}"
                elif key.strip() == "cg":
                    out = []
                    for sg in (-1, 1):
                        out.append((m, cg + sg*v/100*sc["MAC"], f"CG {sg*v:+g} % MAC"))
                    for mm, x, lab in out:
                        pr = points(mm, x, trim_max_off)
                        o = objective_of(pr, objective, mm, power); ok = design_ok(pr)
                        rob.append(dict(case=lab, obj=float(o), ok=ok)); rob_ok &= ok
                    continue
                else:
                    raise SystemExit(f"vlm_eval: unknown robustness case {key}")
                pr = points(mm, x, trim_max_off)
                o = objective_of(pr, objective, mm, power); ok = design_ok(pr)
                rob.append(dict(case=lab, obj=float(o), ok=ok)); rob_ok &= ok
    obj_nom = obj
    if rob:
        vs = [obj] + [c["obj"] for c in rob]
        obj = min(vs) if robust_mode == "worst" else sum(vs)/len(vs)
    D = VW.derivs(m, sc["cl_design"], cg)
    M = VW.modes(m, cg, sc["cl_design"], D)
    lat = {t[0]: t for t in M["lat"]}
    dr = lat.get("Dutch roll"); spi = lat.get("spiral")
    clst, etast = VW.stall_untrimmed(m, cg)
    P0 = m.perf(sc["cl_design"], cg)
    r = dict(obj=float(obj), obj_nominal=float(obj_nom), robust=rob, robust_ok=bool(rob_ok), points_ok=feas, ld=float(ld), cl=float(cl_b), trim=float(trim),
             points=[{k: (float(v) if isinstance(v, (int, float, np.floating)) and not isinstance(v, bool) else v)
                      for k, v in p.items()} for p in pts],
             cg=float(cg), np=float(xnp), sm=float(sm), cla=float(cla), flaperon=len(fl) > 1,
             clst=float(clst), etast=float(etast),
             dr_zeta=float(dr[3]) if dr else -1.0, dr_wn=float(dr[2]) if dr else 0.0,
             dr_zwn=float(dr[3]*dr[2]) if dr else -1.0,
             spiral=float(spi[1].real) if spi else 1.0,
             yaw_roll=float(D["CN_ROLL"]/D["PHAT"]), clb=float(D["CLB"]), cnb=float(D["CNB"]), cdi=float(P0["CDI"]))
    # the battery centre this CG needs, beyond its bay (mm; > 0: ahead of the front, a longer nose can follow; < 0: behind the aft end)
    if sc["m_batt"] > 0:
        xb = (cg*sc["AUW"] - sc["MX"])/sc["m_batt"]
        r["batt_miss"] = float(max(0.0, sc["BAY0"] - xb) - max(0.0, xb - sc["BAY1"]))
    if tip:
        import avl_check as AC
        ts = AC.tip_stall(m, cg)
        r.update(tip_margin=float(ts["margin"]), tip_eta_first=float(ts["eta_first"]), tip_cl_stall=float(ts["CL_stall"]))
    def lat_out(D, tag):
        import avl_check as AC
        S = AC.lat_summary(VW.modes(m, cg, sc["cl_design"], D))
        ok = np.isfinite(S["dr_zeta"])
        r.update({f"dr_zeta_{tag}": float(S["dr_zeta"]) if ok else -1.0, f"dr_zwn_{tag}": float(S["dr_zwn"]) if ok else -1.0,
                  f"spiral_{tag}": float(S["spiral_s"]), f"clb_{tag}": float(D["CLB"]), f"cnb_{tag}": float(D["CNB"])})
    if lat:
        import vlm_lat as VL
        lat_out(VL.derivs(m, sc["cl_design"], cg), "py")
    if avl:
        import avl_check as AC
        exe = AC.find_avl()
        if exe:
            lat_out(AC.avl_derivs(m, sc["cl_design"], cg, exe)[0], "avl")
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("design")
    ap.add_argument("--sm", type=float, default=None)
    ap.add_argument("--cls", default="0.25,design,0.6")
    ap.add_argument("--weights", default="1,2,1")
    ap.add_argument("--flaps", default="-4,-2,0,2,4,6,8")
    ap.add_argument("--trim-max", type=float, default=4.0, help="|elevon| limit at cl_design (deg)")
    ap.add_argument("--trim-max-off", type=float, default=10.0, help="|elevon| limit at the other points (deg)")
    ap.add_argument("--objective", choices=["ld", "sink", "endurance", "range"], default="ld")
    ap.add_argument("--power", default=None, help="JSON of the motor / prop / battery (tools/propulsion.py own_setup) for endurance / range")
    ap.add_argument("--avl", action="store_true", help="also the lateral modes from AVL's derivatives")
    ap.add_argument("--lat", action="store_true", help="also the lateral modes from our lattice (tools/vlm_lat.py)")
    ap.add_argument("--robust", default="", help='robustness cases, e.g. "ncrit=5,12;cg=3"')
    ap.add_argument("--robust-mode", choices=["mean", "worst"], default="mean")
    ap.add_argument("--nc", type=int, default=10)
    ap.add_argument("--ns", type=int, default=32)
    ap.add_argument("--tip", action="store_true", help="also the tip-stall margin")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    power = json.load(open(a.power)) if a.power else None
    r = evaluate(a.design, a.sm, a.cls, a.weights, a.flaps, a.trim_max, a.trim_max_off, a.nc, a.ns, a.objective, a.tip,
                 a.avl, power, a.robust, a.robust_mode, a.lat)
    if a.json:
        print("VLMEVAL " + json.dumps(r)); return
    print(f"CG {r['cg']:.1f} (SM {r['sm']:g} % on NP {r['np']:.1f}); objective {r['obj']:.3f}"
          f" ({'all points trimmed' if r['points_ok'] else 'NOT all points within the limits'})"
          + (f"; nominal {r['obj_nominal']:.3f}, " + ", ".join(f"{c['case']} {c['obj']:.3f}{'' if c['ok'] else ' [limit]'}" for c in r["robust"]) if r["robust"] else ""))
    for p in r["points"]:
        print(f"  CL {p['CL']:.3f} (w {p['w']:g}): L/D {p.get('LD', 0):6.2f}  sink {p.get('sink', 0):5.3f} m/s  V {p.get('V', 0):5.2f}  "
              f"elevon {p.get('de', 0):+5.1f} (lim {p['trim_lim']:g})  flap {p['df']:+4.1f}  cl/clmax {p.get('stall', 0):.2f}"
              + (f"  {p['I']:.2f} A, {p['endurance']:.0f} min, {p['range']:.1f} km" if "I" in p else "")
              + f"{'' if p['ok'] else '  [limit]'}")
    print(f"Dutch roll zeta {r['dr_zeta']:+.3f}, spiral {r['spiral']:+.4f}, yaw/roll {r['yaw_roll']:+.4f}, stall CL {r['clst']:.2f} "
          f"eta {r['etast']:.2f}" + (f", tip margin {r['tip_margin']:.2f}" if "tip_margin" in r else "")
          + "".join(f"; {t}: Dutch roll zeta {r['dr_zeta_' + k]:+.3f}, zeta*wn {r['dr_zwn_' + k]:.3f}"
                    for k, t in (("py", "lattice"), ("avl", "AVL")) if "dr_zeta_" + k in r))


if __name__ == "__main__":
    main()
