#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Loaded-shape design: the twist and the static margin for the wing as it flies, plus the body-freedom flutter check.

The design's twist (washout / load_shape / twist_stations) is the wing in 1 g flight at cl_design (lib/planform.scad
twist_fl); the wing is built with twist = twist_fl - elastic_twist. This tool computes that elastic twist on the
flexible wing (the FEM half wing of tools/aeroelastic.py clamped at the root face, VLM strip loads of the as-built shape,
tools/flight_checks.py StaticAE): trimmed at the cruise speed V(cl_design) with the CG at the target, the streamwise
twist of the wing masters (bending-torsion coupling of the sweep included). Iterated: the built shape changes with the
elastic twist, its load (nearly) not. It also gives the neutral point of the flexible wing at that speed (the shift
vs. the rigid VLM: np_flex, added to NP_EFF so that target_sm is the loaded wing's margin).

Body-freedom flutter: the symmetric flutter of the free aircraft (short period coupling with wing bending) from
tools/aeroelastic.py (aeroelastic.json; `make aeroelastic`), against its margin x V_D, with its sensitivity cases.

  python3 tools/loaded_shape.py designs/wing1000_fin_motor_bodyservo.scad [--out output/wing1000_fin_motor_bodyservo/report] [--apply] [--iter 2]
    --apply: writes elastic_twist = [[eta, deg], ...] and np_flex into the design -> loaded.md in --out
"""
import argparse, json, math, os, sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fem_wing as F           # noqa: E402
import vlm_wing as VW          # noqa: E402
import aeroelastic as AE       # noqa: E402
import flight_checks as FC     # noqa: E402
import design_io as DIO        # noqa: E402

ROOT = F.ROOT
ETAS = [0.0, 0.2, 0.4, 0.55, 0.7, 0.8, 0.9, 1.0]


def args_for(design, out):
    """the options tools/flight_checks.py and tools/aeroelastic.py use, at their defaults"""
    return argparse.Namespace(design=design, out=out, nlim=5.0, nneg=2.5, sf=1.5, vd=25.0, clmin=-0.35, servo_torque=0.2,
                              servo_deg=3.0, torque_margin=1.5, sm_min=4.0, gust=5.0, zeta_s=0.02, quick=True, margin=1.2,
                              vmax=None, apply=False)


def elastic(design, a):
    """(eta list, elastic twist deg nose-down + at the masters, rigid / flexible NP mm, V, tip twist)"""
    D = F.Design(design, a); sc = D.sc
    m = VW.Model(design, 12, 40, loaded=False)
    AEx = AE.export_ae(design)
    surfs = [AE.Surface(D, AEx, "el", a)] + ([AE.Surface(D, AEx, "fp", a)] if sc.get("flaperon") else [])
    hs = {S.surf: sorted(S.hs) for S in surfs}
    model = AE.Aeroelastic(D, m, surfs, hs, a, mode="clamp", rods=AE.rods_of(D))
    xcg = m.sc["CG_TGT"]
    sae = FC.StaticAE(D, m, model, xcg)
    V = m.V(m.sc["cl_design"])
    _, _, kr, _ = FC.trim_flex(m, sae, V, 1.0, xcg, flex=False)
    _, _, kf, x = FC.trim_flex(m, sae, V, 1.0, xcg, flex=True)
    nW = model.nW
    tw = np.degrees(x[nW:2*nW])                                 # master torsion (RX, + nose down: tools/flight_checks.py)
    s = D.s[model.masters]
    eta = (m.sc["bw"] + s)/(m.sc["span"]/2)
    c = m.sc["MAC"]
    return eta, tw, xcg - kr*c, xcg - kf*c, V


def table(eta, tw):
    """elastic_twist on ETAS (0 at the root face and inboard of it: the clamp)"""
    e = np.r_[0.0, eta]; t = np.r_[0.0, tw]
    return [[u, round(float(np.interp(u, e, t)), 3)] for u in ETAS]


def bff(out):
    p = os.path.join(out, "aeroelastic.json")
    if not os.path.exists(p): return None
    j = json.load(open(p))
    fs = j.get("flutter_sym")
    rows = [("nominal", fs)] + [(k, v[0]) for k, v in (j.get("sensitivity") or {}).items() if v]
    return dict(vd=j["vd"], margin=j["margin"], rows=[(k, r) for k, r in rows if r], all=rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("design")
    ap.add_argument("--out", default=None)
    ap.add_argument("--apply", action="store_true")
    ap.add_argument("--iter", type=int, default=2, help="elastic-twist iterations (with --apply)")
    a0 = ap.parse_args()
    import design_io; design_io.need_controls(a0.design)  # noqa: E702
    name = os.path.splitext(os.path.basename(a0.design))[0]
    out = a0.out or os.path.join(ROOT, "output", name, "report"); os.makedirs(out, exist_ok=True)
    a = args_for(a0.design, out)
    path = a0.design if os.path.isabs(a0.design) else os.path.join(ROOT, a0.design)
    v, _ = DIO.evaluate(a0.design, {"et": "elastic_twist", "npf": "np_flex", "tw_fl": "[for (u = [0, 0.5, 1]) twist_fl(u*S)]",
                                    "tw": "[for (u = [0, 0.5, 1]) twist(u*S)]"})
    hist = []
    for it in range(max(1, a0.iter if a0.apply else 1)):
        eta, tw, np_r, np_f, V = elastic(a0.design, a)
        tab = table(eta, tw)
        hist.append((tab, np_r, np_f))
        print(f"{name}: V {V:.1f} m/s, elastic tip twist {tw[-1]:+.3f} deg (+ nose down), NP rigid {np_r:.1f} -> flexible "
              f"{np_f:.1f} mm", flush=True)
        if not a0.apply: break
        # the built shape changes with the elastic twist (its load hardly): the next round computes it on the new jig
        DIO.set_values(path, {"elastic_twist": "[" + ", ".join(f"[{u:g}, {t:g}]" for u, t in tab) + "]",
                              "np_flex": f"{round(np_f - np_r, 2):g}"}, tag="tools/loaded_shape.py --apply")
    tab, np_r, np_f = hist[-1]
    B = bff(out)
    md = [f"# Loaded shape: {name}", "",
          f"Trimmed at the cruise speed {V:.1f} m/s , CG at the target, 1 g; the FEM half wing "
          "clamped at the root face with the VLM strip loads (tools/flight_checks.py StaticAE).", "",
          "| eta | " + " | ".join(f"{u:g}" for u, _ in tab) + " |", "|---|" + "---:|"*len(tab),
          "| elastic twist (deg, + nose down) | " + " | ".join(f"{t:+.3f}" for _, t in tab) + " |", "",
          f"Neutral point at {V:.1f} m/s: rigid {np_r:.1f} mm, flexible {np_f:.1f} mm (shift {np_f - np_r:+.1f} mm; "
          f"np_flex in the design: {v.get('npf') or 0:g} mm).", "",
          "The design's twist is the flying shape (twist_fl); built: twist_fl - elastic_twist. Design values before this run: "
          f"elastic_twist {v.get('et') or '[]'}; twist_fl at u 0 / 0.5 / 1 {', '.join(f'{x:+.2f}' for x in v['tw_fl'])}, "
          f"built {', '.join(f'{x:+.2f}' for x in v['tw'])} deg."
          + (" **Applied** (elastic_twist, np_flex)." if a0.apply else " `--apply` writes elastic_twist and np_flex."), ""]
    md += ["## Body-freedom flutter", ""]
    if B is None:
        md += ["aeroelastic.json not found: run `make aeroelastic` first.", ""]
    else:
        req = B["margin"]*B["vd"]
        md += [f"Symmetric flutter of the free aircraft (tools/aeroelastic.py); required {B['margin']:g} x V_D = {req:.0f} m/s. "
               "Body-freedom flutter is the case where the flutter mode is the short period.", "",
               "| case | flutter (m/s) | frequency (Hz) | mode | body freedom | margin |", "|---|---:|---:|---|---|---|"]
        worst = None
        for k, r in B["all"]:
            if not r:
                md.append(f"| {k} | none | | | | OK |"); continue
            vf, f, mode = r[0], r[1], (r[2] if len(r) > 2 else "?")
            isb = mode == "short period"
            ok = vf >= req
            md.append(f"| {k} | {vf:.1f} | {f:.1f} | {mode} | {'yes' if isb else 'no'} | {'OK' if ok else 'FAIL' if k == 'nominal' else 'WARN'} |")
            if k == "nominal": worst = (vf, isb, ok)
        md += [""]
        if worst:
            md += [f"Nominal: {'body-freedom ' if worst[1] else ''}flutter at {worst[0]:.0f} m/s - "
                   + ("**OK**." if worst[2] else "**FAIL**: below the margin."), ""]
    open(os.path.join(out, "loaded.md"), "w").write("\n".join(md) + "\n")
    print(f"loaded shape -> {os.path.relpath(os.path.join(out, 'loaded.md'), ROOT)}")


if __name__ == "__main__":
    main()
