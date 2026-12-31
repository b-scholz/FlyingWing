#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""AVL cross-check of the lateral modes (spiral, Dutch roll, roll) and the tip-stall margin.

The AeroSandbox VLM (tools/vlm_wing.py) and AVL see the same geometry: the full-span airplane of vlm_wing.airplane()
(twist, camber lines, the trimmed elevon deflection, winglets), one AVL strip per section interval, CLAF 1 (thin
surface, as the VLM). AVL supplies the wing's inviscid stability-axis derivatives (Cl_beta, Cn_beta, Cl_p, Cn_p,
Cl_r, Cn_r, CY_*, Cm_q, CL_q, Cl_da / Cn_da from an antisymmetric elevon run); the fuselage, the fin / winglet
equivalent surface and the profile-drag yaw terms are added the same way for both (vlm_wing.complete), and the modes
come from the same state matrices (vlm_wing.modes). Differences between the two columns are therefore the
aerodynamic model alone (AVL's sideslip/yaw-rate wake treatment is the reference for Cl_beta and Cn_beta).

Tip-stall margin (VLM strips, NeuralFoil cl_max at the strip Re, elevon polars): trimmed CL raised to the first strip
at cl_max; reported are its span station, the outer-panel (eta >= ETA_TIP) loading cl/cl_max at that point (margin
= 1 - that), and the CL at which the outer panel itself reaches cl_max.

Criteria (indicative for models; MIL-F-8785C class I levels 1 / 2 -> OK / WARN, below that FAIL):
  Dutch roll zeta >= 0.08 / 0.02 and zeta*wn >= 0.15 / 0.05 rad/s, spiral time to double >= 12 / 8 s (or convergent),
  first stall inboard of eta ETA_TIP (else FAIL) and tip margin >= 0.10 / 0.05.

AVL: $AVL, else .tools/avl (tools/build_avl.sh builds it), else `avl` on the PATH; without AVL the VLM column and the
tip stall are still reported.

  python3 tools/avl_check.py designs/wing1000_fin_motor_bodyservo.scad --out output/wing1000_fin_motor_bodyservo/report      # -> avl.md
"""
import argparse
import os
import shutil
import sys

import numpy as np
import aerosandbox as asb

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlm_wing as VW  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ETA_TIP = 0.7
# (level 1 -> OK, level 2 -> WARN, below -> FAIL); MIL-F-8785C class I, category B
CRIT = dict(dr_zeta=(0.08, 0.02), dr_zwn=(0.15, 0.05), spiral_t2=(12.0, 8.0), tip_margin=(0.10, 0.05))


def find_avl(path=None):
    if os.environ.get("FW_EXTERNAL") == "0":             # (the standard run: no programs to install, tools/pipeline.py)
        return None
    for p in (path, os.environ.get("AVL"), os.path.join(ROOT, ".tools", "avl"), shutil.which("avl")):
        if p and os.path.isfile(p) and os.access(p, os.X_OK):
            return os.path.abspath(p)
    return None


def avl_airplane(m, d_right, d_left, xcg):
    ap = VW.airplane(m.st, m.sc, d_right, d_left, xcg)
    for w in ap.wings:
        w.analysis_specific_options[asb.AVL] = dict(wing_level_spanwise_spacing=False, chordwise_resolution=m.nc)
        for x in w.xsecs:
            x.analysis_specific_options[asb.AVL] = dict(spanwise_resolution=1, spanwise_spacing="uniform",
                                                        cl_alpha_factor=1.0)
    return ap


def avl_run(m, avl, alpha, d_right, d_left, xcg, V):
    ap = avl_airplane(m, d_right, d_left, xcg)
    op = asb.OperatingPoint(velocity=V, alpha=alpha)
    return asb.AVL(ap, op, xyz_ref=[0, 0, 0], avl_command=avl, timeout=120).run()


def avl_derivs(m, CL, xcg, avl):
    """vlm_wing.derivs with AVL's wing derivatives; also AVL's CL / Cm / NP at the VLM trim"""
    al, de, dr, X0 = m.trim(CL, xcg)
    V = m.V(CL); hd = 2.0
    R = avl_run(m, avl, al, de, de, xcg, V)
    Ra = avl_run(m, avl, al, de - hd, de + hd, xcg, V)        # d_a: right elevon down - hd, left up (vlm_wing.run)
    k_a = (m.el.real(de + hd) - m.el.real(de - hd))/(2*hd)
    dcl, dcn = (Ra["Cl'"] - R["Cl'"])/np.radians(hd), (Ra["Cn'"] - R["Cn'"])/np.radians(hd)
    L = m.lin(xcg)
    ds = [m.strips(L, X0, V, dr, d_a=x)["CN_P"] for x in (-2.0, 2.0)]
    W = dict(CLB=R["Clb"], CNB_W=R["Cnb"], CLP=R["Clp"], CNP=R["Cnp"], CLR=R["Clr"], CNR_I=R["Cnr"],
             CMQ=R["Cmq"], CLQ=R["CLq"], CLDA=dcl/k_a, CLDA_V=dcl, CNDA_I=dcn/k_a, CNDA_P=(ds[1] - ds[0])/np.radians(4.0),
             CYB=R["CYb"], CYP=R["CYp"], CYR=R["CYr"], alpha=al, de=dr)
    W = {k: float(v) for k, v in W.items()}
    s = m.strips(L, X0, V, dr)
    D = VW.complete(m, W, xcg, s)
    info = dict(CL=float(R["CL"]), Cm=float(R["Cm"]), CLa=float(R["CLa"]), Xnp=float(R["Xnp"])*1000 + xcg,
                e=float(R["e"]), CL_vlm=X0["CL"], Cm_vlm=X0["Cm"])
    return D, info


def lateral(M):
    """{mode: (eigenvalue, wn, zeta, period)} of the lateral modes"""
    return {t[0]: t[1:] for t in M["lat"]}


def lat_summary(M):
    L = lateral(M)
    out = {}
    dr = L.get("Dutch roll")
    if dr:
        e, wn, z, T = dr
        out.update(dr_wn=wn, dr_zeta=z, dr_zwn=z*wn, dr_T=T)
    else:
        out.update(dr_wn=float("nan"), dr_zeta=float("nan"), dr_zwn=float("nan"), dr_T=float("nan"))
    sp = L.get("spiral"); rl = L.get("roll")
    sr = sp[0].real if sp else float("nan")
    out["spiral_s"] = sr
    out["spiral_t2"] = np.log(2)/sr if sr > 0 else float("inf")          # time to double (inf: convergent)
    out["spiral_th"] = np.log(2)/-sr if sr < 0 else float("inf")
    out["roll_tau"] = -1/rl[0].real if rl and rl[0].real < 0 else float("nan")
    return out


def tip_stall(m, xcg, eta_tip=ETA_TIP):
    """trimmed CL at the first strip stall, its eta, the outer-panel margin there and the outer panel's own stall CL"""
    half = m.sc["span"]/2
    def k_at(CL):
        P = m.perf(CL, xcg)
        k = P["X"]["strip_cl"]/P["s"]["clmax"]
        eta = np.abs(P["L"]["s"]["y"])/half
        return k, eta, P
    def bisect(f, lo, hi):
        if f(hi) < 1: return hi, False
        if f(lo) >= 1: return lo, True
        while hi - lo > 0.005:
            mid = (lo + hi)/2
            lo, hi = (mid, hi) if f(mid) < 1 else (lo, mid)
        return lo, True
    first = lambda CL: float(k_at(CL)[0].max())
    tipk = lambda CL: float((lambda k, eta, P: k[eta >= eta_tip].max())(*k_at(CL)))
    cl1, ok1 = bisect(first, 0.3, 1.5)
    k, eta, P = k_at(cl1)
    i = int(np.argmax(k))
    ktip = float(k[eta >= eta_tip].max())
    cl2, ok2 = bisect(tipk, cl1, 1.8)
    return dict(CL_stall=cl1, eta_first=float(eta[i]), k_tip=ktip, margin=1 - ktip, CL_tip=cl2 if ok2 else float("nan"),
                dCL=(cl2 - cl1) if ok2 else float("nan"), de=P["de"], reached=ok1)


def grade(v, key):
    l1, l2 = CRIT[key]
    return "OK" if v >= l1 else "WARN" if v >= l2 else "FAIL"


def verdict(S):
    """[(label, value text, grade, limits)]"""
    return [("Dutch roll damping zeta", f"{S['dr_zeta']:.3f}", grade(S["dr_zeta"], "dr_zeta"), "0.08 / 0.02"),
            ("Dutch roll zeta*wn", f"{S['dr_zwn']:.3f} rad/s", grade(S["dr_zwn"], "dr_zwn"), "0.15 / 0.05"),
            ("spiral time to double", fmt_t(S["spiral_t2"]), grade(S["spiral_t2"], "spiral_t2"), "12 / 8 s")]


def fmt_t(x):
    return "convergent" if np.isinf(x) else f"{x:.1f} s"


def check(design, a, avl):
    m = VW.Model(design, a.nc, a.ns, flap=False); sc = m.sc
    sm = a.sm if a.sm is not None else sc["target_sm"]
    xnp, _ = m.np_x(sc["CG_TGT"]); xnp, _ = m.np_x(xnp - sm/100*sc["MAC"])
    cg = xnp - sm/100*sc["MAC"]
    cls = sorted(set([round(c, 3) for c in (a.cl or [0.25, sc["cl_design"], 0.6])]))
    rows = []
    for CL in cls:
        Dv = VW.derivs(m, CL, cg); Mv = VW.modes(m, cg, CL, Dv)
        r = dict(CL=CL, V=Mv["V"], vlm=Dv, Sv=lat_summary(Mv))
        if avl:
            Da, info = avl_derivs(m, CL, cg, avl); Ma = VW.modes(m, cg, CL, Da)
            r.update(avl=Da, Sa=lat_summary(Ma), info=info)
        rows.append(r)
    ts = tip_stall(m, cg)
    return m, sm, cg, xnp, rows, ts


def report(design, a, avl, res):
    m, sm, cg, xnp, rows, ts = res; sc = m.sc
    name = os.path.splitext(os.path.basename(design))[0]
    md = [f"# AVL check: {name}", "",
          f"CG {cg:.1f} mm (static margin {sm:g} % on the VLM neutral point {xnp:.1f} mm), AUW {sc['AUW']:.0f} g, "
          f"span {sc['span']:.0f} mm. " + (f"AVL: `{os.path.relpath(avl, ROOT) if avl.startswith(ROOT) else avl}`."
                                           if avl else "**AVL not found** (tools/build_avl.sh): VLM column only."), ""]
    fails = []
    for r in rows:
        CL = r["CL"]
        md += [f"## CL {CL:g} (V {r['V']:.1f} m/s)", ""]
        cols = ["VLM"] + (["AVL"] if "avl" in r else [])
        md += ["| | " + " | ".join(cols) + " |", "|---|" + "---:|"*len(cols)]
        if "info" in r:
            I = r["info"]
            md += [f"| CL / Cm at the VLM trim (inviscid) | {I['CL_vlm']:.3f} / {I['Cm_vlm']:+.4f} | {I['CL']:.3f} / {I['Cm']:+.4f} |",
                   f"| neutral point (mm) | {xnp:.1f} | {I['Xnp']:.1f} |"]
        for k, lab, f in (("CLB", "Cl_beta (/rad, - stable)", "{:+.4f}"), ("CNB", "Cn_beta total (+ stable)", "{:+.4f}"),
                          ("CNB_W", "Cn_beta wing", "{:+.4f}"), ("CLP", "Cl_p", "{:+.4f}"), ("CNP", "Cn_p", "{:+.4f}"),
                          ("CLR", "Cl_r", "{:+.4f}"), ("CNR", "Cn_r total", "{:+.4f}"), ("CYB", "CY_beta", "{:+.4f}"),
                          ("CLDA", "Cl_da (/rad real)", "{:+.4f}"), ("CNDA", "Cn_da (/rad real)", "{:+.4f}"),
                          ("CMQ", "Cm_q", "{:+.3f}")):
            md.append(f"| {lab} | " + " | ".join(f.format(r[c][k]) for c in ("vlm", "avl") if c in r) + " |")
        md.append("| spiral Clb Cnr - Cnb Clr (x1e6, + stable) | " +
                  " | ".join(f"{r[c]['SPIRAL']*1e6:+.1f}" for c in ("vlm", "avl") if c in r) + " |")
        S = [r[c] for c in ("Sv", "Sa") if c in r]
        md += ["| Dutch roll wn (rad/s) / zeta | " + " | ".join(f"{s['dr_wn']:.2f} / {s['dr_zeta']:+.3f}" for s in S) + " |",
               "| Dutch roll period (s) | " + " | ".join(f"{s['dr_T']:.2f}" for s in S) + " |",
               "| spiral: time to double | " + " | ".join(fmt_t(s["spiral_t2"]) for s in S) + " |",
               "| roll time constant (s) | " + " | ".join(f"{s['roll_tau']:.3f}" for s in S) + " |", ""]
        ref = r.get("Sa", r["Sv"])
        for lab, v, g, lim in verdict(ref):
            if g != "OK": fails.append((g, f"CL {CL:g}: {lab} {v} (levels 1 / 2: {lim}; {'AVL' if 'Sa' in r else 'VLM'})"))
    md += ["## Tip stall", "",
           f"Trimmed stall (first strip at cl_max): CL {ts['CL_stall']:.2f}, elevon {ts['de']:+.1f} deg, at eta "
           f"{ts['eta_first']:.2f}. Outer panel (eta >= {ETA_TIP}) at cl/cl_max {ts['k_tip']:.2f}: margin "
           f"**{ts['margin']:.2f}**; the outer panel reaches cl_max at CL "
           + (f"{ts['CL_tip']:.2f} (+{ts['dCL']:.2f})." if np.isfinite(ts["CL_tip"]) else "> 1.8 (not reached)."), ""]
    if not ts["reached"]:
        md += ["(no strip reached cl_max up to CL 1.5)", ""]
    if ts["eta_first"] >= ETA_TIP: fails.append(("FAIL", f"first stall at eta {ts['eta_first']:.2f} (outer panel)"))
    g = grade(ts["margin"], "tip_margin")
    if g != "OK": fails.append((g, f"tip-stall margin {ts['margin']:.2f} (levels: 0.10 / 0.05)"))
    md += ["## Verdict", ""]
    md += [f"- {g} {f}" for g, f in fails] or ["- OK: Dutch roll, spiral and tip stall within level 1"]
    md += ["", "*Criteria (MIL-F-8785C class I, category B, levels 1 / 2 -> OK / WARN, below FAIL): Dutch roll zeta "
           "0.08 / 0.02, zeta wn 0.15 / 0.05 rad/s; spiral time to double 12 / 8 s; first stall inboard of eta "
           f"{ETA_TIP}, tip margin 0.10 / 0.05. The modes use the AVL column when AVL is available.*", ""]
    return "\n".join(md), fails


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("designs", nargs="+")
    ap.add_argument("--out", default=None, help="report directory (avl.md); default: print")
    ap.add_argument("--sm", type=float, default=None, help="static margin %% (default: the design's target_sm)")
    ap.add_argument("--cl", type=float, nargs="*", default=None, help="CL points (default 0.25, cl_design, 0.6)")
    ap.add_argument("--nc", type=int, default=12)
    ap.add_argument("--ns", type=int, default=48)
    ap.add_argument("--avl", default=None, help="AVL executable")
    a = ap.parse_args()
    import design_io; [design_io.need_controls(d) for d in a.designs]  # noqa: E702
    avl = find_avl(a.avl)
    if not avl:
        print("avl_check: AVL not found (set $AVL or run tools/build_avl.sh); VLM-only check", file=sys.stderr)
    for d in a.designs:
        md, fails = report(d, a, avl, check(d, a, avl))
        if a.out:
            os.makedirs(a.out, exist_ok=True)
            open(os.path.join(a.out, "avl.md"), "w").write(md)
            nf = sum(g == "FAIL" for g, _ in fails); nw = len(fails) - nf
            print(f"avl check -> {a.out}/avl.md ({'OK' if not fails else f'{nf} FAIL, {nw} WARN'})")
        else:
            print(md)


if __name__ == "__main__":
    main()
