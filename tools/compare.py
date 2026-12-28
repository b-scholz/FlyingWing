#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Before and after the optimisation: key figures and polars of two analysed designs side by side (tools/pipeline.py).

section(before, after, design_before, design_after) reads what the analysis tools wrote into the two report folders (data.json,
vlm.txt, aeroelastic.json, report.txt) and returns the Markdown lines for the full report (tools/make_report.py --before); it
draws compare.png and writes compare.json (the figures, for the server's page).
"""
import json
import os
import re

import numpy as np

import design_io as D


def _read(*p):
    p = os.path.join(*p)
    return open(p, encoding="utf-8").read() if os.path.exists(p) else ""


def _json(*p):
    try:
        return json.loads(_read(*p))
    except ValueError:
        return {}


def _at(rows, key, v):
    """a figure of the speed table at speed v"""
    R = sorted(rows, key=lambda r: r["V"])
    return float(np.interp(v, [r["V"] for r in R], [r[key] for r in R]))


def figures(folder, report):
    """the key figures of an analysed design: {key: number}; missing ones are left out"""
    import make_report as MR
    o, data = {}, _json(folder, "data.json")
    if data:
        sc, p = data["sc"], MR.performance(data)
        o.update(auw=sc["AUW"], wing=sc.get("WING_M"), sm=sc["SM_BUILT"], e=sc["E"], area=sc["AREA"]/1e4, sweep=sc["sweep"], ld_ll=float(p["bestld"]), sink_ll=float(p["minsink"]))
        if p["motor"]:
            o.update(climb=float(p["climb_max"]))
    vlm = MR.parse_vlm(_read(folder, "vlm.txt"))
    env = (vlm.get("env") or {}).get("built")
    if env and env["rows"]:
        b, s = max(env["rows"], key=lambda r: r["LD"]), min(env["rows"], key=lambda r: r["sink"])
        o.update(ld=b["LD"], ld_v=b["V"], sink=s["sink"], sink_v=s["V"], stall=env["v_stall"], rows=env["rows"],
                 trim=abs(_at(env["rows"], "trim", 1.2*env["v_stall"])))
    m = re.search(r"as built: SM % / trim / L/D\s+[-\d.]+ / [+-][\d.]+ / [\d.]+\s+(-?[\d.]+) / ([+-][\d.]+) / ([\d.]+)", vlm.get("compare", ""))
    if m:
        o.update(sm=float(m.group(1)), ld_design=float(m.group(3)))
    m = re.search(r"trimmed L/D at CL [\d.]+\s+[\d.]+\s+([\d.]+)", vlm.get("compare", ""))
    if m:
        o["ld_sm"] = float(m.group(1))
    for blk in MR.parse_modes(_read(folder, "vlm.txt")) or []:
        if "as built" in blk["label"]:
            z = [re.search(r"zeta ([+-]?[\d.]+)", x["text"]) or re.search(r"ζ ([+-]?[\d.]+)", x["text"]) for x in blk["modes"] if x["name"] == "Dutch roll"]
            if z and z[0]:
                o["dutch"] = float(z[0].group(1))
    a = _json(folder, "aeroelastic.json")
    if a:
        o.update(flutter=a.get("v_flutter"), div=a.get("v_div"), roll=100*a["roll_eff_vd"] if a.get("roll_eff_vd") is not None else None)
        u = [h["u_cur"] for h in (a.get("hinges") or {}).values()]
        o["hinge"] = 100*max(u) if u else None
    if report:
        import check_parts as CP
        o["fails"] = sum(1 for l in report.splitlines() if CP.REPORT_FAIL.search(l))
    return {k: v for k, v in o.items() if v is not None}


# key, name, format, which way is better (+1 more, -1 less, 0 neither), the change that counts
ROWS = [("ld", "best glide ratio (vortex lattice, trimmed)", "{:.1f}", 1, 0.1), ("ld_design", "glide ratio at the design point, balanced as built", "{:.1f}", 1, 0.1),
        ("ld_sm", "the same at the design's target static margin", "{:.1f}", 1, 0.1),
        ("sink", "minimum sink (m/s)", "{:.2f}", -1, 0.01), ("stall", "stall speed, trimmed (m/s)", "{:.1f}", -1, 0.1), ("climb", "best climb (m/s)", "{:.1f}", 1, 0.1),
        ("auw", "all-up weight (g)", "{:.0f}", -1, 1), ("e", "span efficiency", "{:.3f}", 1, 0.005), ("sm", "static margin as built (%)", "{:.1f}", 0, 0),
        ("trim", "elevon trim at 1.2 × stall speed (°)", "{:.1f}", -1, 0.2), ("dutch", "Dutch roll damping ζ", "{:.3f}", 1, 0.003),
        ("flutter", "flutter speed (m/s)", "{:.0f}", 1, 1), ("div", "divergence speed (m/s)", "{:.0f}", 0, 0), ("roll", "roll control left at the dive speed (%)", "{:.0f}", 1, 1),
        ("hinge", "hinge load, the highest (% of the limit)", "{:.0f}", -1, 1), ("fails", "failed design checks", "{:.0f}", -1, 1)]


def metrics(b, a):
    """[{key, name, before, after, verdict: better | worse | same | ''}]"""
    out = []
    for k, name, f, way, eps in ROWS:
        if k not in a and k not in b:
            continue
        x, y = b.get(k), a.get(k)
        v = "" if x is None or y is None or not way else "same" if abs(y - x) < eps else "better" if (y - x)*way > 0 else "worse"
        if k == "roll" or k == "hinge" or k == "flutter":         # (far on the safe side, a change means nothing)
            safe = {"roll": lambda q: q >= 60, "hinge": lambda q: q <= 40, "flutter": lambda q: q >= 60}[k]
            v = "same" if v and safe(x) and safe(y) else v
        out.append(dict(key=k, name=name, before=None if x is None else f.format(x), after=None if y is None else f.format(y), verdict=v))
    return out


def changed(design_before, design_after):
    """the parameters that differ: [(name, before, after)] (evaluated values, long lists left out)"""
    import make_report as MR
    names = []
    for d in [*MR.base_chain(design_after)[::-1], design_after]:
        names += [n for _, n, _, _ in MR.parse_scad(d) if n not in names]
    skip = {"airfoils", "part", "side", "label_rot"}
    names = [n for n in names if n not in skip and not n.startswith("optimize_")]
    q = {n: f"is_undef({n}) ? undef : is_function({n}) ? undef : {n}" for n in names}
    x, y = D.evaluate(design_before, q)[0], D.evaluate(design_after, q)[0]

    def show(v):
        if isinstance(v, bool): return "true" if v else "false"
        if isinstance(v, float): return f"{v:.4g}"
        if isinstance(v, list): return "[" + ", ".join(show(e) for e in v) + "]"
        return "–" if v is None else str(v)
    same = lambda p, r: p == r or (isinstance(p, (int, float)) and isinstance(r, (int, float)) and abs(p - r) <= 1e-6*max(1, abs(p)))
    return [(n, show(x.get(n)), show(y.get(n))) for n in names if not same(x.get(n), y.get(n)) and len(show(y.get(n))) < 90]


def plot(b, a, out):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    OLD, NEW, INK, INK2, GRID, SURF = "#8c8b86", "#2a78d6", "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"
    plt.rcParams.update({"figure.facecolor": SURF, "axes.facecolor": SURF, "savefig.facecolor": SURF, "axes.edgecolor": GRID, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6, "axes.axisbelow": True,
                         "axes.spines.top": False, "axes.spines.right": False, "font.size": 9, "axes.titlesize": 11, "axes.titleweight": "bold", "axes.titlelocation": "left",
                         "axes.titlecolor": INK, "legend.frameon": False, "legend.labelcolor": INK2})
    fig, ax = plt.subplots(2, 2, figsize=(11, 7.4))
    vmax = 2.6*min(r["rows"][0]["V"] for r in (b, a))
    P = [("V", "LD", "airspeed (m/s)", "L/D", "Glide ratio"), ("V", "sink", "airspeed (m/s)", "sink rate (m/s)", "Sink rate"),
         ("CD", "CL", "CD", "CL", "Drag polar, trimmed"), ("V", "trim", "airspeed (m/s)", "elevon (°, + down)", "Elevon trim")]
    for q, (x, y, xl, yl, t) in zip(ax.flat, P):
        for r, c, ls, l in ((b, OLD, "--", "before"), (a, NEW, "-", "after")):
            R = [dict(w, CD=w["CL"]/w["LD"]) for w in r["rows"] if w["V"] <= vmax and w["LD"] > 0]
            q.plot([w[x] for w in R], [w[y] for w in R], ls, color=c, lw=2, marker="o", ms=4, label=l)
        q.set(xlabel=xl, ylabel=yl, title=t)
        if y == "sink":
            q.invert_yaxis()
        if x == "CD":
            q.set_xlim(left=0); q.set_ylim(bottom=0)
        if y == "LD":
            q.set_ylim(bottom=0)
    ax[0][0].legend(loc="lower right")
    fig.suptitle("Before and after the optimisation (vortex lattice, trimmed, as built)", x=0.01, ha="left", fontweight="bold", color=INK)
    fig.tight_layout(); fig.savefig(os.path.join(out, "compare.png"), dpi=130, bbox_inches="tight", pad_inches=0.15); plt.close(fig)


def section(before, out, design_before, design_after, report_after=""):
    import make_report as MR
    b, a = figures(before, _read(before, "report.txt")), figures(out, report_after)
    M = metrics(b, a)
    if "rows" in b and "rows" in a:
        plot(b, a, out)
    json.dump(dict(before=os.path.basename(design_before)[:-5], after=os.path.basename(design_after)[:-5], metrics=M), open(os.path.join(out, "compare.json"), "w"), indent=1)
    mark = {"better": "▲ better", "worse": "▼ worse", "same": "=", "": ""}
    md = ["## Before and after", "", f"The design as it was (`{os.path.basename(design_before)}`) and after the optimisation (`{os.path.basename(design_after)}`), analysed the same way.", "",
          MR.table(["", "before", "after", ""], [(r["name"], r["before"] or "–", f"**{r['after']}**" if r["after"] else "–", mark[r["verdict"]]) for r in M], ["l", "r", "r", "l"]), ""]
    if "rows" in b and "rows" in a:
        md += [MR.img("compare.png", "polars before and after", out), ""]
    worse = [r["name"].split(" (")[0] for r in M if r["verdict"] == "worse"]
    if worse:
        md += [f"*The search weighs the glide ratio at three speeds against the limits for trim, stall, stability, flutter and strength; for that it gave up some of: {', '.join(worse)}.*", ""]
    ch = changed(design_before, design_after)
    md += ["### What changed", ""]
    md += [MR.table(["parameter", "before", "after"], [(f"`{n}`", f"`{x}`", f"`{y}`") for n, x, y in ch], ["l", "l", "l"]), ""] if ch else ["Nothing: the search found no better values.", ""]
    if re.search(r"==== generated: designed airfoils ====", _read(design_after)):
        md += ["The airfoils are designed for this wing (in the design file); their polars are in [5 Spanwise loading](#5-spanwise-loading).", ""]
    return md
