#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The aircraft's polar from the three methods side by side: lifting line (data.json), vortex lattice (vlm.txt), Navier-Stokes (cfd.json, if there).

Used by the report (tools/make_report.py) and for the designer's result card. Everything trimmed, with the CG as built.
  python3 tools/polars.py output/<design>/report      # -> polars.png, polars.json, prints the section
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
RHO = 1.225
NAMES = dict(line="Lifting line", vlm="Vortex lattice (VLM)", cfd="OpenFOAM (RANS)")
METHODS = [("", "Lifting line", "Vortex lattice (VLM)", "OpenFOAM (Navier-Stokes)"),
           ("used for", "the browser's figures, the *Quick* optimiser", "the *Thorough* optimiser, trim, CG, stability, loads", "a check of the finished design (`--cfd`, `make cfd`)"),
           ("the wing is", "one line of lift with the airfoils' polars", "a sheet of 1400 vortex panels with its true sweep and twist", "the real surface: fuselage, wing, elevons, winglets, fin"),
           ("induced drag", "yes, for a straight wing (sweep as a correction)", "yes", "yes"),
           ("profile drag", "airfoil polars (NeuralFoil)", "airfoil polars (NeuralFoil)", "computed, with laminar-turbulent transition; too high at high lift"),
           ("fuselage, corners", "estimated", "estimated", "computed: lift, wake, interference"),
           ("stall", "the first section at its maximum lift", "the first strip at its maximum lift", "separation in three dimensions, but too early"),
           ("time", "under a second", "about a minute", "10 to 30 minutes"),
           ("trust it for", "comparing designs quickly", "CG, trim, span loading, best L/D", "what the others only estimate: fuselage, corners, winglets, neutral point")]


def load(out):
    """{method: dict(rows: CL, CD, LD, V, de, alpha?; np, cla)} of a report folder"""
    import make_report as MR
    rd = lambda f: open(p, encoding="utf-8").read() if os.path.exists(p := os.path.join(out, f)) else ""
    d = json.loads(rd("data.json") or "{}"); P = {}; cg = None
    if d.get("polar"):
        c = {k: i for i, k in enumerate(d["polar_cols"])}; sc = d["sc"]; cg = sc["CG_BUILT"]
        R = [dict(CL=r[c["CL"]], V=r[c["V"]], LD=r[c["LD_built"]], CD=r[c["CL"]]/r[c["LD_built"]], de=r[c["trim_built"]]) for r in d["polar"] if r[c["LD_built"]] and r[c["LD_built"]] > 0 and r[c["cl_clmax"]] <= 1]
        if R: P["line"] = dict(rows=R, np=sc["NP"], cla=sc["CLA"]*np.pi/180)
    v = rd("vlm.txt"); e = MR.parse_vlm(v).get("env", {}).get("built") if v else None
    if e and e["rows"]:
        g = lambda k: [float(x) for x in re_row(v, k)[:2]]; n, a = g("neutral point X"), g("lift slope CL_alpha")
        P["vlm"] = dict(rows=sorted([dict(CL=float(r["CL"]), V=float(r["V"]), LD=float(r["LD"]), CD=float(r["CL"])/float(r["LD"]), de=float(r["trim"])) for r in e["rows"] if float(r["LD"]) > 0], key=lambda r: r["CL"]),
                        np=n[1] if len(n) > 1 else None, cla=a[1]*np.pi/180 if len(a) > 1 else None)
    f = json.loads(rd("cfd.json") or "{}")
    if f:
        import cfd
        sh = lambda Q: [dict(r, Cm=r["Cm"] + r["CL"]*((cg if cg is not None else f["cg"]) - f["cg"])/f["mac"]) for r in Q]      # (the moment about the CG as built)
        T = cfd.trimmed(sh(f["p0"]), sh(f["p1"]), f["W"], f["S"]) if f.get("p1") and len(f["p1"]) > 1 else []
        R = T or [dict(CL=r["CL"], CD=r["CD"], LD=r["CL"]/r["CD"], V=r["V"], de=0.0) for r in f["p0"]]
        P["cfd"] = dict(rows=sorted(R, key=lambda r: r["CL"]), np=f["np"], cla=f["cla"], trimmed=bool(T), points=f["p0"] + f["p1"], level=f["level"], cells=f["cells"])
    return P, cg, (d.get("sc") or {}).get("MAC") or f.get("mac"), (d.get("sc") or {}).get("cl_design") or f.get("cl_design")


def re_row(txt, key):
    """the numbers of a line of vlm.txt"""
    import re
    m = re.search("^" + re.escape(key) + r"[^\n]*?\)\s+(.*)$", txt, re.M); return re.findall(r"[-+]?\d+\.?\d*", m.group(1)) if m else []


def at(rows, CL, k):
    c = [r["CL"] for r in rows]; return float(np.interp(CL, c, [r[k] for r in rows])) if c and min(c) - 0.02 <= CL <= max(c) + 0.02 else None


def best(rows):
    return max(rows, key=lambda r: r["LD"])


def summary(P, cg, mac, cld):
    """key figures per method, for the table and the designer's page"""
    S = []
    for k, p in P.items():
        b = best(p["rows"]); s = min(p["rows"], key=lambda r: r["V"]/r["LD"]); end = lambda r: r in (p["rows"][0], p["rows"][-1])
        S.append(dict(key=k, name=NAMES[k], ld=round(b["LD"], 1), ld_cl=round(b["CL"], 2), ld_v=round(b["V"], 1), ld_end=end(b), sink=round(s["V"]/s["LD"], 2), sink_v=round(s["V"], 1), sink_end=end(s),
                      cd=at(p["rows"], cld, "CD"), trim=at(p["rows"], cld, "de"), np=p["np"], sm=100*(p["np"] - cg)/mac if p["np"] is not None and cg is not None else None, cla=p["cla"]))
    return S


def figure(P, fn):
    import matplotlib; matplotlib.use("Agg")
    import plot_analysis as PA
    plt = PA.plt; fig, ax = plt.subplots(1, 3, figsize=(13, 4.3)); col = dict(line=PA.C3, vlm=PA.C1, cfd=PA.C2); ls = dict(line="--", vlm="-", cfd="-")
    for k, p in P.items():
        R = p["rows"]; g = lambda q: [r[q] for r in R]; kw = dict(color=col[k], lw=2, ls=ls[k], label=NAMES[k], marker="o" if k == "vlm" else None, ms=4)
        ax[0].plot(g("CD"), g("CL"), **kw); ax[1].plot(g("CL"), g("LD"), **kw); ax[2].plot(g("V"), [r["V"]/r["LD"] for r in R], **kw)
    top = max(r["CD"] for k, p in P.items() for r in p["rows"] if r["CL"] > 0.1); ax[0].set_xlim(0, min(0.12, 1.05*top)); vs = [r["V"] for r in P.get("vlm", next(iter(P.values())))["rows"]]
    for a, t, x, y in zip(ax, ("Drag polar", "Glide ratio", "Sink rate"), ("CD", "CL", "airspeed (m/s)"), ("CL", "L/D", "sink (m/s)")): a.set_title(t, loc="left"); a.set_xlabel(x); a.set_ylabel(y)
    ax[1].set_ylim(bottom=0); ax[2].set_xlim(0.9*min(vs), 2.2*min(vs)); q = [r["V"]/r["LD"] for p in P.values() for r in p["rows"] if r["V"] < 2.2*min(vs)]; ax[2].set_ylim(1.08*max(q), 0); ax[0].legend(loc="lower right")
    fig.tight_layout(); fig.savefig(fn, dpi=130); plt.close(fig)


def section(out, level="####"):
    """the report's section (markdown lines); writes polars.png and polars.json"""
    P, cg, mac, cld = load(out)
    if len(P) < 2: return []
    S = summary(P, cg, mac, cld); figure(P, os.path.join(out, "polars.png"))
    with open(os.path.join(out, "polars.json"), "w", encoding="utf-8") as f: json.dump(dict(methods=S, cl=cld), f, indent=1)
    q = lambda v, s, u="": "-" if v is None else format(v, s) + u; e = lambda b: " (end of its range)" if b else ""
    row = lambda t, f: "| " + t + " | " + " | ".join(f(s) for s in S) + " |"
    md = [f"{level} Polars: " + ", ".join(NAMES[k].split(" (")[0].replace("Lifting", "lifting").replace("Vortex", "vortex") for k in P), "", "![polars of the methods](polars.png)", "",
          "| trimmed, CG as built | " + " | ".join(s["name"] for s in S) + " |", "|---" + "|---:"*len(S) + "|",
          row("best L/D", lambda s: f"{s['ld']:.1f} at CL {s['ld_cl']:.2f}, {s['ld_v']:.1f} m/s{e(s['ld_end'])}"), row("least sink", lambda s: f"{s['sink']:.2f} m/s at {s['sink_v']:.1f} m/s{e(s['sink_end'])}"),
          row(f"CD at CL {cld:.2f}", lambda s: q(s["cd"], ".4f")), row("elevon trim there (+ down)", lambda s: q(s["trim"], "+.1f", "°")), row("neutral point X", lambda s: q(s["np"], ".1f", " mm")),
          row("static margin", lambda s: q(s["sm"], ".1f", " %")), row("lift slope", lambda s: q(s["cla"], ".4f", " /deg")), ""]
    if "line" in P and "vlm" in P and abs(P["line"]["np"] - P["vlm"]["np"]) > 0.02*mac:
        md += [f"*The two neutral points are {abs(P['line']['np'] - P['vlm']['np']):.0f} mm apart: the lifting line does not see how sweep shifts the load along the chord and the span. The CG is placed with the VLM's, "
               "so read the lifting line's trim and static margin in this table as its error, not as the aircraft's.*", ""]
    if "cfd" in P and "vlm" in P:
        a, b = best(P["cfd"]["rows"])["LD"], best(P["vlm"]["rows"])["LD"]
        md += [f"*OpenFOAM's best L/D is {100*abs(a/b - 1):.0f} % {'below' if a < b else 'above'} the VLM's. Part of it is real (fuselage, corners, separation), part is the method's own error: against a wind tunnel it gives too much drag "
               "at high lift. Expect to fly between the two. For the wing's own drag trust the VLM, for the neutral point look at both and fly the first flights with the CG on the safe, forward side.*", ""]
    md += ["| " + " | ".join(METHODS[0]) + " |", "|---|---|---|---|"] + ["| " + " | ".join((f"**{r[0]}**", *r[1:])) + " |" for r in METHODS[1:]]
    return md + [""] + ([] if "cfd" in P else ["*OpenFOAM: not computed in this run. In the designer tick \"OpenFOAM polars\" under Optimise, Thorough, or `make cfd`.*", ""]) + films(out)


def films(out):
    """the animations of tools/cfd_flow.py"""
    p = os.path.join(out, "flow.json")
    if not os.path.exists(p): return []
    with open(p, encoding="utf-8") as f: R = [r for r in json.load(f)["runs"] if os.path.exists(os.path.join(out, r["gif"]))]
    if not R: return []
    md = ["#### Turbulent flow at high angles of attack", ""]
    for r in R: md += [f"![Flow at {r['alpha']:.0f} deg]({r['gif']})", "", f"*{r['alpha']:.0f}°, {r['V']:.1f} m/s: mean CL {r['CL']:.2f} (fluctuating by ± {r['sdCL']:.3f}), CD {r['CD']:.3f}. {r['ms']:.0f} ms of flight in slow motion.*", ""]
    return md + ["*A time-dependent simulation (detached-eddy, OpenFOAM): the large eddies of the separated flow are computed, smaller ones and the attached boundary layer are modelled. Blue: the flow comes back (stalled), "
                 "red: faster than the aircraft. One half is computed, the other is its mirror image. The PDF shows the first picture only; the GIF files move in the HTML report.*", ""]


if __name__ == "__main__":
    print("\n".join(section(sys.argv[1])))
