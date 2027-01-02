#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Design report: one folder per design, linked Markdown documents around the generated data.

Reads what the other tools wrote into the report folder (run via `make report`):
  data.json                     tools/plot_analysis.py (lifting line: geometry, polar sweep, masses, stability)
  vlm.txt                       tools/vlm_wing.py (VLM: comparison, flight envelope, dynamic modes)
  geometry_check.txt, vase_check.txt, checks.png, vase_failures.png   tools/check_parts.py
  planform/spanwise/polar/mass/stability/vlm_loading.png             diagrams
  assembly.png, exploded.png, exploded_flap.png                       OpenSCAD renders
and the design file(s). Writes ONE annotated document, README.md: overview, configuration, weights and
balance, performance, spanwise loading, stability, dynamic modes, parts and checks, all parameters; every
section with a short aerodynamic explanation of its data (computed from the numbers, e.g. drag split,
nose weight for the target margin, mode verdicts). Also performance.csv and performance.png.

usage: python tools/make_report.py designs/wing1860_fin_motor.scad --out reports/wing1860_fin_motor [--stl stl]
"""
import argparse, datetime, json, os, re, subprocess
from fwrun import run          # subprocess.run that reports failed commands

import numpy as np

G0 = 9.81


# ---------------------------------------------------------------- helpers
def read(path):
    return open(path).read() if os.path.exists(path) else None


def table(head, rows, align=None):
    align = align or ["l"] + ["r"]*(len(head) - 1)
    sep = ["---:" if a == "r" else ":---:" if a == "c" else "---" for a in align]
    out = ["| " + " | ".join(head) + " |", "| " + " | ".join(sep) + " |"]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


def img(path, alt, out):
    return f"![{alt}]({path})" if os.path.exists(os.path.join(out, path)) else f"*({alt}: not generated)*"


def nav(current):
    pages = [("README.md", "Overview"), ("configuration.md", "Configuration"), ("weights.md", "Weights"),
             ("performance.md", "Performance"), ("stability.md", "Stability"), ("parts.md", "Parts & checks")]
    return " · ".join(f"**{t}**" if f == current else f"[{t}]({f})" for f, t in pages)


def git_rev():
    try:
        r = run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True, quiet=True)
        d = run(["git", "status", "--porcelain", "--untracked-files=no"], capture_output=True, text=True, quiet=True)
        return r.stdout.strip() + (" + uncommitted changes" if d.stdout.strip() else "")
    except OSError:
        return "?"


# ---------------------------------------------------------------- design file parameters
def parse_scad(path):
    """Top-level assignments [(section, name, value, comment)] of a design file (multi-line values joined)."""
    params, section, buf, start = [], "", None, None
    for line in open(path):
        m = re.match(r"\s*/\*\s*\[(.+?)\]\s*\*/", line)
        if m and buf is None:
            section = m.group(1); continue
        if buf is None:
            m = re.match(r"([A-Za-z_]\w*)\s*=\s*(.*)$", line)
            if not m or line.startswith((" ", "\t")):
                continue
            start, buf = m.group(1), m.group(2)
        else:
            buf += " " + line.strip()
        code = re.sub(r"//.*", "", buf)
        if code.count("[") == code.count("]") and code.count("(") == code.count(")") and ";" in code:
            val = code[:code.rindex(";")].strip()
            cm = re.search(r";\s*//\s*(.*)$", buf)
            params.append((section, start, re.sub(r"\s+", " ", val), cm.group(1).strip() if cm else ""))
            buf = None
    return params


def includes(path):
    base = os.path.dirname(path)
    # base designs only: included files that sit next to the design (not the library or the airfoils)
    return [os.path.normpath(os.path.join(base, f)) for f in re.findall(r"include\s*<([^>]+\.scad)>", read(path) or "")
            if "/" not in f]


def base_chain(path):
    """The designs a design is built on, the nearest first (each includes the next)."""
    out = []
    todo = includes(path)
    while todo:
        b = todo.pop(0)
        if b not in out and os.path.basename(b) != os.path.basename(path) and os.path.exists(b):
            out.append(b); todo += includes(b)
    return out


# ---------------------------------------------------------------- VLM text
def hinge_faults(h):
    """what is wrong with the design's hinge stations (aeroelastic.json)"""
    f = [f"utilisation {h['u_cur']:.2f}"] + (["unevenly spread"] if h.get("uneven", 0) > 0.05 else []) + ([] if h.get("allowed", True) else ["a slot where none may be"])
    return ", ".join(f)


def hinge_section(X):
    """the hinge stations of the design and the recommended ones (tools/aeroelastic.py)"""
    rows = []
    for k, h in X["hinges"].items():
        nm = "elevon" if k == "el" else "flaperon"
        st = lambda v: ", ".join(f"{x:.0f}" for x in v)
        rows.append((nm, "design", st(h["cur"]), len(h["cur"]), f"{h['u_cur']:.2f}", hinge_faults(h) if h.get("new") else "kept: as good as the best found"))
        if h.get("new"):
            rows.append((nm, "**recommended**", f"**{st(h['best'])}**", len(h["best"]), f"{h['u_best']:.2f}", ""))
    md = ["**Hinge placement.** Every surface as a beam on its hinges under the VLM's loads; utilisation 1 = the TPU web, the glue or the hinge gap at "
          "its limit. The search covers the whole surface: 2 hinges or more per printed part, clear of pins, joints and their sleeves, the servo bay and the servo horn's slot, no long "
          "free ends.", "", table(["surface", "", "hinges at s (mm)", "per side", "utilisation", "remark"], rows, ["l", "l", "l", "r", "r", "l"]), ""]
    if X.get("params"):
        md += ["```", *[f"{k} = {v};" for k, v in X["params"].items()], "```", "", "`make optimize-structure STRUCT_ARGS=--apply` writes them (and the rods) into the design.", ""]
    return md


def rod_section(path):
    """the carbon rods of the design and the recommended ones (tools/spar_opt.py)"""
    if not os.path.exists(path):
        return ["(carbon rods not sized: `make spars`)", ""]
    X = json.load(open(path)); c, b, n = X["current"], X.get("best"), X.get("near")
    v = lambda x: "–" if x is None else f"{x:.0f}"
    row = lambda t, r: (t, f"{r['main']} to s {r['me']:.0f}", f"{r['rear']} to s {r['re']:.0f}", f"{r['mass']:.0f}", v(r["v_sym"]), v(r["v_anti"]), ", ".join(r.get("fails") or []) or "passes")
    same = b and all(b[k] == c[k] for k in ("main", "me", "rear", "re"))
    rows = [row("design", c)] + ([row("**recommended**", b)] if b and not same else [row("best compromise", n)] if n else [])
    md = [f"**Carbon rods.** The lightest catalogue rods that carry the ultimate loads, fit their printed bores and keep flutter, divergence and roll reversal above "
          f"{X['margin']:g} × V_D = {X['margin']*X['vd']:.0f} m/s (– : none in the sweep): **[spars.md](spars.md)** (`make spars`).", "",
          table(["", "main rod", "rear rod", "rods (g)", "flutter sym (m/s)", "anti (m/s)", "checks"], rows, ["l", "l", "l", "r", "r", "r", "l"]), ""]
    if same:
        md += ["The design's rods are the right ones: they pass, and nothing in the catalogue is more than 5 % lighter.", ""]
    elif not b:
        md += ["No rods in the catalogue that fit this wing pass everything" + ("." if n else ", and none does better than the design's: fly it slower (see spars.md)."), ""]
    if X.get("params"):
        md += ["```", *[f"{k} = {q:g};" for k, q in X["params"].items()], "```", ""]
    return md + ["![rod layouts: mass against flutter speed](spars.png)", ""]


def parse_vlm(txt):
    if not txt:
        return {}
    out = {"env": {}}
    for blk in re.split(r"\n(?=flight envelope, )", txt):
        m = re.match(r"flight envelope, (.+?), CG X ([\d.]+): trimmed stall CL ([\d.]+) -> ([\d.]+) m/s", blk)
        if not m:
            continue
        rows = []
        for l in blk.splitlines()[2:]:
            if not l.strip():                      # the table ends at the first blank line (the flaperon study follows)
                break
            f = re.sub(r"(?<=\d)(?=[+-]\d)", " ", l).split()        # (a wide angle may touch the column before it)
            if len(f) >= 6 and re.match(r"^[\d.]+$", f[0]):
                rows.append(dict(V=float(f[0]), CL=float(f[1]), trim=float(f[3]), LD=float(f[4]), sink=float(f[5])))
        out["env"]["built" if m.group(1).startswith("as built") else "target"] = dict(
            label=m.group(1), by_elevon="(elevon limited" in blk.split("\n", 1)[0], cg=float(m.group(2)), cl_stall=float(m.group(3)), v_stall=float(m.group(4)), rows=rows)
    m = re.search(r"^(=== .*?)\n(.*?)\n\(lifting line at its own NP", txt, re.S | re.M)
    out["compare"] = (m.group(1) + "\n" + m.group(2)) if m else ""
    out["modes"] = "\n".join(re.findall(r"^(dynamic modes.*?(?:\n  .*)+)", txt, re.M))
    return out


NP_TOL = 2.5          # % MAC: the design's neutral point and the VLM's may differ by that much (np_shift; web/src/wizard.js: the same)


def balance_flags(sc, txt):
    """what the VLM's figures (vlm.txt) say against the balance as built: [(topic, sentence)]"""
    out = []
    m = re.search(r"neutral point X \(mm\)\s+(-?[\d.]+)\s+(-?[\d.]+)", txt or "")
    if m:
        off = (float(m.group(2)) - float(m.group(1)) - sc.get("np_shift", 0))/sc["MAC"]*100
        if abs(off) > NP_TOL:
            out.append(("neutral point", f"the design counts on a static margin of {sc['SM_BUILT']:.1f} % as built, by the vortex lattice it is {sc['SM_BUILT'] + off:.1f} % "
                        f"(target {sc['target_sm']:g} %): np_shift = {sc.get('np_shift', 0):g} belongs to another wing, this one needs {float(m.group(2)) - float(m.group(1)):.1f}. "
                        "Repair (web page) or an optimisation sets it and balances the design again"))
    env = (parse_vlm(txt).get("env") or {}).get("built")
    if env and env["by_elevon"]:
        out.append(("slow flight", f"as built the up-elevon ends before the wing stalls (at {env['v_stall']:.1f} m/s, CL {env['cl_stall']:.2f}): too nose-heavy to fly slower, "
                    "and nothing is left there to roll with"))
    return out


def free_text(md, sc):
    """the report's words for a free-flying design (web/src/report_free.js, which the web designer's report uses, too)"""
    if not sc.get("free"):
        return md
    t = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "web", "src", "report_free.js"), encoding="utf-8").read().split("export default", 1)[1]
    T = json.loads(t[t.index("{"):t.rindex("}") + 1])
    for a, b in T["all"] + T["either"] + ([] if sc["motor"] > 0 else T["glider"]):
        md = md.replace(a, b)
    for a, b in T["cut"]:
        i = md.find(a); j = md.find(b, i)
        if i >= 0 and j >= 0:
            md = md[:i] + md[j:]
    # the sections whose tools model control surfaces (design_io.need_controls)
    return re.sub(r"(## (?:7|9|10|12|13|14) [^\n]+\n\n)(?:- |\()[^\n]*\n", lambda m: m[1] + "(not for free-flying designs: this analysis models the control surfaces. The web designer estimates "
                  "stability, Dutch roll, carbon rods and flutter: its Repair wizard.)\n", md)


# ---------------------------------------------------------------- performance
def performance(D):
    sc = D["sc"]; c = D["polar_cols"]; P = np.array(D["polar"])
    col = lambda n: P[:, c.index(n)]
    V, CL, LD = col("V"), col("CL"), col("LD_built")
    ok = col("cl_clmax") < 1.0                              # below the first local stall
    W = sc["AUW"]/1000*G0
    o = np.argsort(V); V, CL, LD, ok = V[o], CL[o], LD[o], ok[o]
    Vf = np.linspace(V[ok].min(), V.max(), 800)
    LDf = np.interp(Vf, V, LD); sink = Vf/LDf
    i_sink, i_ld = np.argmin(sink), np.argmax(LDf)
    # powered: linear thrust drop to the pitch speed (assumed motor data, see configuration); glider (motor = false): none
    mo = sc.get("motor", 1) > 0
    Vp = 0.85*sc["motor_kv"]*3.6*sc["battery_cells"]*sc["prop_pitch"]*0.0254/60 if mo else float("nan")
    T0 = sc["static_thrust"]/1000*G0 if mo else 0.0
    T = np.clip(T0*(1 - Vf/Vp), 0, None) if mo else np.zeros_like(Vf); Dg = W/LDf
    climb = (T - Dg)*Vf/W
    over = T >= Dg
    vmax = Vf[over].max() if over.any() and mo else float("nan")
    vmax_note = "" if not (mo and over[-1]) else f" (thrust still exceeds drag at {Vf[-1]:.0f} m/s, the end of the polar)"
    k = np.argmax(climb)
    return dict(V=Vf, LD=LDf, sink=sink, T=T, D=Dg, climb=climb, Vp=Vp, T0=T0, W=W, motor=mo,
                v_minsink=Vf[i_sink], minsink=sink[i_sink], v_bestld=Vf[i_ld], bestld=LDf[i_ld], sink_bestld=sink[i_ld],
                v_stall=sc["V_STALL"], v_cruise=sc["V"], vmax=vmax, vmax_note=vmax_note,
                climb_max=climb[k], v_climb=Vf[k], CL=np.interp(Vf, V, CL))


def perf_plot(p, sc, out, name):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    C1, C2, C3, INK, INK2, MUTED, GRID, SURF = "#2a78d6", "#eb6834", "#1baf7a", "#0b0b0b", "#52514e", "#8c8b86", "#e4e3df", "#fcfcfb"
    plt.rcParams.update({"figure.facecolor": SURF, "axes.facecolor": SURF, "savefig.facecolor": SURF, "axes.edgecolor": GRID,
                         "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "axes.grid": True,
                         "grid.color": GRID, "grid.linewidth": 0.6, "axes.axisbelow": True, "axes.spines.top": False,
                         "axes.spines.right": False, "font.size": 9, "axes.titlesize": 11, "axes.titleweight": "bold",
                         "axes.titlelocation": "left", "axes.titlecolor": INK, "lines.linewidth": 2,
                         "legend.frameon": False, "legend.fontsize": 8, "legend.labelcolor": INK2})
    if not p["motor"]:                                     # glider: the sink polar only
        fig, a = plt.subplots(figsize=(7, 4.2))
        a.plot(p["V"], -p["sink"], color=C1, label="sink, trimmed as built")
        a.plot(p["v_minsink"], -p["minsink"], "o", ms=8, color=C3, mec=SURF, mew=2)
        a.annotate(f"min sink {p['minsink']:.2f} m/s at {p['v_minsink']:.1f} m/s", (p["v_minsink"], -p["minsink"]),
                   xytext=(6, 6), textcoords="offset points", color=INK2, fontsize=8)
        a.plot([0, p["v_bestld"]*1.6], [0, -p["sink_bestld"]*1.6], color=MUTED, lw=1, ls="--", label=f"best glide L/D {p['bestld']:.1f}")
        a.set(xlabel="airspeed (m/s)", ylabel="vertical speed (m/s)", title="Glide: speed polar"); a.legend(loc="lower left")
        a.set_xlim(0, p["V"].max()); a.set_ylim(-p["sink"].max()*1.05, 0.2)
        fig.suptitle(f"{name}: glider performance ({sc['AUW']:.0f} g)", x=0.01, ha="left", fontweight="bold", color=INK)
        fig.tight_layout(); fig.savefig(os.path.join(out, "performance.png"), dpi=130, bbox_inches="tight", pad_inches=0.15)
        plt.close(fig); return
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
    a = ax[0]
    a.plot(p["V"], p["T"], color=C2, label=f"thrust (assumed {sc['static_thrust']:g} g static, V_pitch {p['Vp']:.1f} m/s)")
    a.plot(p["V"], p["D"], color=C1, label="drag, trimmed as built")
    if np.isfinite(p["vmax"]):
        a.axvline(p["vmax"], color=INK2, lw=1, ls="--")
        a.annotate(f"top speed {p['vmax']:.1f} m/s", (p["vmax"], 0.55), xycoords=("data", "axes fraction"),
                   xytext=(-4, 0), textcoords="offset points", ha="right", va="top", color=INK2, fontsize=8)
    a.set(xlabel="airspeed (m/s)", ylabel="force (N)", title="Level flight: thrust and drag")
    a.set_ylim(0, max(p["T"].max(), p["D"].max())*1.3); a.legend(loc="upper right")
    a = ax[1]
    a.plot(p["V"], p["climb"], color=C3, label="climb rate (thrust − drag) · V / W")
    a.plot(p["V"], -p["sink"], color=C1, label="glide (motor off)")
    a.axhline(0, color=INK2, lw=0.8)
    a.plot(p["v_climb"], p["climb_max"], "o", ms=8, color=C3, mec=SURF, mew=2)
    a.annotate(f"max climb {p['climb_max']:.1f} m/s at {p['v_climb']:.1f} m/s", (p["v_climb"], p["climb_max"]),
               xytext=(6, 6), textcoords="offset points", color=INK2, fontsize=8)
    a.set(xlabel="airspeed (m/s)", ylabel="vertical speed (m/s)", title="Climb and glide"); a.legend(loc="lower left")
    fig.suptitle(f"{name}: powered performance ({sc['AUW']:.0f} g; motor data assumed, see configuration)",
                 x=0.01, ha="left", fontweight="bold", color=INK)
    fig.tight_layout(); fig.savefig(os.path.join(out, "performance.png"), dpi=130, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)


# ---------------------------------------------------------------- documents
COUNTS = {"wing panels": 2, "root sections": 2, "mid sections": 2, "flap sections": 2, "tip sections": 2, "outer sections": 2, "elevons": 2,
          "main spar": 2, "rear spar": 2, "servo boxes": 2, "servo cradles": 2, "TPU hinges": 8, "servos": 2,
          "winglets": 2}
PRINTED = {"wing panels": "wing_left/right", "root sections": "root_left/right", "mid sections": "mid_left/right", "flap sections": "flap_left/right",
           "tip sections": "tip_left/right", "outer sections": "outer_left/right",
           "elevons": "elevon + elevon_tip, left/right",
           "fuselage + hatches": "body_nose, body_tail, hatch_nose, hatch_tail", "joiner": "joiner left/right, joiner_base",
           "tail cone, mount, fin": "body_end, motor_mount, fin", "tail cone, fin": "body_end, fin", "tail cone, mount, V-tail": "body_end, motor_mount, vtail_mount, vtail left/right", "tail cone, V-tail": "body_end, vtail_mount, vtail left/right", "ballast": "lead / steel (tail_ballast)", "servo boxes": "servo_box, servo_cover, servo_horn",
           "servo cradles": "servo_cradle, servo_foot left/right",
           "TPU hinges": "hinges", "winglets": "winglet_root + winglet, left/right",
           "elevons + flaperons": "elevon + elevon_tip, flaperon + flaperon2 ..., left/right",
           "servo cradles, servo boxes": "servo_cradle, servo_foot (flaperons), servo_box, servo_cover, servo_horn (elevons), left/right"}
COUNTS |= {"elevons + flaperons": 2, "servo cradles, servo boxes": 2}
PRINTED |= {"drop door": "drop_door", "payload release": "release_mount, drop_latch", "camera + mount": "cam_mount"}
for _k in range(1, 9):                 # mid_count > 1: one item per mid section
    COUNTS[f"mid sections {_k}"] = 2; PRINTED[f"mid sections {_k}"] = f"{'mid' if _k == 1 else f'mid{_k}'}_left/right"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design"); ap.add_argument("--out", required=True); ap.add_argument("--stl", default="output/wing1860_fin_motor/stl")
    ap.add_argument("--before", default=None, help="analysis folder of the design before the optimisation: a section compares the two (tools/pipeline.py)")
    ap.add_argument("--before-design", default=None, help="its design file")
    a = ap.parse_args()
    out = a.out
    D = json.load(open(os.path.join(out, "data.json")))
    sc, name = D["sc"], D["name"]
    if sc.get("free"):                        # the margin the washout gives is the one to balance for
        sc["target_sm"] = round(sc["SM_TGT"], 1)
    if any(i["name"] in ("outer sections", "wing panels") for i in D["items"]) and not sc.get("el_two"):   # wing_sections = 1, 2: one elevon part
        PRINTED["elevons"] = "elevon, left/right"
    if sc.get("body_mid"):
        PRINTED["fuselage + hatches"] = "body_nose, body_mid, body_tail, hatch_nose, hatch_tail"
    if sc.get("hs_n"):
        COUNTS["TPU hinges"] = 2*int(sc["hs_n"])
    vlm = parse_vlm(read(os.path.join(out, "vlm.txt")))
    p = performance(D)
    perf_plot(p, sc, out, name)
    stamp = f"Generated {datetime.date.today():%Y-%m-%d} from `{a.design}` (git {git_rev()})."
    WL = sc["AUW"]/(sc["AREA"]/1e4)
    envb = vlm.get("env", {}).get("built")

    def env_best(e):
        r = [x for x in e["rows"]] if e else []
        return (min(r, key=lambda x: x["sink"]), max(r, key=lambda x: x["LD"])) if r else (None, None)
    vs_b, vl_b = env_best(envb)

    # ---- performance.csv
    with open(os.path.join(out, "performance.csv"), "w") as f:
        f.write("V_m_s,CL,LD_trimmed_built,sink_m_s,thrust_N,drag_N,climb_m_s\n")
        for i in range(0, len(p["V"]), 8):
            f.write(f"{p['V'][i]:.2f},{p['CL'][i]:.3f},{p['LD'][i]:.2f},{p['sink'][i]:.3f},{p['T'][i]:.2f},"
                    f"{p['D'][i]:.2f},{p['climb'][i]:.2f}\n")

    # ---- polar values at a CL (lifting line, elevon neutral)
    P = np.array(D["polar"]); pc = D["polar_cols"]; pcol = lambda n: P[:, pc.index(n)]
    at = lambda n, cl: float(np.interp(cl, pcol("CL"), pcol(n)))
    cld, cdi, cdp, cdb = sc["cl_design"], at("CDi", sc["cl_design"]), at("CDp", sc["cl_design"]), at("CD_base", sc["cl_design"])
    cd_tot = cdi + cdp + cdb
    clb = float(np.interp(p["v_bestld"], p["V"], p["CL"]))
    cdi_b, cdp_b = at("CDi", clb), at("CDp", clb)
    nu = 1.5e-5
    re_mac = sc["V"]*sc["MAC"]/1000/nu
    vlm_sm = None
    m = re.search(r"as built: SM % / trim / L/D\s+([\d.]+) / ([+-][\d.]+) / ([\d.]+)\s+([\d.]+) / ([+-][\d.]+) / ([\d.]+)",
                  vlm.get("compare", ""))
    if m:
        vlm_sm, vlm_trim, vlm_ld = float(m.group(4)), float(m.group(5)), float(m.group(6))
    # the design balances on the VLM neutral point (np_shift): its as-built margin is the VLM's
    on_vlm = bool(sc.get("np_shift")) and vlm_sm is not None
    sm_b = vlm_sm if on_vlm else sc["SM_BUILT"]
    sm_src = "VLM" if on_vlm else ("design neutral point" if sc.get("np_shift") else "lifting line")
    # SM_BUILT (and the target) are on the design neutral point (lifting line + np_shift); the lifting line's own
    sm_sh = sc.get("np_shift", 0)/sc["MAC"]*100
    sm_ll = sc["SM_BUILT"] - sm_sh
    m = re.search(r"neutral point X \(mm\)\s+([\d.]+)\s+([\d.]+)", vlm.get("compare", ""))
    vlm_np = float(m.group(2)) if m else None
    modes = parse_modes(read(os.path.join(out, "vlm.txt")) or "")
    # nose weight that brings the CG to the target (placed 30 mm behind the nose tip)
    x_nw = sc["X_NOSE"] + 30
    bay_out = not (sc["BAY0"] <= sc["X_BATT_TGT"] <= sc["BAY1"])
    bay_short = bay_out and abs(sm_b - sc["target_sm"]) >= 1     # the bay end misses the target by 1 % or more
    nose_w = sc["AUW"]*(sc["CG_BUILT"] - sc["CG_TGT"])/(sc["CG_TGT"] - x_nw) if sc["CG_BUILT"] > sc["CG_TGT"] else 0
    gtxt, vtxt = read(os.path.join(out, "geometry_check.txt")), read(os.path.join(out, "vase_check.txt"))
    g_ok, v_ok = bool(gtxt and "geometry: OK" in gtxt), bool(vtxt and "vase: OK" in vtxt)
    for f in ("configuration.md", "weights.md", "performance.md", "stability.md", "parts.md"):   # older multi-file layout
        if os.path.exists(os.path.join(out, f)):
            os.remove(os.path.join(out, f))

    # ---- notes
    warn = []
    warn += [f"**{t}**: {s}." for t, s in balance_flags(sc, read(os.path.join(out, "vlm.txt")))]
    if gtxt and not g_ok:
        warn.append("the geometry check failed: see [Parts and checks](#8-parts-and-checks)")
    if vtxt and not v_ok:
        warn.append("the vase-mode check failed: see [Parts and checks](#8-parts-and-checks)")
    # (no note when the margin as built is within 1 % of the target, e.g. the battery a few millimetres past its bay)
    if bay_short:
        warn.append(f"the battery would have to sit at X {sc['X_BATT_TGT']:.0f} mm for the target static margin of "
                    f"{sc['target_sm']:g} %, outside its bay; as built the margin is {sm_b:.1f} % ({sm_src})"
                    + (f", {vlm_sm:.1f} % (VLM)" if vlm_sm is not None and not on_vlm else "")
                    + (f": about {nose_w:.0f} g of nose weight would restore the target" if nose_w >= 1 else "")
                    + " (see [Weights and balance](#3-weights-and-balance))")
    elif sm_b < 5:
        warn.append(f"static margin as built only {sm_b:.1f} % ({sm_src})")
    aj = os.path.join(out, "aeroelastic.json")
    if os.path.exists(aj):
        X = json.load(open(aj))
        req = X["margin"]*X["vd"]
        low = [(v, t) for v, t in ((X.get("v_flutter"), "flutter"), (X.get("v_div"), "divergence"), (X.get("v_rev"), "roll reversal")) if v and v < req]
        if low:
            v, t = min(low)
            warn.append(f"{t} at {v:.0f} m/s, below {X['margin']:g} × V_D = {req:.0f} m/s: see [10 Aeroelastics and hinges](#10-aeroelastics-and-hinges)")
    pj = os.path.join(out, "propulsion.json")
    if p["motor"] and os.path.exists(pj):
        o = json.load(open(pj))["own"]
        if not o["ok"]:
            warn.append(f"the motor / prop setup misses requirements ({'; '.join(o['fails'])}): see [11 Propulsion](#11-propulsion)")
    fj = os.path.join(out, "flight.json")
    if os.path.exists(fj):
        X = json.load(open(fj))
        if X.get("fails"):
            warn.append(f"flight checks: {'; '.join(X['fails'])}: see [12 Flight checks](#12-flight-checks)")
    sj = os.path.join(out, "service.json")
    if os.path.exists(sj):
        X = json.load(open(sj)); sv = []
        h40 = [h for h in X["heat"] if h["T"] == 40]
        if h40 and min(v if v is not None else 1e9 for v in (h40[0]["sym"], h40[0]["anti"])) < X["vreq"]:
            sv.append(f"at 40 °C flutter drops below {X['vreq']:.0f} m/s")
        if any(t["u"] > 1 for t in X["mount"]):
            sv.append("the tail cone is too weak for the motor")
        if X["launch"]["n_ult"]/X.get("sf", 1.5) < X["launch"]["need"]:
            sv.append(f"a hard hand launch ({X['launch']['need']:g} g) overloads the wing")
        if sv:
            warn.append(f"service loads: {'; '.join(sv)}: see [13 Service loads](#13-service-loads)")
    if os.path.exists(aj):
        for k, h in json.load(open(aj))["hinges"].items():
            if h.get("new"):
                bad = h["u_cur"] > 1 or h.get("uneven", 0) > 0.05 or not h.get("allowed", True)
                warn.append(f"{'elevon' if k == 'el' else 'flaperon'} hinges {'badly placed' if bad else 'could be placed better'} ({hinge_faults(h)}): recommended stations in "
                            "[10 Aeroelastics and hinges](#10-aeroelastics-and-hinges)")
    oj = os.path.join(out, "spars.json")
    if os.path.exists(oj):
        X = json.load(open(oj))
        if X.get("best") and not X.get("applied"):
            b = X["best"]
            cur = X.get("current") or {}
            if (b["main"], round(b["me"]), b["rear"], round(b["re"])) != (cur.get("main"), round(cur.get("me") or 0), cur.get("rear"), round(cur.get("re") or 0)):
                warn.append(f"spar sizing for flutter recommends main {b['main']} to s {b['me']:.0f}, rear {b['rear']} to s {b['re']:.0f}: "
                            "see [10 Aeroelastics and hinges](#10-aeroelastics-and-hinges)")
    if p["motor"]:
        warn.append("top speed and climb rate use **assumed** motor data (`motor_kv`, `prop_pitch`, `battery_cells`, "
                    "`static_thrust`): set them in the design file")

    md = [f"# {name}: design report", "", stamp, ""]
    md += ["**Contents:** " + ("[Before and after](#before-and-after) · " if a.before and a.before_design else "") + "[1 Overview](#1-overview) · [2 Configuration](#2-configuration) · "
           "[3 Weights and balance](#3-weights-and-balance) · [4 Performance](#4-performance) · "
           "[5 Spanwise loading](#5-spanwise-loading) · [6 Stability](#6-stability) · [7 Dynamic modes](#7-dynamic-modes) · "
           "[8 Parts and checks](#8-parts-and-checks) · [9 Structure](#9-structure) · [10 Aeroelastics and hinges](#10-aeroelastics-and-hinges) · [11 Propulsion](#11-propulsion) · [12 Flight checks](#12-flight-checks) · [13 Service loads](#13-service-loads) · [14 Flight controller](#14-flight-controller) · [Appendix: all parameters](#appendix-all-parameters)", ""]
    if warn:
        md += ["> **Notes**", ">"] + [f"> * {w}" for w in warn] + [""]

    if a.before and a.before_design:
        import compare
        md += compare.section(a.before, out, a.before_design, a.design, read(os.path.join(a.stl, "report.txt")) or "")

    # ================================================================ 1 overview
    key = [
        ("span / area / aspect ratio", f"{sc['span']:.0f} mm / {sc['AREA']/1e4:.1f} dm² / {sc['AR']:.2f}"),
        ("MAC / sweep / washout", f"{sc['MAC']:.0f} mm / {sc['sweep']:g}° / {sc['washout']:g}°"),
        ("all-up weight / wing loading", f"{sc['AUW']:.0f} g / {WL:.1f} g/dm²"),
        ("static margin (target / as built)", f"{sc['target_sm']:g} % / {sm_b:.1f} %" + (" (VLM)" if on_vlm else "")),
        ("stall speed", f"{p['v_stall']:.1f} m/s" + (f" ({envb['v_stall']:.1f} m/s trimmed, VLM)" if envb else "")),
        ("minimum sink", f"{p['minsink']:.2f} m/s at {p['v_minsink']:.1f} m/s"),
        ("best glide ratio", f"{p['bestld']:.1f} at {p['v_bestld']:.1f} m/s"),
        ("design point", f"CL {cld:g} at {p['v_cruise']:.1f} m/s, trimmed L/D {sc['LD_BUILT']:.1f}"),
    ] + ([("flies by itself (CG as built)", f"CL {sc['CL_BUILT']:.2f}; no control surfaces, no remote control")] if sc.get("free") else []) + ([("top speed, level (assumed motor)", f"{p['vmax']:.1f} m/s{p['vmax_note']}"),
          ("max climb rate (assumed motor)", f"{p['climb_max']:.1f} m/s at {p['v_climb']:.1f} m/s")] if p["motor"] else
         [("motor", "none (glider): hand launch, bungee or slope")])
    wl_class = ("a light, slow-flying glider (thermal / slope soaring)" if WL < 35 else
                "a medium wing loading (allround)" if WL < 55 else "a high wing loading (fast, needs speed)")
    md += ["## 1 Overview", "", img("assembly.png", "assembly", out), "",
           table(["", "value"], key), "",
           (f"*A flying wing with a V-tail shares the work of pitch stability between its swept wing and the tail: the two fixed "
           f"panels behind the CG hold the nose up, so the airfoils need less reflex. The washout ({sc['washout']:g}°) lets the "
           f"tips carry less lift than an untwisted wing would need, and the elevons trim the rest. " if sc.get("v_tail") else
           f"*A tailless flying wing has to provide pitch stability without a tail: the swept wing places the outer "
           f"panels behind the CG and the washout ({sc['washout']:g}°) lets them carry less lift, so a nose-up "
           f"disturbance raises the lift behind the CG more than ahead of it and pushes the nose back down. The price "
           f"is that the tips fly at a lower lift coefficient than an untwisted wing would need: some induced drag "
           f"and some of the elevon travel go into trim. ") + f"With {WL:.1f} g/dm² the wing loading is that of {wl_class}; "
           f"the aspect ratio {sc['AR']:.1f} is high for a flying wing (induced drag ∝ CL²/(π·AR·e)).*", "",
           "### Exploded views", "", img("exploded.png", "exploded view", out), "",
           *([] if sc.get("free") else [img("exploded_flap.png", "flap section, exploded", out), ""]),
           "### Planform", "", img("planform.png", "planform", out), "",
           f"*The neutral point (NP, X {sc['NP'] + sc.get('np_shift', 0):.0f} mm) is the point about which the pitching moment does not change "
           f"with the angle of attack: the aerodynamic \"pivot\" of the whole aircraft. The CG must lie ahead of it; the "
           f"distance in % of the mean aerodynamic chord ({sc['MAC']:.0f} mm) is the static margin. The elevons sit on "
           f"the outer, swept part of the trailing edge, far behind the CG, so they act both as elevator (together) "
           f"and as ailerons (opposite).*", ""]

    # ================================================================ 2 configuration
    md += ["## 2 Configuration", "",
           table(["quantity", "value"], [
               ("span", f"{sc['span']:.0f} mm"), ("wing area (incl. fuselage)", f"{sc['AREA']/1e4:.2f} dm²"),
               ("aspect ratio", f"{sc['AR']:.2f}"), ("mean aerodynamic chord", f"{sc['MAC']:.1f} mm"),
               ("quarter-chord sweep / washout / dihedral (estimate)", f"{sc['sweep']:g}° / {sc['washout']:g}° / {sc['dihedral']:g}°"),
               ("neutral point X (lifting line)", f"{sc['NP']:.1f} mm"
                + (f" (VLM {vlm_np:.1f} mm)" if vlm_np else "")),
               ("lift slope CL_α", f"{sc['CLA']:.2f} /rad"), ("span efficiency e at CL design", f"{sc['E']:.3f}"),
               ("Reynolds number at the MAC, design point", f"{re_mac/1000:.0f} k"),
               ("motor / prop / battery (assumed)", f"{sc['motor_kv']:g} kV, {sc['prop_d']/25.4:.0f}×{sc['prop_pitch']:g}\", "
                f"{sc['battery_cells']:g}S, {sc['static_thrust']:g} g static thrust") if p["motor"] else
               ("motor", "none (glider); the battery feeds the receiver and the servos"),
               ("printer bed", f"{sc['bed_x']:g} × {sc['bed_y']:g} × {sc['bed_z']:g} mm")]), "",
           f"*The lift slope of {sc['CLA']:.2f} /rad is lower than the 2π of a thin 2D airfoil: a finite wing loses "
           f"lift slope to its own downwash (more at low aspect ratio), and sweep reduces it by about cos Λ. The "
           f"Reynolds number of about {re_mac/1000:.0f} k at the MAC (lower toward the tips) is low: the boundary "
           f"layer stays laminar far back and separates in laminar bubbles, which is why profile drag dominates and "
           f"why the airfoils and the polars (NeuralFoil, n_crit 9) matter so much at this size. Every parameter of "
           f"the design file is listed in the [appendix](#appendix-all-parameters).*", ""]

    # ================================================================ 3 weights
    items = sorted(D["items"], key=lambda i: -i["mass"])
    rows = []
    for it in (i for i in items if i["mass"] > 0):     # no zero-mass rows (glider: motor; no ballast)
        n = COUNTS.get(it["name"], 1)
        rows.append((it["name"], PRINTED.get(it["name"], ""), f"{it['mass']:.1f}", n, f"{it['mass']/n:.1f}",
                     f"{it['mass']/sc['AUW']*100:.1f} %", f"{it['x']:.0f}"))
    rows.append(("battery", "", f"{sc['m_batt']:.1f}", 1, f"{sc['m_batt']:.1f}", f"{sc['m_batt']/sc['AUW']*100:.1f} %",
                 f"{sc['X_BATT']:.0f}"))
    rows.append(("**all-up weight**", "", f"**{sc['AUW']:.1f}**", "", "", "100 %", f"**{sc['CG_BUILT']:.0f}** (CG)"))
    dx_batt = sc["AUW"]/sc["m_batt"]
    md += ["## 3 Weights and balance", "",
           f"Empty {sc['M_EMPTY']:.0f} g + battery {sc['m_batt']:.0f} g = **{sc['AUW']:.0f} g**. Printed parts are "
           "estimated from their vase-mode shells (`rho_wing`, `rho_body`), not the STL volume: the slicer prints only "
           "the perimeter and the rib webs.", "",
           table(["item", "printed parts", "total g", "pieces", "g each", "share", "X (mm)"], rows,
                 ["l", "l", "r", "r", "r", "r", "r"]), "",
           table(["balance", "X (mm)"], [("neutral point", f"{sc['NP'] + sc.get('np_shift', 0):.1f}"),
                                          (f"CG for {sc['target_sm']:g} % static margin", f"{sc['CG_TGT']:.1f}"),
                                          (f"CG as built (battery at X {sc['X_BATT']:.0f})", f"{sc['CG_BUILT']:.1f}"),
                                          ("battery position needed for the target", f"{sc['X_BATT_TGT']:.1f}"),
                                          ("battery bay", f"{sc['BAY0']:.0f} … {sc['BAY1']:.0f}")]), "",
           img("mass.png", "mass breakdown", out), "",
           f"*The static margin is (X_NP − X_CG)/MAC. {'Even with the V-tail a flying wing has a short tail lever' if sc.get('v_tail') else 'A flying wing has no tail lever'}, so its pitch stability rests "
           f"entirely on this margin: 5–15 % is the usual range; below about 5 % the wing becomes very sensitive to "
           f"elevator and gusts, at 0 % it is neutral and behind that it diverges. As built the margin is "
           f"**{sm_b:.1f} %** ({sm_src}" + (f"; {sm_ll:.1f} % on the lifting line's neutral point, which lies "
           f"{sc['np_shift']:.1f} mm ahead of the VLM's" if on_vlm else "") + f"). Moving the battery by 1 mm moves the CG by "
           f"{1/dx_batt:.2f} mm, so 1 mm of CG needs {dx_batt:.1f} mm of battery travel"
           + (f"; the bay is too short for the target, so the CG has to come forward otherwise: about **{nose_w:.0f} g** "
              f"of nose weight (at X {x_nw:.0f}) or less mass in the tail (motor, tail cone, servos)" if bay_short and nose_w >= 1 else
              "; the target position lies just past the bay, but at the bay's end the margin is within 1 % of the target" if bay_out else "")
           + (f". Everything behind the CG (motor {sc['motor_mass']:.0f} g at the tail, elevons, outer wing) is weighted "
              f"by its distance: that is why the pusher layout needs the battery far forward.*" if p["motor"] else
              ". Without a motor at the tail the mass ahead of the CG dominates: the battery and the electronics go as far "
              "aft as the balance needs.*"), ""]

    # ================================================================ 4 performance
    spd = [("stall (first strip at cl_max, elevon neutral; lifting line)", f"{p['v_stall']:.1f}", f"CL {sc['CL_STALL']:.2f}")]
    if envb:
        spd.append(("stall, trimmed (VLM, as built)", f"{envb['v_stall']:.1f}", f"CL {envb['cl_stall']:.2f}"))
    spd += [("minimum sink", f"{p['v_minsink']:.1f}", f"sink {p['minsink']:.2f} m/s"),
            ("best glide", f"{p['v_bestld']:.1f}", f"L/D {p['bestld']:.1f}, sink {p['sink_bestld']:.2f} m/s"),
            ("design point", f"{p['v_cruise']:.1f}", f"CL {cld:g}, L/D {sc['LD_BUILT']:.1f}")]
    if p["motor"]:
        spd += [("top speed, level (assumed motor)", f"{p['vmax']:.1f}", f"pitch speed {p['Vp']:.1f} m/s" + p["vmax_note"]),
                ("best climb (assumed motor)", f"{p['v_climb']:.1f}", f"{p['climb_max']:.1f} m/s")]
    tab = [(f"{v:.1f}", f"{c:.2f}", f"{l:.1f}", f"{s_:.2f}", f"{cl:+.1f}")
           for v, c, l, s_, cl in zip(p["V"][::40], p["CL"][::40], p["LD"][::40], p["sink"][::40], p["climb"][::40])]
    md += ["## 4 Performance", "",
           f"All-up weight {sc['AUW']:.0f} g, trimmed with the battery as built, printed-surface drag factor "
           f"`cd_rough` {sc['cd_rough']:g}. Lifting line with the station polars; VLM values from `vlm.txt`.", "",
           "### Speeds", "", table(["", "V (m/s)", ""], spd, ["l", "r", "l"]), "",
           f"*In a steady glide the sink rate is V/(L/D), and V ∝ 1/√CL. **Best glide** (the flattest path, "
           f"for distance) is where L/D peaks; **minimum sink** (the longest time aloft, for thermals) lies at a "
           f"higher CL and a lower speed, where CL^1.5/CD peaks: {p['v_minsink']:.1f} m/s against "
           f"{p['v_bestld']:.1f} m/s. Stall comes {p['v_minsink'] - p['v_stall']:.1f} m/s below the minimum-sink "
           f"speed, a comfortable but not large margin for circling (the inner wing flies slower). The stall speed "
           f"follows from the CL at which the first wing strip reaches its cl_max (CL {sc['CL_STALL']:.2f}); the "
           f"trimmed VLM value includes the elevon deflection that trim needs at that CL.*", "",
           "### Polars", "", img("polar.png", "polars", out), "",
           f"*Drag breakdown at the design point (CL {cld:g}): induced {cdi:.4f} ({cdi/cd_tot*100:.0f} %), profile "
           f"{cdp:.4f} ({cdp/cd_tot*100:.0f} %), {'V-tail' if sc.get('v_tail') else 'fin'}, tail cone and base {cdb:.4f} ({cdb/cd_tot*100:.0f} %). Induced "
           f"drag grows with CL², profile drag only slowly: the L/D maximum lies where they are of similar size (at "
           f"best glide, CL {clb:.2f}: induced {cdi_b:.4f}, profile {cdp_b:.4f}). Trimming costs little here because "
           f"the bell loading is designed to be self-trimming near the design CL; the trimmed curves differ from the "
           f"untrimmed one mainly through the elevon's effect on the span loading. The elevon trim chart shows the "
           f"deflection needed at each CL: positive (trailing edge down) when the CG is aft of the zero-trim CG, as "
           f"built.*", "",
           img("performance.png", "powered performance" if p["motor"] else "speed polar", out), "",
           (f"*Powered flight: thrust T(V) = `static_thrust` · (1 − V/V_pitch), V_pitch = 0.85 · `motor_kv` · 3.6 V · "
            f"`battery_cells` · `prop_pitch` = {p['Vp']:.1f} m/s. Level top speed is where thrust equals drag; the "
            f"climb rate is the excess power (T − D)·V divided by the weight, highest at a moderate speed where thrust "
            f"is still high but the drag is near its minimum. **The motor data are assumed values.***" if p["motor"] else
            f"*The speed polar of the glider: sink rate over airspeed, trimmed as built. The tangent from the origin "
            f"touches it at best glide (L/D {p['bestld']:.1f}); its highest point is minimum sink.*"), "",
           "#### Speed polar (lifting line, trimmed as built)", "",
           table(["V (m/s)", "CL", "L/D", "sink (m/s)", "climb (m/s)" if p["motor"] else "vertical (m/s)"], tab), "",
           "Full table: [performance.csv](performance.csv)."]
    if envb:
        md += ["", "#### Flight envelope (VLM, as built)", "",
               table(["V (m/s)", "CL", "elevon trim (°)", "L/D", "sink (m/s)"],
                     [(r["V"], r["CL"], f"{r['trim']:+.1f}", r["LD"], r["sink"]) for r in envb["rows"]]), "",
               "*The vortex-lattice method models the real swept, twisted geometry with its elevons (1440 panels) "
               "and adds the same profile drag; it is the better estimate of the trim and the induced drag, the "
               "lifting line the faster one used for design studies.*"]
    md += [""]
    import polars
    md += polars.section(out)

    # ================================================================ 5 spanwise
    stall_where = ("near the root, so the tips and the elevons keep flying and the wing drops its nose instead of a "
                   "wing (benign)" if sc["ETA_STALL"] < 0.45 else
                   "far outboard: a tip stall rolls the wing and takes away the elevon authority (critical)")
    md += ["## 5 Spanwise loading", "", img("spanwise.png", "spanwise", out), "",
           f"*The span loading (cl·c along the span) shows how the lift is shared out. An **elliptic** loading gives "
           f"the least induced drag for a given span (e = 1). This wing follows Prandtl's **bell** loading (1933): the "
           f"washout unloads the tips, the outboard wing even runs in upwash, which gives proverse yaw in turns and "
           f"lets a tailless wing fly without winglets or fins; for the same span its induced drag is 1/e = "
           f"{1/sc['E']:.2f}× that of an elliptic loading (e {sc['E']:.2f}), Prandtl's argument being a longer span "
           f"for the same root bending moment. The section-lift chart is the stall map: the first strip to reach "
           f"cl_max is at η {sc['ETA_STALL']:.2f}, {stall_where}. The root fairing carries more chord, so the "
           f"loading runs smoothly from the fuselage into the wing.*", "",
           img("vlm_loading.png", "VLM loading", out), ""]

    # ================================================================ 6 stability
    clbt = sc["CLB_SW"] + sc["CLB_DH"] + sc["CLB_F"]; cnbt = sc["CNB_W"] + sc["CNB_B"] + sc["CNB_F"]
    ratio = abs(clbt/cnbt) if cnbt else float("inf")
    md += ["## 6 Stability", "",
           table(["pitch", "value"], [("static margin: zero trim / target / as built",
                                       f"{sc['SM_ZERO'] + sm_sh:.1f} / {sc['target_sm']:g} / {sc['SM_BUILT']:.1f} %"
                                       + (f" (VLM as built {vlm_sm:.1f} %)" if vlm_sm is not None else "")),
                                      ("lift slope CL_α", f"{sc['CLA']:.2f} /rad"), ("pitch damping Cm_q", f"{sc['CMQ']:.2f}")]), "",
           f"*Pitch damping Cm_q ({sc['CMQ']:.2f}) resists pitch rate: a {'flying wing with a V-tail has more of it than without, but still little (a short' if sc.get('v_tail') else 'tailless wing has little of it (no'} tail "
           f"arm), which makes its short-period mode quick and its response to elevator crisp. The zero-trim static "
           f"margin ({sc['SM_ZERO'] + sm_sh:.1f} %) is where the CG would sit for zero elevon deflection at the design CL.*", "",
           img("stability.png", "stability", out), "",
           f"*Lateral-directional: **Cl_β** (rolling moment from sideslip, negative = stable, the \"dihedral effect\") "
           f"is {clbt:+.4f} /rad, almost all from the {sc['sweep']:g}° sweep: in a sideslip the forward-moving wing "
           f"sees more lift. **Cn_β** (yawing moment, positive = weathercock stable) is only {cnbt:+.4f}: the wing's "
           f"sweep {sc['CNB_W']:+.4f}, the fuselage destabilises ({sc['CNB_B']:+.4f}), the {'V-tail' if sc.get('v_tail') else 'fin'} adds {sc['CNB_F']:+.4f}. "
           f"Directional stability is the weak axis of every flying wing. A large |Cl_β/Cn_β| ({ratio:.0f}) means "
           f"the wing rolls strongly in response to a small sideslip: the classic origin of Dutch roll (wing rocking). "
           f"**Cn_δa** ({sc['CNDA']:+.4f}) is the yaw from aileron: positive is proverse. In a steady roll the "
           f"rolling-rate term dominates: net yaw {sc['CN_ROLL']:+.4f} "
           f"({'proverse' if sc['CN_ROLL'] > 0 else 'adverse: the nose swings out of the turn first'}). The **spiral** "
           f"criterion Cl_β·Cn_r − Cn_β·Cl_r ({sc['SPIRAL']*1e6:+.0f}·10⁻⁶) is "
           f"{'positive: the wing levels itself' if sc['SPIRAL'] > 0 else 'negative or zero: the bank slowly tightens unless corrected, normal and harmless if slow'}.*", ""]
    if vlm.get("compare"):
        md += ["#### Lifting line vs. vortex lattice", "", "```", vlm["compare"], "```", "",
               "*The two methods bracket the truth: the lifting line treats every strip as an independent 2D "
               "airfoil on a straight lifting line, the VLM resolves the sweep and the chordwise loading. Their NP "
               "differs by a few mm; use the VLM for CG and trim decisions.*", ""]

    # ================================================================ 7 modes
    md += ["## 7 Dynamic modes", ""]
    if modes:
        lim = {"short period": "ζ 0.35 … 1.3", "phugoid": "ζ > 0.04", "Dutch roll": "ζ > 0.08, ωn > 0.4 rad/s",
               "roll": "time constant < 1.4 s", "spiral": "time to double > 12 s"}
        rows = []
        for blk in modes:
            for mo in blk["modes"]:
                rows.append((blk["label"], mo["name"], mo["text"], lim.get(mo["name"], ""), verdict(mo)))
        md += [table(["condition", "mode", "eigenvalue", "guide (MIL-F-8785C L1)", ""], rows, ["l", "l", "l", "l", "l"]), "",
               "*The eigenvalues of the linearised equations of motion: negative real part = the motion decays. "
               "**Short period**: the quick pitch oscillation after a gust or elevator input, its damping makes the "
               "pitch response crisp or bouncy. **Phugoid**: the slow exchange of speed and height (period ≈ 0.44·V s); "
               "lightly damped in all clean gliders and easy to correct. **Dutch roll**: the coupled yaw-roll rocking; "
               "with little directional stability a flying wing tends to it, the damping ζ decides whether it dies out "
               "in a few swings. **Roll**: how fast a roll rate builds up (the roll subsidence). **Spiral**: whether a "
               "banked wing levels out or slowly tightens; a slow divergence (time to double above ~12 s) is normal "
               "and easy to correct, a fast one makes the wing tiring to fly. The guide values are for full-size "
               "aircraft and only indicative for models. Full output: [vlm.txt](vlm.txt).*", ""]
    else:
        md += ["(VLM output not available)", ""]
    for f, lab, mk in (("robustness.md", "Robustness", "robustness"), ("loaded.md", "Loaded shape and body-freedom flutter", "loaded"),
                       ("sweep_corr.md", "Sweep load correction", "sweep-corr")):
        t = read(os.path.join(out, f))
        if t:
            vd = t.split("## Verdict", 1)[1].strip().split("\n\n")[0].splitlines() if "## Verdict" in t else \
                [l for l in t.splitlines() if l.startswith("Nominal:") or l.startswith("Neutral point at")]
            md += [f"**{lab}**: [{f}]({f}) (`make {mk}`)", ""] + vd + [""]
    avl = read(os.path.join(out, "avl.md"))
    if avl:
        vd = avl.split("## Verdict", 1)[-1].strip().split("\n\n")[0].splitlines()
        md += ["**AVL cross-check** (lateral derivatives and modes from AVL, the tip-stall margin from the VLM strips; "
               "[avl.md](avl.md), `make avl`):", ""] + vd + [""]
    xf = read(os.path.join(out, "xfoil.md"))
    if xf and "## Verdict" in xf:
        vd = [l for l in xf.split("## Verdict", 1)[1].strip().split("\n\n")[0].splitlines() if not l.startswith("- The polar")]
        md += ["**XFOIL cross-check** (NeuralFoil against XFOIL 6.99 on the design's own sections at its flight Re; "
               "[xfoil.md](xfoil.md), `make xfoil`):", ""] + vd + [""]
    cf = read(os.path.join(out, "cfd.md"))
    if cf and "## Verdict" in cf:
        md += ["**CFD polars** (the whole aircraft in a Navier-Stokes solver, OpenFOAM; [cfd.md](cfd.md), `make cfd`):", "",
               img("cfd.png", "CFD polars", out), ""] + cf.split("## Verdict", 1)[1].strip().split("\n\n")[0].splitlines() + [""]

    # ================================================================ 8 parts
    md += ["## 8 Parts and checks", "",
           f"STLs in `{a.stl}/` (print orientation; `make stl DESIGN={a.design}`). Geometry: "
           f"**{'OK' if g_ok else 'FAILED'}**; vase mode: **{'OK' if v_ok else 'FAILED'}**.", "",
           img("checks.png", "checks", out), "",
           "*Geometry: every part must be a closed, consistently oriented mesh lying on the bed and fit the build "
           "volume. Vase mode prints each layer as one continuous perimeter line, so every layer of a vase part must "
           "be a single island after shrinking it by half a line width (the slicer's perimeter position): two islands "
           "would need a travel move, which spiral mode cannot do. The internal rib webs exist only as 0.05 mm slits "
           "cut into the solid; the slicer turns each slit into a double wall.*", ""]
    # bill of materials: the BOM echo lines of the OpenSCAD report (lib/bom.scad)
    bom = [l.split("|")[1:] for l in (read(os.path.join(a.stl, "report.txt")) or "").splitlines() if l.startswith("BOM|")]
    if bom:
        md += ["### Bill of materials (bought parts, one aircraft)", "",
               table(["item", "qty", "specification", "where / use"], [tuple(r[:4]) for r in bom], ["l", "r", "l", "l"]), "",
               "*The printed parts are the STLs above (each part marked left / right twice). Cut lengths are rounded up; "
               "trim the rods to fit at assembly.*", ""]
    if os.path.exists(os.path.join(out, "build.md")):
        md += ["Step-by-step build instructions (printed and bought parts, slicer settings, assembly, balance, controls): "
               "**[build.md](build.md)** (`make build-guide`).", ""]
    if os.path.exists(os.path.join(out, "vase_failures.png")):
        md += ["#### Failing vase-mode layers", "", img("vase_failures.png", "vase failures", out), ""]
    for t, f in (("geometry check", "geometry_check.txt"), ("vase-mode check", "vase_check.txt")):
        txt = read(os.path.join(out, f))
        md += [f"<details><summary>Full {t} output</summary>", "", "```", txt.rstrip() if txt else "(not run)", "```",
               "", "</details>", ""]

    # ================================================================ appendix
    own = parse_scad(a.design)
    bases = base_chain(a.design)
    # ================================================================ 9 structure (tools/fem_wing.py)
    fj = os.path.join(out, "fem.json")
    md += ["## 9 Structure", ""]
    if os.path.exists(fj):
        F = json.load(open(fj))
        b = F.get("best")
        md += [f"Finite-element analysis of the wing (spars, shell, joints), the elevon on its hinges, impacts on the leading edge, the tips and "
               f"the nose, and the load limits: **[fem.md](fem.md)** (`make fem`).", "",
               table(["", "value"], [
                   ("structural limit load factors", f"+{F['n_pos']:.1f} / −{F['n_neg']:.1f} g (governing: {F['gov_pos']} / {F['gov_neg']})"),
                   ("skin starts to wrinkle", f"+{F['wrinkle'][0]:.1f} / −{F['wrinkle'][1]:.1f} g"),
                   ("tip-first landing taken elastically", f"{F['tip_strike']:.1f} m/s"),
                   ("leading edge (mid span) dents at", f"{F['le_F'][0]:.0f} N head-on, {F['le_F'][1]:.0f} N from 45° below (per rib pitch)"),
                   ("nose wall fails at (head-on)", f"{F['nose_F']:.0f} N"),
                   ("nose-down knock (30°) fails at", f"{F['nose_F30']:.0f} N ({F['nose_mode30']})" if "nose_F30" in F else "–"),
                   ("hinges", f"flex web {F['hinge_web']:.1f} MPa, sag {F['hinge_sag']:.2f} mm, elevon twist {F['elevon_twist']:.1f}°"),
                   ("lightest spar layout that passes", f"main {b['main']} to s {b['me']:.0f}, rear {b['rear']} to s {b['re']:.0f} ({b['mass']:.1f} g)" if b else "none")]
                   + ([("spar joiner (3 parts) and centre fuselage (ultimate)", ", ".join(f"{t} {F['joiner'][k]:.2f}" for k, t in (
                        ("sleeve", "sleeves"), ("rib", "ribs"), ("butt", "centre butt"), ("base", "joiner_base"), ("feet", "halves on the base (glue)"),
                        ("floor", "base on the floor (glue)"), ("glue", "sleeve ends (glue)"), ("bear", "rod bearing"), ("wall", "side wall"),
                        ("fus", "fuselage box")) if k in F["joiner"]) + f" of strength; root rotation {F['joiner']['root_rot_n1']:.2f}° at n = 1")]
                      if F.get("joiner") else [])), ""]
    else:
        md += ["(not analysed: `make fem`)", ""]

    # ================================================================ 10 aeroelastics (tools/aeroelastic.py)
    aj = os.path.join(out, "aeroelastic.json")
    md += ["## 10 Aeroelastics and hinges", ""]
    if os.path.exists(aj):
        X = json.load(open(aj))
        fv = lambda f: f"{f[0]:.0f} m/s ({f[1]:.1f} Hz, {f[2]})" if f else "none in the sweep"
        rows = [("flutter, symmetric (incl. body freedom)", fv(X["flutter_sym"])),
                ("flutter, antisymmetric", fv(X["flutter_anti"])),
                ("required (margin × V_D)", f"{X['margin']*X['vd']:.0f} m/s"),
                ("divergence (root clamped)", f"{X['v_div']:.0f} m/s" if X.get("v_div") and X["v_div"] < 10*X["vd"] else "none below 10 × V_D"),
                ("elevon roll effectiveness at V_D", f"{X['roll_eff_vd']:.2f}" + (f" (reversal at {X['v_rev']:.0f} m/s)" if X.get("v_rev") else ""))]
        for t, f in (X.get("sensitivity") or {}).items():
            rows.append((f"flutter with {t}", " / ".join(fv(x) for x in f)))
        md += [f"Flutter (p-k: the FEM wing reduced to its stiffness, elevons on their hinges and drive, rigid-body pitch / plunge / roll, "
               f"Theodorsen strips on the VLM lift slopes), divergence, elevon effectiveness and the hinge stations from the FEM beam on the "
               f"VLM elevon loads: **[aeroelastic.md](aeroelastic.md)** (`make aeroelastic`).", "",
               table(["", "value"], rows), ""]
        md += hinge_section(X)
    else:
        md += ["(not analysed: `make aeroelastic`)", ""]
    md += rod_section(os.path.join(out, "spars.json"))

    # ================================================================ 11 propulsion (tools/propulsion.py)
    pj = os.path.join(out, "propulsion.json")
    md += ["## 11 Propulsion", ""]
    if not p["motor"]:
        md += ["Glider: no motor.", ""]
    elif os.path.exists(pj):
        X = json.load(open(pj)); o, b = X["own"], X.get("best")
        f = lambda r: (f"{r['motor']}, {r['prop']}\" {r['cells']}S {r['cap']:.0f}: {r['T0']/G0*1000:.0f} g static (T/W {r['tw']:.2f}), "
                       f"climb {r['climb']:.1f} m/s, top {r['vtop']:.0f} m/s, {r['endurance']:.0f} min loiter, AUW {r['auw']:.0f} g")
        md += [f"Motor, propeller and battery from a BEMT propeller model, the motor's constants and the trimmed polar at the resulting mass "
               f"and CG ({X['n']} combinations, {X['n_ok']} meet the requirements): **[propulsion.md](propulsion.md)** (`make propulsion`).", "",
               table(["", "setup"], [("design's own", f(o) + ("" if o["ok"] else f" — **{'; '.join(o['fails'])}**")),
                                     ("best endurance (meets all)", f(b) if b else "none")]), ""]
    else:
        md += ["(not analysed: `make propulsion`)", ""]

    # ================================================================ 12 flight checks (tools/flight_checks.py)
    fj = os.path.join(out, "flight.json")
    md += ["## 12 Flight checks", ""]
    if os.path.exists(fj):
        X = json.load(open(fj)); t = X["trim_vd"]; cg = X["cg"]; st = X["stall"]
        rows = [(f"trim on the flexible wing at V_D {X['vd']:g} m/s", f"elevon {t['d_r']:+.1f}° → {t['d_f']:+.1f}°, static margin {t['sm_r']:.1f} → "
                 f"{t['sm_f']:.1f} % (NP {t['np_shift']:+.1f} mm), tip twist {t['tip_tw']:+.2f}°"),
                ("root bending at the limit load, flexible / rigid", f"× {X['rbm_ratio']:.3f}")]
        for s_ in X["servo"]:
            rows.append((f"{'elevon' if s_['surf'] == 'el' else 'flaperon'} servo torque needed", f"{s_['need']:.3f} N m (the assumed {X['servo_torque']:g} N m "
                         f"servo reaches {s_['d_stall']:.0f}° at V_D)"))
        rows += [("CG envelope", f"X {cg['fwd']:.0f} … {cg['aft']:.0f} mm (aft limit: {cg['gov']}); target {cg['tgt']:.0f}, as built {cg['built']:.0f}"),
                 ("stall onset (trimmed)", f"η {st['eta']:.2f} at CL {st['CL']:.2f}, outer wing at {st['tip']*100:.0f} % of its cl_max; 45° turn: η {st['eta45']:.2f}"),
                 ("aileron differential against adverse yaw", ", ".join(f"{d*100:.0f} %" for d in X["differential"] if d is not None) or
                  ("none needed" if min(X["cn_roll"]) >= 0 else "does not cancel it"))]
        if X.get("circling"):
            b = min(X["circling"], key=lambda c: c["min_sink"])
            rows.append(("circling", f"min sink {b['min_sink']:.2f} m/s at {b['bank']}° bank, radius {b['radius']:.0f} m"))
        if X.get("tumble"):
            rb = [r for r in X["tumble"] if r["name"] == "as built"][0]
            rows.append(("tumbling (as built)", (f"tumbles from a {rb['thr']:.0f}°/s pitch-up at the stall" if rb["thr"] is not None else
                                                 "no sustained tumble from a pitch-up at the stall up to 1500°/s")
                         + f"; tail slide {'tumbles' if rb['slide'] else 'recovers'}"))
        if X.get("gust"):
            g = max(X["gust"]["rows"], key=lambda r: r["V"])
            rows.append((f"{X['gust']['U']:g} m/s gust at {g['V']:g} m/s (dynamic)", f"n {1 + g['dn_f']:.1f} at the fuselage (flexible), "
                         f"{1 + g['dn_r']:.1f} rigid, {1 + g['pratt']:.1f} static; root bending as in a {g['n_rbm']:.1f} g pull"))
        md += ["Trim, static margin and loads on the flexible wing, servo torque, the CG envelope, stall progression, adverse yaw"
               + (", the circling polar" if X.get("circling") else "") + ", tumbling, the dynamic gust response: **[flight.md](flight.md)** (`make flight`).", "",
               table(["", "value"], rows), ""]
    else:
        md += ["(not analysed: `make flight`)", ""]

    # ================================================================ 13 service loads (tools/service_loads.py)
    sj = os.path.join(out, "service.json")
    md += ["## 13 Service loads", ""]
    if os.path.exists(sj):
        X = json.load(open(sj))
        fv = lambda v: "none in the sweep" if v is None else f"{v:.0f} m/s"
        rows = []
        if X.get("f_motor"):
            rows.append(("resonance with the prop near cruise / loiter rpm", "; ".join(f"{h['mode']} {h['f']:.0f} Hz at {h['rpm']:.0f} rpm ({h['order']}×)"
                                                                                       for h in X["dwell"][:3]) or "none"))
            rows += [("motor on the tail cone", f"{X['f_motor']:.0f} Hz; cone at {max(t['u'] for t in X['mount'])*100:.0f} % of its strength")]
        rows += [("belly landing", f"sink up to {X['belly']['v_sink']:.1f} m/s ({X['belly']['n_ult']:.0f} g ultimate, {X['belly']['gov']})"),
                 ("hand launch", f"{X['launch']['n_ult']:.0f} g forward ultimate ({X['launch']['gov']})")]
        for h in X["heat"][1:]:
            rows.append((f"at {h['T']} °C", f"flutter {fv(h['sym'])} / {fv(h['anti'])}"
                         + (f", load factors +{h['n_pos']:.1f} / −{h['n_neg']:.1f} g" if h.get("n_pos") else "")))
        md += ["Vibration (Campbell diagram), belly landing, hand launch, the motor mount and heat: **[service.md](service.md)** (`make service`).", "",
               table(["", "value"], rows), ""]
    else:
        md += ["(not analysed: `make service`)", ""]
    hj = os.path.join(out, "holes.json")
    if os.path.exists(hj):
        X = json.load(open(hj)); c, r = X["as_built"], X.get("recommended")
        md += [f"Lightening holes (**[holes.md](holes.md)**, `make holes`): as built hole_len {c['hl']}, hole_height {c['hh']}, "
               f"hole_shrink {c['shr']}: {c['n']} per side, {c['mass']:.1f} g saved"
               + (f"; the lightest with margin: hole_len {r['hl']}, hole_height {r['hh']}, hole_shrink {r['shr']} ({r['mass']:.1f} g)"
                  if r and (r['hl'], r['hh'], r['shr']) != (c['hl'], c['hh'], c['shr']) else " (the lightest with margin)" if r else "")
               + ".", ""]

    # ================================================================ 14 flight controller (tools/fc_params.py)
    cj = os.path.join(out, "fc.json")
    md += ["## 14 Flight controller", ""]
    if os.path.exists(cj):
        X = json.load(open(cj))
        rows = [("speeds", f"stall {X['vs']:.1f}, minimum {X['v_min']:.1f}, cruise {X['v_cruise']:.1f}, maximum {X['v_max']:.1f} m/s"),
                ("level pitch at cruise / elevon reflex", f"{X['trim_pitch']:+.1f}° / {X['reflex']:+.1f}° (+ TE down)"),
                ("limits", f"bank {X['bank']:.0f}°, roll rate {X['roll_rate']:.0f}°/s, pitch rate {X['pitch_rate']:.0f}°/s, loiter radius {X['loiter']:.0f} m")]
        if X.get("v_gust"):
            rows.append(("turbulence", f"keep below {X['v_gust']:.0f} m/s in rough air (dynamic gust)"))
        md += ["Parameters for INAV, ArduPilot Plane and PX4 from the VLM and the other analyses: **[fc.md](fc.md)** (values, sources, setup) "
               "with the files [fc_inav.txt](fc_inav.txt), [fc_ardupilot.param](fc_ardupilot.param) and [fc_px4.txt](fc_px4.txt) (`make fc`).", "",
               table(["", "value"], rows), ""]
    else:
        md += ["(not generated: `make fc`)", ""]

    md += ["## Appendix: all parameters", ""]
    if bases:
        md += [f"#### Set by `{os.path.basename(a.design)}` (override the base design)", "",
               table(["parameter", "value", "comment"],
                     [(f"`{n}`", f"`{v if len(v) < 90 else v[:87] + '…'}`", c.replace("|", "\\|")) for s_, n, v, c in own], ["l", "l", "l"]), ""]
        names = {n for _, n, _, _ in own}
        for b in bases:
            pb = parse_scad(b)
            md += [f"#### Base design `{os.path.relpath(b)}`", ""] + config_sections(pb, names)
            names |= {n for _, n, _, _ in pb}
    else:
        md += config_sections(own, set())
    open(os.path.join(out, "README.md"), "w").write(free_text("\n".join(md), sc))
    print(f"report -> {out}/README.md")


def parse_modes(txt):
    out = []
    for blk in re.findall(r"^(dynamic modes.*?(?:\n  .*)+)", txt, re.M):
        lines = blk.splitlines()
        h = re.match(r"dynamic modes, (.+?), CL ([\d.]+) \(([\d.]+) m/s\)", lines[0])
        label = f"{h.group(1)}, CL {h.group(2)} ({h.group(3)} m/s)" if h else lines[0]
        ms = []
        for l in lines[1:]:
            m = re.match(r"\s+(phugoid|short period|Dutch roll|roll|spiral)\s+([+-][\d.]+)\s*(.*)$", l)
            if not m:
                continue
            rest = m.group(3)
            z = re.search(r"zeta ([+-][\d.]+)", rest); wn = re.search(r"wn\s+([\d.]+)", rest)
            per = re.search(r"period\s+([\d.]+)", rest); td = re.search(r"time to (double|half)\s+([\d.]+)", rest)
            th = re.search(r"t_(half|double)\s+([\d.]+)", rest)
            lam = float(m.group(2))
            txt_ = (f"ζ {float(z.group(1)):+.3f}, ωn {float(wn.group(1)):.2f} rad/s, period {float(per.group(1)):.1f} s"
                    if z else f"time constant τ = −1/λ = {1/abs(lam):.3f} s" if m.group(1) == "roll"
                    else f"time to {td.group(1)} {float(td.group(2)):.1f} s" if td else rest.strip())
            ms.append(dict(name=m.group(1), re=float(m.group(2)), zeta=float(z.group(1)) if z else None,
                           wn=float(wn.group(1)) if wn else None,
                           t=float(td.group(2)) if td else None, td=td.group(1) if td else None, text=txt_))
        out.append(dict(label=label, modes=ms))
    return out


def verdict(mo):
    n, z = mo["name"], mo["zeta"]
    if n == "short period" and z is not None:
        return "✓" if 0.35 <= z <= 1.3 else "✗"
    if n == "phugoid" and z is not None:
        return "✓" if z > 0.04 else ("≈ (lightly damped)" if z > 0 else "✗ (slowly divergent)")
    if n == "Dutch roll" and z is not None:
        return "✓" if z > 0.08 and mo["wn"] > 0.4 else "✗"
    if n == "roll" and mo["t"] is not None:
        return "✓" if mo["re"] < 0 and 1/abs(mo["re"]) < 1.4 else "✗"
    if n == "spiral" and mo["t"] is not None:
        return "✓ (stable)" if mo["td"] == "half" else ("✓" if mo["t"] > 12 else "✗ (fast)")
    return ""


def config_sections(params, overridden):
    md, cur, rows = [], None, []

    def flush():
        if rows:
            md.extend([f"### {cur or 'General'}", "", table(["parameter", "value", "comment"], rows, ["l", "l", "l"]), ""])
    for s, n, v, c in params:
        if s != cur:
            flush(); cur, rows = s, []
        v = v if len(v) < 90 else v[:87] + "…"
        rows.append((f"`{n}`" + (" *(overridden)*" if n in overridden else ""), f"`{v}`", c.replace("|", "\\|")))
    flush()
    return md


if __name__ == "__main__":
    main()
