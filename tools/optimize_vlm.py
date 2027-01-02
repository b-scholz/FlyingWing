#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Wing optimiser on the vortex-lattice analysis: airfoil per station, sweep, washout, its spanwise
shape and dihedral, judged by tools/vlm_wing.py instead of the lifting line.

Why: the lifting line of lib/estimate.scad and the VLM disagree on the neutral point and on the elevon
trim (the VLM has the real elevon polars and the camber-line moments); a lifting-line optimum can be
worse in the VLM (e.g. a reflexed airfoil with less washout that needs much more up-elevon).

The search starts from the design itself (its airfoils - designed ones with their generator parameters -, sweep, load or
twist law, stations) unless --start; the evaluation is tools/vlm_eval.py (AeroSandbox VLM + the NeuralFoil polars).
Load designs (load_shape in the design or in a --start from tools/optimize_wing.py): the load's A_n/A1 ("load", --vars
load) are the variables instead of washout and shape; A3/A1 stays within --load-bounds (default -1/3 .. 0: between
the bell and the elliptic load, the search picks the compromise).
Airfoils: designed per station by default (variable "afgen", tools/airfoil_gen.py: thickness, camber, its position,
reflex - with the reflex rule of tools/optimize_wing.py; --turbulators adds a turbulator position per station);
--library-airfoils: library airfoils from --airfoils (variable "af").
Objective (multi-point, --cl-points / --cl-weights, default CL 0.25, cl_design, 0.6 weighted 1, 2, 1): the weighted mean
trimmed L/D (--objective sink: the weighted mean sink rate; endurance / range: the powered endurance in minutes or range
in km on the design's own motor, prop and battery - tools/propulsion.py own_setup, the battery current for each point's
trimmed drag at its speed) with the CG at --sm % static margin on the VLM neutral
point; each point trimmed by the outboard elevons, designs with flaperons (inboard camber flaps) with the best flap
setting per point (--flaps). --cl-points best: the old single point (the best trimmed L/D over CL 0.36 .. 0.6).
Constraints (all from the VLM unless noted):
  * |elevon trim| <= --trim-max (4 deg) at cl_design, <= --trim-max-off (10 deg) at the other points, no strip stalled
  * --tip-margin M: the outer panel (eta >= 0.7) at most at 1 - M of its cl_max when the first strip stalls, which must
    be inboard (tools/avl_check.py)
  * stall: first strip at CL >= 0.85, inboard (eta <= 0.5)
  * adverse yaw per unit steady roll rate (yaw in a steady roll / (pb/2V per rad)) no worse than the
    start design's by more than --yaw-tol (relative)
  * Dutch roll: damping zeta >= --dr-zeta (0.08) and zeta*wn >= --dr-zwn (0.15 rad/s), MIL-F-8785C level 1, judged on
    our lateral lattice (--dr-model py, the default; tools/vlm_lat.py, AVL's model in Python: within 1 % of AVL on every
    design, docs/lateral-vlm-validation.md), AVL itself (--dr-model avl) or the AeroSandbox VLM (--dr-model vlm: about
    half the sideslip derivatives, too damped); --dr-zeta 0 --dr-zwn 0: only damped. A start that misses them is held to
    no worse than itself; --dr-walk walks it towards them instead (the violation ranking, giving up L/D for damping).
    The lever is the fin (wing1000_fin_motor_bodyservo, AVL / lattice: fin x1 / 1.5 / 2 / 2.5 / 3 -> zeta 0.052 / 0.061 / 0.072 / 0.085 / 0.100 for
    -0 / 0.8 / 1.6 / 2.4 / 3.3 % L/D); sweep (8 .. 22 deg) and the load hardly move it
  * spiral not divergent faster than the start design (glide)
  * robustness (--robust "ncrit=5,12;cg=3"): each case trims the design point; the objective is then the mean of the
    nominal and every case (--robust-mode mean) or the worst of them (worst): a wing that holds its performance in
    turbulent or calm air and with a CG error, rather than the best nominal one
  * structure (lifting-line run, tools/optimize_wing.py): spar ends, servo installation, hinge slots
Winglets (designs with winglet = true; tools/vlm_wing.py models them as lifting surfaces): their toe (winglet_toe, + nose
outboard) and cant (winglet_cant, outward from vertical) are variables too (--winglet-toe, --winglet-cant candidates; empty =
fixed): they trade induced drag against the yaw stability, both judged by the VLM.
Fin / winglet size (designs with fin = true / winglet = true): the fin scaled as a whole (fin_h and fin_chord by one
factor, --fin-scale candidates; the LE sweep then still keeps its TE straight) and the winglet height (winglet_h by a
factor, --winglet-h-scale): the side area aft that damps the Dutch roll, against its friction drag (the VLM's strip drag
of the winglets, the estimate's fin drag) and mass; the report's print / fit checks count as structure.
Search: coordinate descent like tools/optimize_wing.py, the candidates of one variable in parallel.
Each candidate is a temporary design designs/_opt_<hash>.scad (the Makefile ignores designs/_*), removed
afterwards.

usage: tools/optimize_vlm.py --design designs/wing1000_fin_motor_bodyservo.scad --stations 0,0.5,1 [--sm 10] [--jobs 10]
       [--rounds 3] [--airfoils MH60,...] [--hinge-min 1] [--start start.json] [--yaw-tol 0.05]
       [--chord-stations ...] [--sweep-stations ...] [--twist-stations ...] [--chord-k ...] [--sweep-dx ...] [--twist-dt ...]
Planform stations as in tools/optimize_wing.py (a --start from it carries them over); their checks (planform slope,
spars inside the section along the span, report print / fit checks) count as structure.
"""
import argparse, hashlib, json, os, re, subprocess, sys, concurrent.futures as cf
from fwrun import run          # subprocess.run that reports failed commands

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import optimize_wing as ow                                   # lifting-line eval (structure constraints)

PY = sys.executable
A = None


def design_text(d):
    want = None if A.vars == "all" else set(A.vars.split(","))
    on = lambda g: want is None or g in want                 # (a variable not varied keeps the design's own value)
    out = f"include <{os.path.basename(A.design)}>\n"
    if on("af"):
        files = {ow.af_name(x): ow.af_files(x) for x in d["af"]}           # (library or designed airfoils)
        out += "".join(f"include <{fs}>\ninclude <{fp}>\n" for fs, fp in files.values())
        afs = ",\n  ".join(f"[{u:.6f}, airfoil_{n}_slice(), airfoil_{n}_polar(), airfoil_{n}_polar()[1]]" for u, n in zip(ow.U, map(ow.af_name, d["af"])))
        out += f"airfoils = [\n  {afs}];\n"
    if on("sweep"): out += f"sweep = {d['sweep']};\n"
    if on("washout"): out += f"washout = {d['washout']};\n"
    if on("shape"): out += f"prandtl_twist_k = [{d['k1']}, {d['k2']}, {1 - d['k1'] - d['k2']:.4f}];\n"
    if on("load") and d.get("ls"): out += ow.load_line(d) + "\n"
    if on("dih"): out += f"dihedral = {d['dih']};\n"
    return out + ow.station_tables(d)


def num(t, pat, i=0):
    m = re.search(pat, t)
    return float(m.groups()[i]) if m else None


def vlm(d):
    """the candidate on tools/vlm_eval.py (multi-point, camber flaps, modes, stall; one process per candidate)"""
    txt = design_text(d)
    tag = hashlib.md5(txt.encode()).hexdigest()[:10]
    path = os.path.join(ROOT, "designs", f"_opt_{tag}.scad")
    open(path, "w").write(txt)
    cmd = [PY, os.path.join(ROOT, "tools", "vlm_eval.py"), os.path.relpath(path, ROOT), "--json",
           "--cls", A.cl_points, "--weights", A.cl_weights, "--flaps", A.flaps, "--trim-max", str(A.trim_max),
           "--trim-max-off", str(A.trim_max_off), "--objective", A.objective, "--nc", str(A.nc), "--ns", str(A.ns)]
    if A.sm is not None: cmd += ["--sm", str(A.sm)]
    if A.tip_margin is not None: cmd.append("--tip")
    if A.dr_model in ("avl", "py"): cmd.append("--" + ("avl" if A.dr_model == "avl" else "lat"))
    if A.robust: cmd += ["--robust", A.robust, "--robust-mode", A.robust_mode]
    if A.power: cmd += ["--power", A.power]
    try:
        r = run(cmd, capture_output=True, text=True, cwd=ROOT)
    finally:
        os.remove(path)
    m = re.search(r"^VLMEVAL (.*)$", r.stdout, re.M)
    if not m:
        return None
    v = json.loads(m.group(1))
    v["ld"] = v["obj"]                                           # (what the search maximises)
    return v


WING_VARS = {"af", "afgen", "washout", "shape", "load", "sweep", "dih", "stations", "tip"}
REPORT_FAIL = re.compile(r"TOO [A-Z]+|DOES NOT FIT|TOUCHES|OVERLAPS|UNSTABLE|\bFAIL")


def report_fails(d):
    """the design report's failed checks of the candidate (JS engine): the structure / fit check when only the winglets vary"""
    txt = design_text(d)
    path = os.path.join(ROOT, "designs", f"_opt_{hashlib.md5(txt.encode()).hexdigest()[:10]}_r.scad")
    open(path, "w").write(txt)
    try:
        r = run(["node", os.path.join(ROOT, "web", "cli.mjs"), path, "-D", 'part="none"'], capture_output=True, text=True, cwd=ROOT)
    finally:
        os.remove(path)
    if r.returncode:
        return None
    return [l for l in r.stdout.splitlines() if REPORT_FAIL.search(l)]


def evaluate(d):
    r = vlm(d)
    if r is None:
        return None
    r["reflex"] = ow.reflex_viol(d) if (A.vars == "all" or "af" in A.vars.split(",")) and not A.library_airfoils else 0.0
    if A.vars != "all" and not (set(A.vars.split(",")) & WING_VARS):
        f = report_fails(d)
        r["struct"] = None if f is None else A.base_fails - len(f)     # no failure the design does not have already
        return r
    s = ow.evaluate({k: d[k] for k in ("af", "sweep", "washout", "k1", "k2", "ls", "chord", "dsw", "dtw", "extra") if k in d})
    r["struct"] = None if s is None else min(s["main"], s["rear"], s["servo"], s["hinge"], s["sparclr"], 1 - s["slope"],
                                             -len(s["fails"]))
    return r


class Limits:
    """the feasibility limits of a search, fixed from the start design's evaluation (base):
    * trim (|elevon| <= trim_max at cl_design, every point within its limit), stall (first strip at CL >= 0.85, eta <= 0.5),
      tip stall (tip_margin, if given), the reflex rule, robustness (each case trims)
    * yaw per unit roll rate no worse than the start's by more than yaw_tol (relative)
    * Dutch roll zeta >= dr_zeta and zeta*wn >= dr_zwn on the dr_model's derivatives (py / avl / vlm: the evaluation's
      dr_zeta_py / _avl / plain keys); a start below them is held to no worse unless dr_walk
    * spiral no faster divergent than the start's (or neutral), structure >= 0 or no worse than the start's
    * the battery within reach of the CG: at most NOSE_MAX ahead of its bay (web/src/wizard.js lengthens the nose, tools/pipeline.py)
      and not behind it (no nose helps there), or no worse than the start's
    violation() scales how far a candidate misses them, so infeasible candidates rank and an infeasible start walks
    towards feasibility; score() is the objective of a feasible candidate, -1 - violation otherwise."""
    KEYS = {"avl": "_avl", "py": "_py"}
    NOSE_MAX = 150.0                                     # mm

    def __init__(self, base, trim_max=4.0, tip_margin=None, yaw_tol=0.05, dr_zeta=0.08, dr_zwn=0.15, dr_walk=False,
                 dr_model="py"):
        self.trim_max, self.tip_margin, self.dr_model = trim_max, tip_margin, dr_model
        self.yaw_lim = base["yaw_roll"]*(1 + yaw_tol)
        self.s_lim = min(0.0, base["struct"]) if base.get("struct") is not None else 0.0
        self.spiral_lim = max(0.0, base["spiral"])
        b0 = base.get("batt_miss", 0.0)
        self.batt_lim = (min(-0.5, b0 - 0.5), max(self.NOSE_MAX, b0))
        z0, zw0 = self.dr_vals(base)
        self.dz_lim = dr_zeta if dr_walk else min(dr_zeta, z0)
        self.dzw_lim = dr_zwn if dr_walk else min(dr_zwn, zw0)
        self.dr_held = (self.dz_lim, self.dzw_lim) != (dr_zeta, dr_zwn)

    def dr_vals(self, r):
        k = self.KEYS.get(self.dr_model, "")
        return r.get("dr_zeta" + k, r["dr_zeta"]), r.get("dr_zwn" + k, r["dr_zwn"])

    def dr_ok(self, r):
        z, zw = self.dr_vals(r)
        return z > 0 and z >= self.dz_lim - 1e-9 and zw >= self.dzw_lim - 1e-9

    def checks(self, r):
        tm = self.tip_margin
        return [("trim", r["points_ok"] and abs(r["trim"]) <= self.trim_max), ("stall", r["clst"] >= 0.85 and r["etast"] <= 0.5),
                ("tip stall", tm is None or (r.get("tip_margin", 0) >= tm and r.get("tip_eta_first", 1) < 0.7)),
                ("reflex rule", r.get("reflex", 0) <= 1e-9),
                ("yaw", r["yaw_roll"] >= self.yaw_lim), ("dutch roll", self.dr_ok(r)), ("robustness", r.get("robust_ok", True)),
                ("spiral", r["spiral"] <= self.spiral_lim + 1e-9),
                ("battery", self.batt_lim[0] <= r.get("batt_miss", 0.0) <= self.batt_lim[1]),
                ("structure", r["struct"] is not None and r["struct"] >= self.s_lim - 1e-9)]

    def feasible(self, r):
        """(ok, comma list of the missed limits)"""
        if r is None: return False, "failed"
        bad = [n for n, ok in self.checks(r) if not ok]
        return not bad, ",".join(bad)

    def violation(self, r):
        if r is None: return 1e9
        pts = sum(max(0, abs(p.get("de", 99)) - p["trim_lim"]) + 10*max(0, p.get("stall", 9) - 1) for p in r["points"])
        tm = self.tip_margin
        tipv = 0 if tm is None else (max(0, tm - r.get("tip_margin", 0))/0.05 + max(0, r.get("tip_eta_first", 1) - 0.7)/0.1)
        z, zw = self.dr_vals(r)
        return (pts + tipv + r.get("reflex", 0)/0.1 + max(0, abs(r["trim"]) - self.trim_max) + max(0, 0.85 - r["clst"])/0.05
                + max(0, r["etast"] - 0.5)/0.1 + max(0, self.yaw_lim - r["yaw_roll"])/0.005
                + max(0, max(self.dz_lim, 1e-6) - z)/0.02 + max(0, self.dzw_lim - zw)/0.05
                + (0 if r.get("robust_ok", True) else 5) + max(0, r["spiral"] - self.spiral_lim)/0.02
                + max(0, self.batt_lim[0] - r.get("batt_miss", 0.0), r.get("batt_miss", 0.0) - self.batt_lim[1])/10
                + (10 if r["struct"] is None else max(0, self.s_lim - r["struct"])))

    def score(self, r):
        """(score, why): the objective (r["ld"]) if feasible, else -1 - violation"""
        ok, why = self.feasible(r)
        return (r["ld"] if ok else -1 - self.violation(r)), why


LS_STEPS = (-0.16, -0.08, -0.04, -0.02, 0.02, 0.04, 0.08, 0.16)


def start_stations(cur, given, design_u, default=(0, 0.5, 1), src="--start"):
    """the airfoil stations of a --start result: --stations (given), else the ones saved with it, else the design's
    (design_u()) or the default when the airfoil count matches; the count must match the result's airfoils"""
    n = len(cur["af"])
    for u in (given, cur.get("u")):
        if u:
            if len(u) != n:
                raise SystemExit(f"{src}: {n} airfoils for the stations {list(u)} (give them with --stations)")
            return [float(x) for x in u]
    for u in (design_u(), default):
        if u and len(u) == n:
            return [float(x) for x in u]
    raise SystemExit(f"{src}: {n} airfoils and no stations for them (give them with --stations)")


def make_trials(var, i, cur, cand, wl_keys=None, fin0=None, tip_depth=None, load_bounds=(-1/3, 0.0), airfoil_tc=None, vt0=None):
    """the candidates of one search variable round the current design cur (cand: the value lists per variable; i: the
    station / airfoil parameter / load term the variable belongs to). wl_keys: winglet variable -> design key,
    fin0: the start fin (height, root chord, tip chord) scaled as a whole by cand["fin"] (vt0: a V-tail by cand["vt"]), tip_depth: the tip section
    depth kept by tip_thickness_scale when the tip airfoil changes, load_bounds: the range of A3/A1."""
    clone = lambda: json.loads(json.dumps(cur))
    extra = lambda **kv: dict(cur, extra=dict(cur.get("extra", {}), **kv))
    if var in ("chord", "dsw", "dtw"):
        out = []
        for x in cand[var]:
            t = clone(); t[var][i] = x; out.append(t)
        return out
    if var == "afgen":
        return ow.afgen_trials(cur, *i)
    if var == "af":
        trials = [dict(cur, af=[n if j == i else a for j, a in enumerate(cur["af"])]) for n in cand["af"]]
        if tip_depth and i == len(cur["af"]) - 1:            # tip airfoil: with the thickness scale that keeps the depth
            tc = airfoil_tc or ow.airfoil_tc
            for t in trials:
                t["extra"] = dict(cur.get("extra", {}), tip_thickness_scale=round(tip_depth/tc(t["af"][-1]), 3))
        return trials
    if var == "tip":
        return [extra(tip_thickness_scale=v) for v in cand["tip"]]
    if var in ("wl_toe", "wl_cant", "wl_h"):
        return [extra(**{wl_keys[var]: v}) for v in cand[var]]
    if var == "fin":                                      # the fin scaled as a whole
        return [extra(fin_h=round(fin0[0]*k, 1), fin_chord=f"[{round(fin0[1]*k, 1):g}, {round(fin0[2]*k, 1):g}]")
                for k in cand["fin"]]
    if var == "vt":                                       # both panels of a V-tail scaled as a whole (vt0: length, root, tip chord)
        return [extra(vt_h=round(vt0[0]*k, 1), vt_chord=f"[{round(vt0[1]*k, 1):g}, {round(vt0[2]*k, 1):g}]") for k in cand["vt"]]
    if var in ("vt_inc", "cone_len"):                     # its incidence; its lever arm
        return [extra(**{var: v}) for v in cand[var]]
    if var == "shape":
        return [dict(cur, af=list(cur["af"]), k1=k1, k2=k2) for k1, k2 in cand["shape"]]
    if var == "ls":                                       # the load's A_n/A1: steps round the current value (higher terms: half)
        lo, hi = load_bounds
        vs = sorted(set(round(min(hi, max(lo, cur["ls"][i] + st)) if i == 0 else cur["ls"][i] + st*0.5, 4)
                        for st in LS_STEPS) - {cur["ls"][i]})
        return [dict(cur, ls=[v if j == i else x for j, x in enumerate(cur["ls"])]) for v in vs]
    return [dict(cur, af=list(cur["af"]), **{var: v}) for v in cand[var]]


def main():
    global A
    ap = argparse.ArgumentParser()
    ap.add_argument("--design", required=True)
    ap.add_argument("--stations", default=None, help="airfoil stations (u list; default: the design's)")
    ap.add_argument("--airfoils", default="MH60,MH45,MH61,MH62,MH64,HS520,HS522,HS525,HS526,HS3080B,HS3090B,EH2010,EH1590,S5010,S5020,TL54,TL55,TL56,RS004A,RS005A,RS005AW2,SIPKILL1710B,E184,E186,MH49")
    ap.add_argument("--sm", type=float, default=None, help="static margin, %% MAC (default: the design's target_sm, the one its battery bay reaches)")
    ap.add_argument("--hinge-min", type=float, default=1.0)
    ap.add_argument("--yaw-tol", type=float, default=0.05)
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--jobs", type=int, default=10)
    ap.add_argument("--start", default=None)
    ap.add_argument("--chord-stations", default="")
    ap.add_argument("--sweep-stations", default="")
    ap.add_argument("--twist-stations", default="")
    ap.add_argument("--chord-k", default="0.88,0.94,1,1.06,1.12")
    ap.add_argument("--sweep-dx", default="-0.12,-0.06,0,0.06,0.12")
    ap.add_argument("--twist-dt", default="-1,-0.5,0,0.5,1")
    ap.add_argument("--tip-depth", type=float, default=None, metavar="PCT",
                    help="keep the tip section depth: a new tip airfoil comes with tip_thickness_scale = PCT / its t/c "
                         "(e.g. 13.46 = MH80 12.7 %% x 1.06, the depth the winglet's rods need); also varies the scale itself")
    ap.add_argument("--tip-scale", default="1,1.05,1.1,1.15,1.2,1.25,1.3,1.35,1.4,1.45,1.5",
                    help="tip_thickness_scale candidates (with --tip-depth)")
    ap.add_argument("--vars", default="all", help="variables to vary: all, or a comma list of af, washout, shape, sweep, dih, "
                    "stations, tip, wl_toe, wl_cant (e.g. wl_toe,wl_cant: the winglets alone)")
    ap.add_argument("--winglet-toe", default="-4,-3,-2,-1,0,1,2,3",
                    help="winglet_toe candidates (deg, + toe-out / nose outboard, - toe-in); only for winglet designs; empty: fixed")
    ap.add_argument("--winglet-cant", default="10,15,20,25,30,40",
                    help="winglet_cant candidates (deg outward from vertical); only for winglet designs; empty: fixed")
    ap.add_argument("--vt-inc", default="-7,-6,-5,-4,-3,-2,-1,0", help="incidence candidates of a V-tail (deg; empty: fixed)")
    ap.add_argument("--vt-scale", default="0.7,0.8,0.9,1,1.15,1.3", help="size factors of a V-tail's panels (empty: fixed)")
    ap.add_argument("--cone-scale", default="0.7,0.85,1,1.2", help="factors of the tail cone's length, the V-tail's lever arm (empty: fixed)")
    ap.add_argument("--no-structure", action="store_true", help="with --apply: leave the carbon rods and hinge stations as they are "
                    "(default: size them for the new wing, tools/optimize_structure.py)")
    ap.add_argument("--min-gain", type=float, default=0, metavar="PCT",
                    help="with --apply: keep the design's wing when the search improves the objective by less than this (%%); "
                    "below about 1 %% the gain is within what balancing the new wing costs")
    ap.add_argument("--apply", action="store_true", help="write the result into the design file (the varied values; "
                    "designed airfoils as a generated block in it)")
    ap.add_argument("--cl-points", default="0.25,design,0.6", help="CL points of the objective (design = cl_design; best: the "
                    "single best trimmed L/D)")
    ap.add_argument("--cl-weights", default="1,2,1", help="their weights")
    ap.add_argument("--objective", choices=["ld", "sink", "endurance", "range"], default="ld",
                    help="weighted mean L/D, sink rate, powered endurance (min) or range (km)")
    ap.add_argument("--fin-scale", default="0.8,1,1.25,1.5,1.75,2,2.5,3", help="fin size factors (designs with a fin; empty = fixed)")
    ap.add_argument("--winglet-h-scale", default="0.8,1,1.25,1.5,1.75,2", help="winglet height factors (empty = fixed)")
    ap.add_argument("--dr-zeta", type=float, default=0.08, help="Dutch roll damping limit (0: only damped)")
    ap.add_argument("--dr-zwn", type=float, default=0.15, help="Dutch roll zeta*wn limit (rad/s)")
    ap.add_argument("--dr-model", choices=["py", "avl", "vlm"], default="py",
                    help="Dutch roll from our lateral lattice (py), AVL or the AeroSandbox VLM")
    ap.add_argument("--dr-walk", action="store_true", help="a start below the Dutch roll limits walks towards them (else: held to no worse)")
    ap.add_argument("--robust", default="", help='robustness cases in the objective, e.g. "ncrit=5,12;cg=3"')
    ap.add_argument("--robust-mode", choices=["mean", "worst"], default="mean")
    ap.add_argument("--flaps", default="-4,-2,0,2,4,6,8", help="flaperon (camber flap) settings tried per point (real deg)")
    ap.add_argument("--trim-max", type=float, default=4.0, help="|elevon| at cl_design (deg)")
    ap.add_argument("--trim-max-off", type=float, default=10.0, help="|elevon| at the other points (deg)")
    ap.add_argument("--tip-margin", type=float, default=None, help="required tip-stall margin (e.g. 0.1; default: not checked)")
    ap.add_argument("--load-bounds", default="-0.3333,0", help="A3/A1 range of the load (bell -1/3 .. elliptic 0)")
    ap.add_argument("--library-airfoils", action="store_true", help="library airfoils (variable af) instead of designed ones")
    ap.add_argument("--turbulators", action="store_true", help="designed airfoils also get a turbulator position")
    ap.add_argument("--nc", type=int, default=10, help="VLM chordwise panels")
    ap.add_argument("--ns", type=int, default=32, help="VLM stations per side")
    A = ap.parse_args(ow.D.with_design_args("optimize_vlm_args"))   # the design's optimize_vlm_args first, then the CLI
    import design_io; design_io.need_controls(A.design)  # noqa: E702
    ow.U = [float(x) for x in (A.stations or "0,0.5,1").split(",")]
    A.vars = ",".join("af" if v == "afgen" else v for v in A.vars.split(","))      # (afgen and af: the airfoils)
    ow.DESIGN, ow.HINGE_MIN = A.design, A.hinge_min
    if A.dr_model == "avl":
        import avl_check as AC
        if not AC.find_avl(): raise SystemExit("optimize_vlm: --dr-model avl needs AVL (tools/build_avl.sh)")
    print(f"Dutch roll: zeta >= {A.dr_zeta:g}, zeta*wn >= {A.dr_zwn:g} rad/s ({A.dr_model.upper()} derivatives)"
          + (f"; robustness {A.robust} ({A.robust_mode})" if A.robust else ""), flush=True)
    A.power = None
    if A.objective in ("endurance", "range"):
        import propulsion as PR
        pw = PR.own_setup(A.design)
        if pw is None:
            raise SystemExit(f"{A.design} is a glider: no endurance / range objective")
        A.power = os.path.join(ow.TMP, f"power_{os.getpid()}.json"); json.dump(pw, open(A.power, "w"))
        print(f"power: {pw['motor']['name']}, {pw['d_in']:g}x{pw['p_in']:g} prop, {pw['cells']}S {pw['cap']:g} mAh "
              f"({pw['usable_ah']*1000:.0f} mAh usable)", flush=True)
    cand = {"af": A.airfoils.split(","), "sweep": [10, 12, 14, 15, 16, 18, 20, 22, 25],
            "washout": [2, 3, 4, 5, 6, 7, 8, 9, 10, 10.6, 11, 12, 13, 14], "dih": [0, 1, 2, 3],
            "shape": [(k1, k2) for k1 in [0.2, 0.35, 0.468, 0.6, 0.8, 1.0] for k2 in [-0.2, 0, 0.16, 0.32, 0.5] if k1 + k2 <= 1.3]}
    if A.start in (None, "design"):              # the design's own values (designed airfoils with their parameters)
        cur, u = ow.design_start(A.design)
        if u and not A.stations: ow.U = u
        if len(cur["af"]) != len(ow.U): cur["af"] = (cur["af"] + [cur["af"][-1]]*len(ow.U))[:len(ow.U)]
    elif A.start == "mh60":
        cur = {"af": ["MH60"]*len(ow.U), "sweep": 15, "washout": 10.6, "k1": 0.468, "k2": 0.32, "dih": 0}
    else:
        cur = json.load(open(A.start))
        ow.U = start_stations(cur, A.stations and ow.U, lambda: ow.design_start(A.design)[1], src=f"--start {A.start}")
    if A.turbulators: ow.AFGEN_KEYS = "rmtpx"
    afvar = "af" if A.library_airfoils else "afgen"
    if afvar == "afgen":
        cur["af"] = [ow.AG.start(n) if isinstance(n, str) else n for n in cur["af"]]
        print("start airfoils: " + ", ".join(f"u {u:g}: {ow.af_label(x)}" for u, x in zip(ow.U, cur["af"])), flush=True)
    lb = [float(x) for x in A.load_bounds.split(",")]
    if not cur.get("ls"):                         # a load design (load_shape in the design): its load is a variable ("load")
        ls = ow.design_start(A.design)[0].get("ls")
        if ls: cur["ls"] = ls
    cur.setdefault("dih", 0)
    flist = lambda t: [float(x) for x in t.split(",") if x.strip()]
    stations = {"chord": flist(A.chord_stations), "dsw": flist(A.sweep_stations), "dtw": flist(A.twist_stations)}
    cand.update({"chord": flist(A.chord_k), "dsw": flist(A.sweep_dx), "dtw": flist(A.twist_dt)})
    if A.tip_depth:
        cur.setdefault("extra", {})["tip_thickness_scale"] = round(A.tip_depth/ow.airfoil_tc(cur["af"][-1]), 3)
        cand["tip"] = flist(A.tip_scale)
    # winglet toe / cant / height and the fin size (the design's own values start the search; its include chain decides)
    tmp = os.path.join(ROOT, "designs", f"_opt_wl_{os.getpid()}.scad")
    open(tmp, "w").write(f'include <{os.path.basename(A.design)}>\npart = "none";\n'
                         'echo(str("WLV ", [winglet ? 1 : 0, winglet_toe, winglet_cant, winglet_h, fin ? 1 : 0, fin_h, fin_chord[0], fin_chord[1], v_tail ? 1 : 0, vt_h, vt_chord[0], vt_chord[1], vt_inc, cone_len]));\n')
    try:
        out = run(["node", os.path.join(ROOT, "web", "cli.mjs"), tmp], capture_output=True, text=True, cwd=ROOT).stdout
    finally:
        os.remove(tmp)
    wlv = json.loads(re.search(r"WLV (\[[^\]]*\])", out).group(1))
    wl_on, fin_on = wlv[0] == 1, wlv[4] == 1
    wl_vars = []
    if wl_on:
        for v, key, opt, x0 in (("wl_toe", "winglet_toe", A.winglet_toe, wlv[1]), ("wl_cant", "winglet_cant", A.winglet_cant, wlv[2])):
            if not flist(opt):
                continue
            cur.setdefault("extra", {}).setdefault(key, x0)
            cand[v] = flist(opt); wl_vars.append((v, key))
        if flist(A.winglet_h_scale):
            h0 = float(wlv[3]); cur.setdefault("extra", {}).setdefault("winglet_h", h0)
            cand["wl_h"] = [round(h0*k, 1) for k in flist(A.winglet_h_scale)]; wl_vars.append(("wl_h", "winglet_h"))
    fin0 = None
    if fin_on and flist(A.fin_scale):
        fin0 = (float(wlv[5]), float(wlv[6]), float(wlv[7]))
        cur.setdefault("extra", {}).setdefault("fin_h", fin0[0]); cur["extra"].setdefault("fin_chord", f"[{fin0[1]:g}, {fin0[2]:g}]")
        cand["fin"] = flist(A.fin_scale); wl_vars.append(("fin", "fin_h"))
    vt0 = None
    if wlv[8] == 1:                                      # a V-tail trims: no reflex rule for the tip, less sweep allowed; its incidence, size and lever arm
        ow.REFLEX_TIP_GAIN = -9.0; cand["sweep"] = [4, 6, 8] + cand["sweep"]
        x = cur.setdefault("extra", {})
        for key, opt, x0 in (("vt_inc", A.vt_inc, wlv[12]), ("cone_len", A.cone_scale, wlv[13])):
            if flist(opt):
                x.setdefault(key, x0); cand[key] = flist(opt) if key == "vt_inc" else [round(x0*k) for k in flist(opt)]; wl_vars.append((key, key))
        if flist(A.vt_scale):
            vt0 = tuple(float(q) for q in wlv[9:12]); x.setdefault("vt_h", vt0[0]); x.setdefault("vt_chord", f"[{vt0[1]:g}, {vt0[2]:g}]")
            cand["vt"] = flist(A.vt_scale); wl_vars.append(("vt", "vt_h"))
    for v, us in stations.items():      # planform stations (tools/optimize_wing.py): from --start, else neutral
        cur[v] = {**{f"{u:g}": {"chord": 1.0, "dsw": 0.0, "dtw": 0.0}[v] for u in us}, **cur.get(v, {})}
    A.base_fails = len(report_fails(cur) or []) if (A.vars != "all" and not (set(A.vars.split(",")) & WING_VARS)) else 0
    cache = {}

    def ev(d):
        k = json.dumps(d, sort_keys=True)
        if k not in cache:
            cache[k] = evaluate(d)
        return cache[k]
    start_extra = dict(cur.get("extra", {}))
    base = ev(cur)
    if base is None:
        raise SystemExit("start design: VLM failed")
    L = Limits(base, trim_max=A.trim_max, tip_margin=A.tip_margin, yaw_tol=A.yaw_tol, dr_zeta=A.dr_zeta, dr_zwn=A.dr_zwn,
               dr_walk=A.dr_walk, dr_model=A.dr_model)
    yaw_lim = L.yaw_lim
    if L.s_lim < 0: print(f"(the start misses the structure limits by {-L.s_lim:.2f}: held to no worse)", flush=True)
    if L.dr_held:
        z0, zw0 = L.dr_vals(base)
        print(f"(the start's Dutch roll zeta {z0:.3f}, zeta*wn {zw0:.3f} misses the limits: held to no worse; --dr-walk to walk to them)", flush=True)

    def score(d):
        r = ev(d); sc, why = L.score(r)
        return sc, r, why

    def show(tag, d):
        s, r, why = score(d)
        if r is None:
            print(f"{tag}: failed", flush=True); return
        wing = (f"af {'/'.join(map(ow.af_label, d['af']))} sweep {d['sweep']} " + (f"load_shape {d['ls']}" if d.get("ls") else f"washout {d['washout']} k [{d['k1']}, {d['k2']}]")
                + f" dihedral {d['dih']}; "
                if A.vars == "all" or set(A.vars.split(",")) & WING_VARS else "")
        pts = " ".join(f"CL {p['CL']:.2f}: {p.get('LD', 0):.1f} (el {p.get('de', 0):+.1f}" + (f" fl {p['df']:+g}" if r.get("flaperon") else "") + ")"
                       for p in r["points"])
        print(f"{tag}: VLM {dict(sink='sink', endurance='endurance (min)', range='range (km)').get(A.objective, 'L/D')} {r['ld']:.3f} [{pts}] {wing}"
              + (f"tip margin {r['tip_margin']:.2f}, " if "tip_margin" in r else "") + f"stall CL {r['clst']:.2f} eta {r['etast']:.2f}, "
              f"yaw/roll {r['yaw_roll']:.4f} (limit {yaw_lim:.4f}), Dutch roll zeta {r['dr_zeta']:+.3f}"
              + "".join(f" ({t} {r['dr_zeta_' + k]:+.3f}, zeta*wn {r['dr_zwn_' + k]:.3f})" for k, t in (("py", "lattice"), ("avl", "AVL"))
                        if "dr_zeta_" + k in r) + ("" if "dr_zeta_py" in r or "dr_zeta_avl" in r else f" (zeta*wn {r['dr_zwn']:.3f})")
              + (f", nominal {r['obj_nominal']:.3f} [" + ", ".join(f"{c['case']} {c['obj']:.2f}" for c in r['robust']) + "]" if r.get("robust") else "")
              + f", spiral {r['spiral']:+.3f}, "
              f"structure {r['struct']:.2f}" + (f", CDi {r['cdi']:.5f}" if r.get("cdi") is not None else "") + f"; {ow.station_tables(d).replace(chr(10), ' ')}{'' if s > 0 else ' [INFEASIBLE: ' + why + ']'}", flush=True)
    show("start", cur)
    best, base_why = score(cur)[0], score(cur)[2]
    with cf.ThreadPoolExecutor(A.jobs) as ex:
        for rnd in range(A.rounds):
            improved = False
            twl = [("ls", j) for j in range(len(cur["ls"]))] if cur.get("ls") else [("washout", None), ("shape", None)]
            afm = ([("af", i) for i in range(len(ow.U))] if afvar == "af" else
                   [("afgen", (i, k)) for i in range(len(ow.U)) for k in ow.AFGEN_KEYS])
            allv = (afm + twl + [("sweep", None), ("dih", None)]
                    + [(v, f"{u:g}") for v in ("chord", "dsw", "dtw") for u in stations[v]]
                    + ([("tip", None)] if A.tip_depth else []) + [(v, None) for v, _ in wl_vars])
            want = None if A.vars == "all" else set(A.vars.split(","))
            todo = [(v, i) for v, i in allv if want is None or v in want or (v == "ls" and "load" in want)
                    or (v == "afgen" and "af" in want)
                    or (v in ("chord", "dsw", "dtw") and "stations" in want)]
            for n, (var, i) in enumerate(todo):
                if os.environ.get("FW_PROGRESS"):        # (tools/pipeline.py: the share done, for the progress bar)
                    print(f"@step {(rnd + n/len(todo))/A.rounds:.3f}", flush=True)
                trials = make_trials(var, i, cur, cand, wl_keys=dict(wl_vars), fin0=fin0, vt0=vt0, tip_depth=A.tip_depth,
                                     load_bounds=lb)
                if not trials: continue
                res = list(ex.map(score, trials))
                j = max(range(len(trials)), key=lambda k: res[k][0])
                if res[j][0] > best + 1e-3:
                    best, cur, improved = res[j][0], trials[j], True
                    show(f"round {rnd + 1} {var}{'' if i is None else (f' A{2*i + 3}' if var == 'ls' else f' u={ow.U[i[0]]:g} {i[1]}' if var == 'afgen' else ' u=' + (i if isinstance(i, str) else format(ow.U[i], '.2f')))}", cur)
            if not improved:
                break
    show("best", cur)
    if A.apply and A.min_gain and ev(cur) and base_why in ("", "reflex rule"):       # (the start flies: only the airfoils' rule of thumb may be missed)
        gain = (ev(cur)["ld"]/base["ld"] - 1)*100
        if gain < A.min_gain:
            print(f"the wing shape stays as it is: the search found only {gain:+.1f} % (--min-gain {A.min_gain:g} %)", flush=True)
            return
    bj = os.path.join(ow.TMP, f"best_vlm_{os.path.splitext(os.path.basename(A.design))[0]}.json")
    json.dump(dict(cur, u=ow.U), open(bj, "w")); print(f"(the result: {bj}; --start it --rounds 0 --apply writes it)", flush=True)
    want = None if A.vars == "all" else set(A.vars.split(","))
    vals, designed, lib_afs = ow.result_values(cur, None, A.apply, cur.get("dih"), want)
    for k, v in cur.get("extra", {}).items():            # (tip_thickness_scale, winglet_toe / cant / h, fin size ...)
        if k == "tip_thickness_scale" or start_extra.get(k) != v:   # (only what the search changed)
            vals[k] = f"{v}"
    if A.apply:
        ow.write_design(A.design, vals, designed, lib_afs, "tools/optimize_vlm.py --apply")
        print("check the balance: a new sweep or winglet moves the neutral point. Set np_shift = the VLM's (tools/vlm_eval.py: NP) - "
              "the lifting line's (report: NP X), and see that the battery reaches target_sm in its bay", flush=True)
        if not A.no_structure:                               # the rods and hinges of the new shape
            import optimize_structure
            sys.exit(1 if optimize_structure.structure(A.design, apply=True, jobs=A.jobs) else 0)
    else:
        print("\ndesign lines (paste into the design, or run with --apply):")
        for k, v in vals.items():
            print(f"{k} = {v};")


if __name__ == "__main__":
    main()
