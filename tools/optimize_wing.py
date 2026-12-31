#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Wing optimiser: airfoil per section boundary, sweep, washout and its spanwise shape, and (optional) the
planform station by station - chord, quarter-chord line (a curved, bird-like sweep) and twist at chosen span
stations, blended C1 between them (the design's chord_stations / sweep_stations / twist_stations);
dihedral follows from the spiral / roll requirements.

Objective: the best trimmed glide ratio (lifting line + polars, lib/estimate.scad) over
CL 0.36..0.60, with the CG placed for a static margin of 8, 10, 12 or 15 % (whichever is best) on the neutral point the
design balances on (NP_EFF = the lifting line's + np_shift, the VLM's correction: winglet designs).
Hard constraints (infeasible designs are discarded):
  * elevon trim |delta| <= 4 deg at that CG and CL
  * yaw: Cn_beta > 0, yaw in a steady roll >= YAW_MIN (adverse limit)
  * roll / spiral: dihedral is set to the smallest value with a neutral or stable spiral and
    Cl_beta <= -0.02; it must stay <= 5 deg (estimate only: the geometry has no dihedral)
  * stall: root first (eta <= 0.5) at CL >= 0.85
  * structure: main and rear spar ends, servo box / arm, all hinge slots >= 3 mm
  * battery centre for that CG within X -125 .. 0 (the hatch region; the bay itself may move);
    the static margin is the best one (of --sms) that meets this and the trim limit
  * planform stations: LE and TE slopes <= 1 along the panel (the vase sections print along the span:
    overhangs <= 45 deg), both straight spar rods inside the section along their whole length, and no
    failed print / fit check in the design report (TOO TALL, DOES NOT FIT, TOO THIN, TOO SMALL, TOO STEEP)
Search: coordinate descent over discrete candidates, all values of one variable in parallel,
until a full round brings no improvement.

Airfoils (default): the optimiser designs each station's airfoil (move "afgen", tools/airfoil_gen.py) - the design's
library airfoil there reshaped: thickness, added camber (height, position) and added or removed reflex, each stepped
round its value (--turbulators: also a turbulator strip, i.e. forced transition on the upper surface at 20 - 75 % chord,
against the laminar separation bubble at low Re); NeuralFoil makes each candidate's polar (cached by its parameters in $TMPDIR/wingopt/afgen). Reflex rule
(a hard constraint): nearly none at the root (<= --reflex-root-max, 0.1 % chord), non-decreasing outboard, the tip
>= the root + --reflex-tip-gain (0.3 %) - the root carries lift with camber, the tips trim with reflex. --library-airfoils:
pick library airfoils instead (move af, --airfoils candidates).

The design's own options come first (its optimize_args parameter, e.g. "--moves afgen,load --sms 10"), the command
line's after them. --apply writes the result into the design file: the values in place, the designed airfoils
(named <PREFIX>_<i>, --af-name) as a generated block in the file itself, so the design stays one self-contained file;
the carbon rods and hinge stations are then sized for the new wing (tools/optimize_structure.py; --no-structure: not);
it also starts from such a block (the generator parameters are in it). Without --apply the result is printed and the
designed airfoils are written to airfoils/<PREFIX>_<i>.scad + _polar.scad.

Spanwise load (default): the optimiser shapes the wing's load itself instead of following the Prandtl bell. The
variables are the load's sine-series coefficients A3/A1, A5/A1, A7/A1 at cl_design (the design's load_shape: the twist
follows from them by the inverse lifting line, lib/planform.scad; elliptic = 0, the bell = A3/A1 -1/3), stepped
around the current values each round, A3/A1 within --load-bounds (default -1/3 .. 0, bell .. elliptic); the stability constraints above (Cn_beta, yaw in a roll, spiral / roll via
the dihedral, stall root first, trim) decide how far it may go from the bell toward the elliptic (least induced drag)
load. It starts from the load the design's own twist gives (lifting line). --prandtl: the old washout + Prandtl
polynomial variables instead (moves washout, shape).

Planform stations (each flag a list of u = s/S; omitted = not varied):
  --chord-stations 0.4,0.7,1      chord multiplier on the ellipse at these stations (--chord-k candidates)
  --sweep-stations 0.5,1          quarter-chord line moved aft at these stations, in units of the root chord
                                  (--sweep-dx candidates; the root stays put, the main spar stays straight)
  --twist-stations 0.3,0.6,0.9    twist added to the Prandtl polynomial (deg, --twist-dt candidates)
A station's value starts neutral (1, 0, 0) or from --start; the result also prints the design lines to paste.

usage: tools/optimize_wing.py [--design designs/x.scad] [--yaw-per-roll] [--stations 0,0.5,1] [--airfoils MH60,MH45,...]
                              [--yaw-min -0.025] [--rounds 4] [--jobs 8] [--sweeps 20,22,25] [--dihedral 0]
                              [--sms 8,10,15,20] [--hinge-min 3] [--bay hatch|design] [--start best.json]
                              [--chord-stations ...] [--sweep-stations ...] [--twist-stations ...]
                              [--chord-k ...] [--sweep-dx ...] [--twist-dt ...] [--moves af,sweep,load,chord,dsw,dtw]
                              [--prandtl] [--load-terms 3] [--load-start -0.33,0,0]
--design: the design to optimise (default designs/wing1860_fin_motor.scad); --stations: airfoil stations as fractions of the
panel span (default: the default design's root face, three joints and tip); --hinge-min: smallest hinge slot depth
(mm); --bay design: the battery must sit in the design's own bay (BAY) instead of anywhere in X -125 .. 0; --bay any:
no battery window (a design trimmed with ballast).
--dihedral fixes the dihedral (the VLM modes favour 0: dihedral erodes the Dutch-roll damping) instead of
the smallest value for a neutral static spiral; --sweeps restricts the sweep candidates.
"""
import argparse, json, os, re, shutil, subprocess, sys, tempfile, time, concurrent.futures as cf
from fwrun import run          # subprocess.run that reports failed commands
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import airfoil_gen as AG
import design_io as D           # the design file: its options, --apply

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TMP = os.path.join(os.environ.get("TMPDIR", "/tmp"), "wingopt"); os.makedirs(TMP, exist_ok=True)
U = [0, 225/850, 450/850, 675/850, 1]          # airfoil stations (default: root face, joints, tip of the default design)
DESIGN = "designs/wing1860_fin_motor.scad"
YAW_PER_ROLL = False
HINGE_MIN = 3.0
BAY = ("-125", "0")                             # battery centre window (OpenSCAD expressions)
SM = [8, 10, 12, 15]
CLS = [0.36, 0.40, 0.44, 0.48, 0.52, 0.56, 0.60]
OUT = ["ld", "sm", "cl", "de", "e", "clb0", "kdh", "cnb", "cnr", "clr", "cnroll", "clst", "etast",
       "main", "rear", "servo", "hinge", "xbatt", "np", "cg", "mac", "auw", "phat", "slope", "sparclr", "area",
       "a3", "a5", "a7", "llE"]
REPORT_FAIL = re.compile(r"TOO [A-Z]+|DOES NOT FIT|TOUCHES|OVERLAPS")

EVAL = """
include <{root}/{design}>
{incs}
part = "none";
airfoils = [{afs}];
sweep = {sweep}; washout = {washout}; prandtl_twist_k = [{k1}, {k2}, {k3}];
{load}
{plan}
cases = [for (sm = {sms}, c = {cls}) let(cg = NP_EFF - sm/100*MAC, cl = cg - np_shift, t = ll_trim(c, cl)) [ld_trim(c, cl), sm, c, t[1]*180/PI, ll_e_trim(c, cl), cg]];   // (trim about the lifting line's own NP)
ok = [for (q = cases) let(xb = (q[5]*AUW - MX)/battery_mass) if (abs(q[3]) <= 4 && xb >= {xb0} && xb <= {xb1}) q];
best = len(ok) == 0 ? [0, 0, 0, 0, 0, NP_EFF] : let(m = max([for (q = ok) q[0]])) [for (q = ok) if (q[0] == m) q][0];
kdh = -(2*LL_A2*PI/180/(ST_S*ST_B))*ll_int(function(q) q[0] >= bw ? q[2]*q[0] : 0);
sp = function(i) let(se = spar_end_s(i), od = 2*(tube_r([main_spar_d, rear_spar_d][i]) + slit_w/2 + line_width))
       thick(spar_chord_f(i, se), se) - (od + 2*line_width + 0.5);
servo = FS ? min(fs_mid_gap() - 1, fs_joiner_gap() - 0.5, FS_IN_FIT)            // (the report's checks)
      : min(min(sv_box_fit(), sv_arm_fit()) - 0.2, sv_scr_fit() - 0.5, SV_HMIN - (SV_TRAY + servo_tray_t + 0.3));
hinge = min(concat([for (i = [0:HS_N-1]) hs_depth("elevon", i)], [for (i = [0:HS_N-1]) hs_depth("wing", i)])) - {hmin};
xb = (best[5]*AUW - MX)/battery_mass;
echo(str("OPT ", best[0], " ", best[1], " ", best[2], " ", best[3], " ", best[4], " ", ST_CLB_SW, " ", kdh, " ", ST_CNB, " ",
         ST_CNR, " ", ST_CLR, " ", ST_CN_ROLL, " ", CL_STALL, " ", ETA_STALL, " ", sp(0), " ", sp(1), " ", servo, " ",
         hinge, " ", xb, " ", NP, " ", best[5], " ", MAC, " ", AUW, " ", ST_PHAT, " ", max(PF_SLOPE), " ", min(SPAR_CLR), " ", AREA,
         " ", LL_A[1]/LL_A[0], " ", LL_A[2]/LL_A[0], " ", LL_A[3]/LL_A[0], " ", LL_E));
"""


FIX_DH = None
# generated airfoils (move "afgen", tools/airfoil_gen.py): candidate files cached here by their parameters; reflex limits
GEN_DIR = os.path.join(TMP, "afgen")
# (reflex: tools/airfoil_gen.py's measure, the camber line's depth below the chord from 60 % to the trailing edge, % chord:
# E387 0, MH64 0.22, MH45 0.35, MH80 0.50, E186 0.73)
REFLEX_ROOT_MAX = 0.1         # nearly none at the root
REFLEX_TIP_GAIN = 0.3         # the tip at least this much more than the root; in between non-decreasing outboard
AFGEN_STEPS = {"t": [-1, -0.5, 0.5, 1], "m": [-0.4, -0.2, -0.1, 0.1, 0.2, 0.4], "p": [-0.05, -0.025, 0.025, 0.05],
               "r": [-0.4, -0.2, -0.1, 0.1, 0.2, 0.4]}
AFGEN_LIM = {"t": (6, 16), "m": (-2, 3), "p": (0.15, 0.5), "r": (-2, 3)}
XT_CAND = [1.0, 0.75, 0.6, 0.5, 0.4, 0.3, 0.2]       # turbulator positions tried (--turbulators; 1 = none)
AFGEN_KEYS = "rmtp"                                  # (+ "x": the turbulator, with --turbulators)


def afgen_trials(cur, j, k):
    """candidates for one generated-airfoil parameter of station j: k in t, m, p, r stepped round the value, "x" the
    turbulator position from XT_CAND"""
    out = []
    if k == "x":
        for v in XT_CAND:
            if abs(v - AG.xt_of(cur["af"][j])) < 1e-9: continue
            d = json.loads(json.dumps(cur)); d["af"][j]["xt"] = v
            if v >= 1: d["af"][j].pop("xt", None)
            out.append(d)
        return out
    for st in AFGEN_STEPS[k]:
        lo, hi = AFGEN_LIM[k]
        v = round(min(hi, max(lo, cur["af"][j][k] + st)), 3)
        if v == cur["af"][j][k]: continue
        d = json.loads(json.dumps(cur)); d["af"][j][k] = v; out.append(d)
    return out


def af_name(a):
    """a station's airfoil: a library name, or a generated one (dict of t, m, p, r)"""
    return a if isinstance(a, str) else AG.name_of(a)


def af_files(a):
    """(slice, polar) include paths of a station's airfoil (a generated one is made on first use)"""
    if isinstance(a, str):
        b = os.path.join(ROOT, "airfoils", a.lower())
    else:
        b = AG.gen(a, AG.name_of(a), GEN_DIR)[:-5]
    return b + ".scad", b + "_polar.scad"


def af_label(a):
    return a if isinstance(a, str) else (f"[{a['base']} t{a['t']:g} m{a['m']:+g}@{a['p']:g} r{a['r']:+g} = reflex {AG.reflex_of(a):.2f}"
                                         + (f" turb {100*AG.xt_of(a):g}%" if AG.xt_of(a) < 1 else "") + "]")


def reflex_viol(d):
    """how far the generated airfoils miss the reflex rule (0: kept): nearly none at the root, more at the tip,
    non-decreasing outboard"""
    rs = [AG.reflex_of(a) for a in d["af"] if not isinstance(a, str)]
    if len(rs) != len(d["af"]) or not rs: return 0.0
    v = max(0, rs[0] - REFLEX_ROOT_MAX) + max(0, rs[0] + REFLEX_TIP_GAIN - rs[-1])
    return v + sum(max(0, rs[i] - rs[i + 1]) for i in range(len(rs) - 1))
# evaluator: "js" = the JS engine of the browser designer (web/cli.mjs, Node.js; ~20x faster, the same results as
# OpenSCAD: make web-test), "openscad" = desktop OpenSCAD
ENGINE = "js" if shutil.which("node") else "openscad"


def station_tables(d):
    """chord_stations / sweep_stations / twist_stations of a candidate (dicts u -> value; sweep in root chords)."""
    def tab(m, scale=""):
        return "[" + ", ".join(f"[{float(u):g}, {v:g}{scale}]" for u, v in sorted(m.items(), key=lambda q: float(q[0]))) + "]"
    out = ""
    if d.get("chord"): out += f"chord_stations = {tab(d['chord'])};\n"
    if d.get("dsw"):   out += f"sweep_stations = {tab(d['dsw'], '*root_chord')};\n"
    if d.get("dtw"):   out += f"twist_stations = {tab(d['dtw'])};\n"
    for k, v in sorted(d.get("extra", {}).items()):       # further design parameters set by the search
        out += f"{k} = {v if isinstance(v, str) else format(v, 'g')};\n"      # (strings: OpenSCAD expressions, e.g. a vector)
    return out


def load_line(d):
    """the candidate's load_shape (load design), or nothing (the design's own twist law)"""
    return f"load_shape = [{', '.join(f'{x:.4f}' for x in d['ls'])}];" if d.get("ls") else ""



def result_values(cur, prefix=None, embed=False, dihedral=None, want=None):
    """the design values of a result: ({name: expr}, {designed airfoil name: its slice + polar text}, [library airfoils]).
    The designed airfoils get their final names (<PREFIX>_<i>); embed: their text only (for the design file),
    otherwise also written to airfoils/. want: the variable groups to write (None: all)."""
    on = lambda g: want is None or g in want
    names = list(map(af_name, cur["af"]))
    designed = {}
    if on("af") and any(not isinstance(x, str) for x in cur["af"]):
        pre = prefix or re.sub(r"\W", "_", os.path.splitext(os.path.basename(DESIGN))[0]).upper()
        out_dir = tempfile.mkdtemp(prefix="afgen_") if embed else os.path.join(ROOT, "airfoils")
        for i, x in enumerate(cur["af"]):
            if isinstance(x, str): continue
            names[i] = f"{pre}_{i}"
            AG.gen(x, names[i], out_dir)
            sl, po = (os.path.join(out_dir, names[i].lower() + e) for e in (".scad", "_polar.scad"))
            designed[names[i]] = open(sl).read().rstrip() + "\n" + open(po).read().rstrip() + "\n"
            print(f"designed airfoil {names[i]} (u {U[i]:g}): {AG.describe(x)}, polar [t/c, cm_ac, alpha0] "
                  f"{AG.polar_head(po)}" + ("" if embed else f" -> airfoils/{names[i].lower()}.scad"))
    lib_afs = sorted(set(n for n in names if n not in designed)) if on("af") else []
    vals = {}
    if on("af"):
        vals["airfoils"] = "[\n" + ",\n".join(f"  [{u:g}, airfoil_{n}_slice(), airfoil_{n}_polar(), airfoil_{n}_polar()[1]]"
                                               for u, n in zip(U, names)) + "]"
    if on("sweep"): vals["sweep"] = f"{cur['sweep']}"
    if cur.get("ls") and on("load"):
        vals["load_shape"] = load_line(cur).split("=", 1)[1].strip().rstrip(";")
    elif not cur.get("ls"):
        if on("washout"): vals["washout"] = f"{cur['washout']}"
        if on("shape"): vals["prandtl_twist_k"] = f"[{cur['k1']}, {cur['k2']}, {1 - cur['k1'] - cur['k2']:.4f}]"
    if dihedral is not None and on("dih"): vals["dihedral"] = f"{dihedral:.1f}"
    if on("stations"):
        for l in station_tables(cur).splitlines():
            k, v = l.split("=", 1); vals[k.strip()] = v.strip().rstrip(";")
    return vals, designed, lib_afs


def write_design(design, vals, designed, lib_afs, tool):
    """write a result into the design file: values in place, designed airfoils as a generated block (the design
    stays self-contained), includes of the library airfoils it uses"""
    path = design if os.path.isabs(design) else os.path.join(ROOT, design)
    if designed:
        D.set_block(path, "designed airfoils", f"// {tool} ({time.strftime('%Y-%m-%d')}): tools/airfoil_gen.py, NeuralFoil polars\n"
                    + "".join(designed.values()))
        for n in designed:                         # (earlier airfoils/ files of these names are no longer included)
            D.remove_includes(path, rf"\.\./airfoils/{n.lower()}(_polar)?\.scad")
    if lib_afs:
        D.set_block(path, "airfoil includes", "".join(f"include <../airfoils/{n.lower()}.scad>\ninclude <../airfoils/{n.lower()}_polar.scad>\n"
                                                      for n in lib_afs))
    D.set_values(path, vals, tag=tool)
    print(f"\napplied to {design}: " + ", ".join(vals) + (f"; designed airfoils {', '.join(designed)} in the design file" if designed else ""))

def design_start(path):
    """the design's own starting values (its last assignments, following its includes): airfoil names and stations,
    sweep, washout, prandtl_twist_k, load_shape"""
    vals, gen = {}, {}
    def scan(f):
        raw = open(f).read()
        # designed airfoils defined in the design file itself (generated block): their generator parameters
        for pj, n in re.findall(r"// params (\{[^\n]*\})\s*\nfunction airfoil_(\w+?)_slice", raw):
            gen[n] = json.loads(pj)
        txt = re.sub(r"//[^\n]*", "", raw)
        for inc in re.findall(r"include\s*<([^>]+\.scad)>", txt):
            q = os.path.normpath(os.path.join(os.path.dirname(f), inc))
            if os.path.dirname(q) == os.path.dirname(f) and os.path.exists(q): scan(q)      # (the designs it builds on)
        for k, v in re.findall(r"^\s*(airfoils|sweep|washout|prandtl_twist_k|load_shape)\s*=\s*(.*?);", txt, re.S | re.M):
            vals[k] = v
    scan(os.path.join(ROOT, path))
    d = {"af": ["MH60"]*len(U), "sweep": 15, "washout": 10.6, "k1": 0.468, "k2": 0.320}
    u = None
    if "airfoils" in vals:
        rows = re.findall(r"\[\s*([^,\[\]]+?)\s*,\s*airfoil_(\w+?)_slice\(\)", vals["airfoils"])
        if rows:
            u = [float(eval(x, {"__builtins__": {}})) for x, _ in rows]
            d["af"] = [gen[n] if n in gen and not os.path.exists(os.path.join(ROOT, "airfoils", n.lower() + ".scad")) else n
                       for _, n in rows]
    num = lambda t: float(eval(t, {"__builtins__": {}}))
    try:
        if "sweep" in vals: d["sweep"] = num(vals["sweep"])
        if "washout" in vals: d["washout"] = num(vals["washout"])
        if "prandtl_twist_k" in vals:
            k = [num(x) for x in vals["prandtl_twist_k"].strip("[] \n").split(",")]; d["k1"], d["k2"] = k[0], k[1]
        if vals.get("load_shape", "[]").strip("[] \n"):
            d["ls"] = [num(x) for x in vals["load_shape"].strip("[] \n").split(",")]
    except Exception as e:
        print(f"(design start: could not read a value: {e})")
    return d, u


def airfoil_tc(name):
    """thickness (% chord) of an airfoil, from its polar table (airfoils/<name>_polar.scad); a designed one: its t"""
    if not isinstance(name, str): return float(name["t"])
    txt = open(os.path.join(ROOT, "airfoils", name.lower() + "_polar.scad")).read()
    return float(re.search(r"_polar\s*\(\)\s*=\s*\[\s*([\d.]+)", txt).group(1))


def evaluate(d):
    key = json.dumps(d, sort_keys=True)
    tag = str(abs(hash(key)))
    scad = os.path.join(TMP, tag + ".scad"); echo = scad[:-5] + ".echo"
    files = {af_name(a): af_files(a) for a in d["af"]}
    incs = "".join(f"include <{fs}>\ninclude <{fp}>\n" for fs, fp in files.values())
    afs = ", ".join(f"[{u:.6f}, airfoil_{n}_slice(), airfoil_{n}_polar(), airfoil_{n}_polar()[1]]" for u, n in zip(U, map(af_name, d["af"])))
    k3 = 1 - d["k1"] - d["k2"]
    open(scad, "w").write(EVAL.format(root=ROOT, design=DESIGN, incs=incs, afs=afs, sweep=d["sweep"], washout=d["washout"],
                                      k1=d["k1"], k2=d["k2"], k3=k3, sms=SM, cls=CLS, xb0=BAY[0], xb1=BAY[1], hmin=HINGE_MIN,
                                      plan=station_tables(d), load=load_line(d)))
    cmd = (["node", os.path.join(ROOT, "web", "cli.mjs"), scad, "-o", echo] if ENGINE == "js" else ["openscad", "-o", echo, scad])
    run(cmd, capture_output=True, cwd=ROOT)
    txt = open(echo).read() if os.path.exists(echo) else ""
    m = re.search(r"OPT ([^\"]+)", txt)
    if not m:
        return None
    r = dict(zip(OUT, [float(x) for x in m.group(1).split()]))
    r["fails"] = [l.split('"')[1][:90] for l in txt.splitlines() if REPORT_FAIL.search(l) and '"' in l]
    r["ok"] = r["ld"] > 0                          # a trim case with the battery in its window and |trim| <= 4 deg
    r["reflex"] = reflex_viol(d)
    # dihedral: smallest with spiral >= 0 and Cl_beta <= -0.02
    g_sp = (r["cnb"]*r["clr"] - r["clb0"]*r["cnr"])/(r["kdh"]*r["cnr"])
    g_rl = (-0.02 - r["clb0"])/r["kdh"]
    r["dihedral"] = max(0.0, g_sp, g_rl) if FIX_DH is None else FIX_DH
    r["clb"] = r["clb0"] + r["dihedral"]*r["kdh"]
    return r


def violation(r, yaw_min):
    """How far an infeasible candidate misses the limits (0 = feasible), each term in units of its typical scale:
    the search can walk an infeasible start towards feasibility instead of seeing a flat -1."""
    if r is None: return 1e9
    yaw = r["cnroll"]/r["phat"] if YAW_PER_ROLL else r["cnroll"]
    terms = [max(0, -r["cnb"])/0.005, max(0, yaw_min - yaw)/0.01, max(0, r["dihedral"] - 5)/2,
             max(0, r["etast"] - 0.5)/0.1, max(0, 0.85 - r["clst"])/0.05,
             max(0, -r["main"]), max(0, -r["rear"]), max(0, -r["servo"]), max(0, -r["hinge"]),
             max(0, r["slope"] - 1)/0.1, max(0, -r["sparclr"]), len(r["fails"]), 0 if r["ok"] else 10, r.get("reflex", 0)/0.1]
    return sum(terms)


def feasible(r, yaw_min):
    if r is None or r["ld"] <= 0: return False, "no trim"
    yaw = r["cnroll"]/r["phat"] if YAW_PER_ROLL else r["cnroll"]       # per rad elevon, or per unit roll rate (p b / 2V)
    checks = [("Cn_beta", r["cnb"] > 0), ("yaw", yaw >= yaw_min), ("dihedral", r["dihedral"] <= 5),
              ("stall", r["etast"] <= 0.5 and r["clst"] >= 0.85), ("main spar", r["main"] >= 0),
              ("rear spar", r["rear"] >= 0), ("servo", r["servo"] >= 0), ("hinge", r["hinge"] >= 0),
              ("battery", r["ok"]), ("planform slope", r["slope"] <= 1), ("spar inside", r["sparclr"] >= 0),
              ("report", not r["fails"]), ("reflex rule", r.get("reflex", 0) <= 1e-9)]
    bad = [n for n, ok in checks if not ok]
    return not bad, ",".join(bad)


def main():
    global FIX_DH, SM, U, DESIGN, HINGE_MIN, BAY, YAW_PER_ROLL, ENGINE, REFLEX_ROOT_MAX, REFLEX_TIP_GAIN, AFGEN_KEYS
    ap = argparse.ArgumentParser()
    ap.add_argument("--airfoils", default="MH60,MH45,MH61,MH62,MH64,HS520,HS522,HS525,HS526,HS3080B,HS3090B,EH2010,EH1590,S5010,S5020,TL54,TL55,TL56,RS004A,RS005A,RS005AW2,SIPKILL1710B,E184,E186,MH49")
    ap.add_argument("--yaw-min", default="-0.025", help="adverse-yaw limit (yaw in a steady roll), or 'start': no worse than the start design")
    ap.add_argument("--rounds", type=int, default=4)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--sweeps", default=None)
    ap.add_argument("--sms", default=None, help="static margins %% to try, e.g. 8,10,12,15,18,20")
    ap.add_argument("--dihedral", type=float, default=None)
    ap.add_argument("--start", default=None, help="design (default: the design's own values), mh60 (MH60 everywhere, sweep 15, "
                    "the default washout), or a best.json of an earlier run")
    ap.add_argument("--design", default="designs/wing1860_fin_motor.scad")
    ap.add_argument("--stations", default=None)
    ap.add_argument("--hinge-min", type=float, default=3.0)
    ap.add_argument("--bay", choices=["hatch", "design", "any"], default="hatch",
                    help="battery centre window: X -125 .. 0, the design's bay, or anywhere (ballast)")
    ap.add_argument("--chord-stations", default="", help="u = s/S list: chord multiplier varied there")
    ap.add_argument("--sweep-stations", default="", help="u list: quarter-chord line moved aft there (root chords)")
    ap.add_argument("--twist-stations", default="", help="u list: twist added there (deg)")
    ap.add_argument("--chord-k", default="0.8,0.88,0.94,1,1.06,1.12,1.2")
    ap.add_argument("--sweep-dx", default="-0.2,-0.12,-0.06,0,0.06,0.12,0.2")
    ap.add_argument("--twist-dt", default="-2,-1,-0.5,0,0.5,1,2")
    ap.add_argument("--engine", choices=["js", "openscad"], default=ENGINE,
                    help="evaluator: the JS engine (web/cli.mjs, needs Node.js; default when node is found) or desktop OpenSCAD")
    ap.add_argument("--moves", default=None, help="variables to vary, in this order (default af,sweep,load,chord,dsw,dtw; "
                    "--prandtl: af,sweep,washout,shape,chord,dsw,dtw)")
    ap.add_argument("--library-airfoils", action="store_true", help="pick the station airfoils from --airfoils (move af) instead of "
                    "designing them (move afgen: thickness, camber, its position and reflex per station, tools/airfoil_gen.py)")
    ap.add_argument("--turbulators", action="store_true", help="afgen also places a turbulator per station (forced transition on "
                    "the upper surface, NeuralFoil xtr_upper, candidates XT_CAND; with its device drag)")
    ap.add_argument("--reflex-root-max", type=float, default=REFLEX_ROOT_MAX, help="largest reflex at the root (%% chord)")
    ap.add_argument("--reflex-tip-gain", type=float, default=REFLEX_TIP_GAIN, help="the tip's reflex at least this much above the root's (%% chord)")
    ap.add_argument("--apply", action="store_true", help="write the result into the design file (values in place, designed "
                    "airfoils as a generated block in it: the design stays self-contained)")
    ap.add_argument("--no-structure", action="store_true", help="with --apply: leave the carbon rods and the hinge stations as they are "
                    "(default: size them for the new wing, tools/optimize_structure.py)")
    ap.add_argument("--af-name", default=None, help="name prefix of the designed airfoils written to airfoils/ (default: from the design)")
    ap.add_argument("--prandtl", action="store_true", help="the washout + Prandtl polynomial twist law instead of the load design")
    ap.add_argument("--load-terms", type=int, default=3, choices=[1, 2, 3], help="load_shape coefficients varied: A3/A1 [, A5/A1 [, A7/A1]]")
    ap.add_argument("--load-start", default=None, help="starting load_shape, e.g. -0.333,0,0 (default: the load of the design's twist)")
    ap.add_argument("--load-bounds", default="-0.3333,0", help="range of A3/A1 (bell -1/3 .. elliptic 0); the search "
                    "picks the load between them (a start outside moves inside)")
    ap.add_argument("--load-steps", default="-0.16,-0.08,-0.04,-0.02,0.02,0.04,0.08,0.16",
                    help="steps tried around the current A3/A1 each round (A5/A1 and up: half of them)")
    ap.add_argument("--yaw-per-roll", action="store_true", help="--yaw-min per unit steady roll rate (p b / 2V) instead of per rad elevon "
                    "(fair between part- and full-span elevons; the default's -0.025 per rad is -0.041 per unit roll rate)")
    a = ap.parse_args(D.with_design_args("optimize_args"))      # the design's optimize_args first, then the command line
    import design_io; design_io.need_controls(a.design)  # noqa: E702
    REFLEX_ROOT_MAX, REFLEX_TIP_GAIN = a.reflex_root_max, a.reflex_tip_gain
    if a.turbulators: AFGEN_KEYS = "rmtpx"
    YAW_PER_ROLL = a.yaw_per_roll
    ENGINE = a.engine
    print(f"evaluator: {'JS engine (web/cli.mjs)' if ENGINE == 'js' else 'desktop OpenSCAD'}", flush=True)
    DESIGN, HINGE_MIN = a.design, a.hinge_min
    if a.stations: U = [float(x) for x in a.stations.split(",")]
    if a.bay == "design": BAY = ("BAY[0]", "BAY[1]")
    if a.bay == "any": BAY = ("-1e9", "1e9")
    FIX_DH = a.dihedral
    if a.sms: SM = [float(x) for x in a.sms.split(",")]
    cand = {"af": a.airfoils.split(","),
            "sweep": [float(x) for x in a.sweeps.split(",")] if a.sweeps else [8, 10, 12, 14, 15, 16, 18, 20, 22, 25],
            "washout": [3, 4, 5, 6, 7, 8, 9, 10, 10.6, 12],
            "shape": [(k1, k2) for k1 in [0.2, 0.35, 0.468, 0.6, 0.8, 1.0] for k2 in [-0.2, 0, 0.16, 0.32, 0.5] if k1 + k2 <= 1.3]}
    flist = lambda t: [float(x) for x in t.split(",") if x.strip()]
    stations = {"chord": flist(a.chord_stations), "dsw": flist(a.sweep_stations), "dtw": flist(a.twist_stations)}
    cand.update({"chord": flist(a.chord_k), "dsw": flist(a.sweep_dx), "dtw": flist(a.twist_dt)})
    neutral = {"chord": 1.0, "dsw": 0.0, "dtw": 0.0}
    if a.start in (None, "design"):              # the design's own airfoils (and stations), sweep, twist law / load
        cur, u = design_start(DESIGN)
        if u and not a.stations: U = u
        if len(cur["af"]) != len(U): cur["af"] = (cur["af"] + [cur["af"][-1]]*len(U))[:len(U)]
    elif a.start == "mh60":
        cur = {"af": ["MH60"]*len(U), "sweep": 15, "washout": 10.6, "k1": 0.468, "k2": 0.320}
    else:
        cur = json.load(open(a.start))
    for v, us in stations.items():      # station values: from --start, else neutral (keys are strings: JSON)
        cur[v] = {**{f"{u:g}": neutral[v] for u in us}, **cur.get(v, {})}
    if a.moves is None:
        a.moves = ("af" if a.library_airfoils else "afgen") + (",sweep,washout,shape,chord,dsw,dtw" if a.prandtl else ",sweep,load,chord,dsw,dtw")
    if "afgen" in a.moves.split(","):           # designed airfoils: each station's library airfoil reshaped (thickness,
        for i, n in enumerate(cur["af"]):        # camber, reflex added: tools/airfoil_gen.py), starting from itself
            if isinstance(n, str): cur["af"][i] = AG.start(n)
        print("start airfoils: " + ", ".join(f"u {u:g}: {af_label(x)}" for u, x in zip(U, cur["af"])), flush=True)
    if "load" in a.moves.split(",") and not cur.get("ls"):
        if a.load_start:
            ls = [float(x) for x in a.load_start.split(",")]
        else:                                     # the load the design's own twist (at the start values) gives,
            r0 = evaluate(cur)                    # corrected once for the fuselage's share (target -> realised)
            ls = [r0[k] for k in ("a3", "a5", "a7")] if r0 else [-1/3, 0, 0]
            ls = (ls + [0.0]*a.load_terms)[:a.load_terms]
            r1 = evaluate(dict(cur, ls=ls)) if r0 else None
            if r1: ls = [x + (r0[k] - r1[k]) for x, k in zip(ls, ("a3", "a5", "a7"))]
        cur["ls"] = [round(x, 4) for x in (ls + [0.0]*a.load_terms)[:a.load_terms]]
    load_steps = [float(x) for x in a.load_steps.split(",")]
    lb = [float(x) for x in a.load_bounds.split(",")]
    if a.sweeps and cur["sweep"] not in cand["sweep"]:
        cur["sweep"] = cand["sweep"][0]
    cache = {}
    def ev(d):
        k = json.dumps(d, sort_keys=True)
        if k not in cache: cache[k] = evaluate(d)
        return cache[k]
    def score(d):
        r = ev(d); ok, why = feasible(r, a.yaw_min)
        # infeasible: below every feasible score, ranked by the size of the violation
        return (r["ld"] if ok else -1 - violation(r, a.yaw_min)), r, why
    def show(tag, d):
        s, r, why = score(d)
        if r is None:
            print(f"{tag}: evaluation failed", flush=True); return
        plan = "".join(f" {v} " + ",".join(f"{u}:{x:g}" for u, x in sorted(d[v].items(), key=lambda q: float(q[0])))
                       for v in ("chord", "dsw", "dtw") if d.get(v))
        print(f"{tag}: L/D {r['ld']:.2f} (SM {r['sm']:.0f} %, CL {r['cl']:.2f}, trim {r['de']:+.1f} deg, e {r['e']:.3f}) "
              f"af {'/'.join(map(af_label, d['af']))} sweep {d['sweep']} "
              + (f"load_shape {d['ls']} (realised A3/A5/A7 {r['a3']:+.3f}/{r['a5']:+.3f}/{r['a7']:+.3f}, LL e {r['llE']:.3f}) " if d.get("ls")
                 else f"washout {d['washout']} k [{d['k1']}, {d['k2']}, {1-d['k1']-d['k2']:.3f}] (load A3/A1 {r['a3']:+.3f}) ")
              + f"{plan} "
              f"area {r['area']/1e4:.2f} dm2, slope {r['slope']:.2f}, spar clearance {r['sparclr']:.2f} mm, "
              f"dihedral {r['dihedral']:.1f}, Clb {r['clb']:.3f}, Cnb {r['cnb']:.4f}, yaw-in-roll {r['cnroll']:.4f} ({r['cnroll']/r['phat']:.4f}/roll rate), "
              f"stall CL {r['clst']:.2f} eta {r['etast']:.2f}, battery X {r['xbatt']:.0f}, AUW {r['auw']:.0f} g "
              f"{'' if s > 0 else '[INFEASIBLE: ' + why + ']'}", flush=True)
    if a.yaw_min == "start":                     # no more adverse yaw than the start design has
        r0 = ev(cur)
        a.yaw_min = (r0["cnroll"]/r0["phat"] if YAW_PER_ROLL else r0["cnroll"]) - 1e-4
        print(f"yaw limit: the start's, {a.yaw_min:.4f}", flush=True)
    else:
        a.yaw_min = float(a.yaw_min)
    show("start", cur)
    best = score(cur)[0]
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        for rnd in range(a.rounds):
            improved = False
            moves = []
            for mv in a.moves.split(","):
                if mv == "af": moves += [("af", i) for i in range(len(U))]
                elif mv == "afgen": moves += [("afgen", (i, k)) for i in range(len(U)) for k in AFGEN_KEYS]
                elif mv in ("chord", "dsw", "dtw"): moves += [(mv, f"{u:g}") for u in stations[mv]]
                elif mv == "load": moves += [("ls", j) for j in range(len(cur.get("ls", [])))]
                else: moves.append((mv, None))
            for var, i in moves:
                trials = []
                if var in ("chord", "dsw", "dtw"):
                    for v in cand[var]:
                        d = json.loads(json.dumps(cur)); d[var][i] = v; trials.append(d)
                elif var == "ls":                 # steps around the current coefficient (higher terms: half)
                    vs = set()
                    for st in load_steps:                # (A3/A1 kept within --load-bounds: bell .. elliptic)
                        v = cur["ls"][i] + st*(1 if i == 0 else 0.5)
                        if i == 0: v = min(lb[1], max(lb[0], v))
                        v = round(v, 4)
                        if v == cur["ls"][i] or v in vs: continue
                        vs.add(v); d = json.loads(json.dumps(cur)); d["ls"][i] = v; trials.append(d)
                    if not trials: continue
                elif var == "afgen":              # one parameter of one station's airfoil, stepped round its value
                    trials = afgen_trials(cur, *i)
                    if not trials: continue
                elif var == "af":
                    for n in cand["af"]:
                        d = json.loads(json.dumps(cur)); d["af"][i] = n; trials.append(d)
                elif var == "shape":
                    for k1, k2 in cand["shape"]:
                        d = dict(cur, af=list(cur["af"]), k1=k1, k2=k2); trials.append(d)
                else:
                    for v in cand[var]:
                        d = dict(cur, af=list(cur["af"])); d[var] = v; trials.append(d)
                res = list(ex.map(score, trials))
                j = max(range(len(trials)), key=lambda k: res[k][0])
                if res[j][0] > best + 1e-3:
                    best, cur, improved = res[j][0], trials[j], True
                    show(f"round {rnd + 1} {var}{'' if i is None else (f' A{2*i + 3}' if var == 'ls' else f' u={U[i[0]]:g} {i[1]}' if var == 'afgen' else ' u=' + (i if isinstance(i, str) else format(U[i], '.2f')))}", cur)
            if not improved:
                break
    show("best", cur)
    json.dump(cur, open(os.path.join(TMP, "best.json"), "w"))
    r = ev(cur)
    vals, designed, lib_afs = result_values(cur, a.af_name, a.apply, r["dihedral"] if r is not None else None)
    if a.apply:
        write_design(DESIGN, vals, designed, lib_afs, "tools/optimize_wing.py --apply")
        if not a.no_structure:                            # the rods and hinges of the new shape
            import optimize_structure
            sys.exit(1 if optimize_structure.structure(DESIGN, apply=True, jobs=a.jobs) else 0)
        return
    print("\ndesign lines (paste into the design, or run with --apply):")
    print("".join(f"include <../airfoils/{n.lower()}.scad>\ninclude <../airfoils/{n.lower()}_polar.scad>\n" for n in sorted(set(lib_afs) | set(designed))), end="")
    for k, v in vals.items():
        print(f"{k} = {v};" + ("   // spanwise load at cl_design (the twist follows; washout / prandtl_twist_k unused)" if k == "load_shape" else ""))


if __name__ == "__main__":
    main()
