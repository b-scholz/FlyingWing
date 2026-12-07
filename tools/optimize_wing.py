#!/usr/bin/env python3
"""Wing optimiser: airfoil per section boundary, sweep, washout and its spanwise shape, and (optional) the
planform station by station - chord, quarter-chord line (a curved, bird-like sweep) and twist at chosen span
stations, blended C1 between them (the design's chord_stations / sweep_stations / twist_stations);
dihedral follows from the spiral / roll requirements.

Objective: the best trimmed glide ratio (lifting line + polars, lib/estimate.scad) over
CL 0.36..0.60, with the CG placed for a static margin of 8, 10, 12 or 15 % (whichever is best).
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
                              [--chord-k ...] [--sweep-dx ...] [--twist-dt ...] [--moves af,sweep,washout,shape,chord,dsw,dtw]
--design: the design to optimise (default designs/wing1_8_default.scad); --stations: airfoil stations as fractions of the
panel span (default: the default design's root face, three joints and tip); --hinge-min: smallest hinge slot depth
(mm); --bay design: the battery must sit in the design's own bay (BAY) instead of anywhere in X -125 .. 0; --bay any:
no battery window (a design trimmed with ballast).
--dihedral fixes the dihedral (the VLM modes favour 0: dihedral erodes the Dutch-roll damping) instead of
the smallest value for a neutral static spiral; --sweeps restricts the sweep candidates.
"""
import argparse, json, os, re, shutil, subprocess, concurrent.futures as cf

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TMP = os.path.join(os.environ.get("TMPDIR", "/tmp"), "wingopt"); os.makedirs(TMP, exist_ok=True)
U = [0, 225/850, 450/850, 675/850, 1]          # airfoil stations (default: root face, joints, tip of the default design)
DESIGN = "designs/wing1_8_default.scad"
YAW_PER_ROLL = False
HINGE_MIN = 3.0
BAY = ("-125", "0")                             # battery centre window (OpenSCAD expressions)
SM = [8, 10, 12, 15]
CLS = [0.36, 0.40, 0.44, 0.48, 0.52, 0.56, 0.60]
OUT = ["ld", "sm", "cl", "de", "e", "clb0", "kdh", "cnb", "cnr", "clr", "cnroll", "clst", "etast",
       "main", "rear", "servo", "hinge", "xbatt", "np", "cg", "mac", "auw", "phat", "slope", "sparclr", "area"]
REPORT_FAIL = re.compile(r"TOO TALL|DOES NOT FIT|TOO THIN|TOO SMALL|TOO STEEP")

EVAL = """
include <{root}/{design}>
{incs}
part = "none";
airfoils = [{afs}];
sweep = {sweep}; washout = {washout}; prandtl_twist_k = [{k1}, {k2}, {k3}];
{plan}
cases = [for (sm = {sms}, c = {cls}) let(cg = NP - sm/100*MAC, t = ll_trim(c, cg)) [ld_trim(c, cg), sm, c, t[1]*180/PI, ll_e_trim(c, cg), cg]];
ok = [for (q = cases) let(xb = (q[5]*AUW - MX)/battery_mass) if (abs(q[3]) <= 4 && xb >= {xb0} && xb <= {xb1}) q];
best = len(ok) == 0 ? [0, 0, 0, 0, 0, NP] : let(m = max([for (q = ok) q[0]])) [for (q = ok) if (q[0] == m) q][0];
kdh = -(2*LL_A2*PI/180/(ST_S*ST_B))*ll_int(function(q) q[0] >= bw ? q[2]*q[0] : 0);
sp = function(i) let(se = spar_end_s(i), od = 2*(tube_r([main_spar_d, rear_spar_d][i]) + slit_w/2 + line_width))
       thick(spar_chord_f(i, se), se) - (od + 2*line_width + 0.5);
servo = FS_PR ? min(min(fp_case_fit(), fp_arm_fit(), fp_crank_fit(), fp_rod_fit(), fp_push_fit()) - 0.2, fp_servo_gap() - 1, fp_joiner_gap() - 1)
      : FS ? min(min(fs_case_fit(), fs_arm_fit(), fs_rod_fit()) - 0.2, fs_mid_gap() - 1, fs_joiner_gap() - 0.5)
      : min(min(sv_box_fit(), sv_arm_fit()) - 0.2, sv_scr_fit() - 0.5, SV_HMIN - (SV_TRAY + servo_tray_t + 0.3));
hinge = min(concat([for (i = [0:HS_N-1]) hs_depth("elevon", i)], [for (i = [0:HS_N-1]) hs_depth("wing", i)])) - {hmin};
xb = (best[5]*AUW - MX)/battery_mass;
echo(str("OPT ", best[0], " ", best[1], " ", best[2], " ", best[3], " ", best[4], " ", ST_CLB_SW, " ", kdh, " ", ST_CNB, " ",
         ST_CNR, " ", ST_CLR, " ", ST_CN_ROLL, " ", CL_STALL, " ", ETA_STALL, " ", sp(0), " ", sp(1), " ", servo, " ",
         hinge, " ", xb, " ", NP, " ", best[5], " ", MAC, " ", AUW, " ", ST_PHAT, " ", max(PF_SLOPE), " ", min(SPAR_CLR), " ", AREA));
"""


FIX_DH = None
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
        out += f"{k} = {v:g};\n"
    return out


def airfoil_tc(name):
    """thickness (% chord) of an airfoil, from its polar table (airfoils/<name>_polar.scad)"""
    txt = open(os.path.join(ROOT, "airfoils", name.lower() + "_polar.scad")).read()
    return float(re.search(r"_polar\s*\(\)\s*=\s*\[\s*([\d.]+)", txt).group(1))


def evaluate(d):
    key = json.dumps(d, sort_keys=True)
    tag = str(abs(hash(key)))
    scad = os.path.join(TMP, tag + ".scad"); echo = scad[:-5] + ".echo"
    names = sorted(set(d["af"]))
    incs = "".join(f"include <{ROOT}/airfoils/{n.lower()}.scad>\ninclude <{ROOT}/airfoils/{n.lower()}_polar.scad>\n" for n in names)
    afs = ", ".join(f"[{u:.6f}, airfoil_{n}_slice(), airfoil_{n}_polar(), airfoil_{n}_polar()[1]]" for u, n in zip(U, d["af"]))
    k3 = 1 - d["k1"] - d["k2"]
    open(scad, "w").write(EVAL.format(root=ROOT, design=DESIGN, incs=incs, afs=afs, sweep=d["sweep"], washout=d["washout"],
                                      k1=d["k1"], k2=d["k2"], k3=k3, sms=SM, cls=CLS, xb0=BAY[0], xb1=BAY[1], hmin=HINGE_MIN,
                                      plan=station_tables(d)))
    cmd = (["node", os.path.join(ROOT, "web", "cli.mjs"), scad, "-o", echo] if ENGINE == "js" else ["openscad", "-o", echo, scad])
    subprocess.run(cmd, capture_output=True, cwd=ROOT)
    txt = open(echo).read() if os.path.exists(echo) else ""
    m = re.search(r"OPT ([^\"]+)", txt)
    if not m:
        return None
    r = dict(zip(OUT, [float(x) for x in m.group(1).split()]))
    r["fails"] = [l.split('"')[1][:90] for l in txt.splitlines() if REPORT_FAIL.search(l) and '"' in l]
    r["ok"] = r["ld"] > 0                          # a trim case with the battery in its window and |trim| <= 4 deg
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
             max(0, r["slope"] - 1)/0.1, max(0, -r["sparclr"]), len(r["fails"]), 0 if r["ok"] else 10]
    return sum(terms)


def feasible(r, yaw_min):
    if r is None or r["ld"] <= 0: return False, "no trim"
    yaw = r["cnroll"]/r["phat"] if YAW_PER_ROLL else r["cnroll"]       # per rad elevon, or per unit roll rate (p b / 2V)
    checks = [("Cn_beta", r["cnb"] > 0), ("yaw", yaw >= yaw_min), ("dihedral", r["dihedral"] <= 5),
              ("stall", r["etast"] <= 0.5 and r["clst"] >= 0.85), ("main spar", r["main"] >= 0),
              ("rear spar", r["rear"] >= 0), ("servo", r["servo"] >= 0), ("hinge", r["hinge"] >= 0),
              ("battery", r["ok"]), ("planform slope", r["slope"] <= 1), ("spar inside", r["sparclr"] >= 0),
              ("report", not r["fails"])]
    bad = [n for n, ok in checks if not ok]
    return not bad, ",".join(bad)


def main():
    global FIX_DH, SM, U, DESIGN, HINGE_MIN, BAY, YAW_PER_ROLL, ENGINE
    ap = argparse.ArgumentParser()
    ap.add_argument("--airfoils", default="MH60,MH45,MH61,MH62,MH64,HS520,HS522,HS525,HS526,HS3080B,HS3090B,EH2010,EH1590,S5010,S5020,TL54,TL55,TL56,RS004A,RS005A,RS005AW2,SIPKILL1710B,E184,E186,MH49")
    ap.add_argument("--yaw-min", type=float, default=-0.025)
    ap.add_argument("--rounds", type=int, default=4)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--sweeps", default=None)
    ap.add_argument("--sms", default=None, help="static margins %% to try, e.g. 8,10,12,15,18,20")
    ap.add_argument("--dihedral", type=float, default=None)
    ap.add_argument("--start", default=None)
    ap.add_argument("--design", default="designs/wing1_8_default.scad")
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
    ap.add_argument("--moves", default="af,sweep,washout,shape,chord,dsw,dtw", help="variables to vary, in this order")
    ap.add_argument("--yaw-per-roll", action="store_true", help="--yaw-min per unit steady roll rate (p b / 2V) instead of per rad elevon "
                    "(fair between part- and full-span elevons; the default's -0.025 per rad is -0.041 per unit roll rate)")
    a = ap.parse_args()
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
    cur = json.load(open(a.start)) if a.start else {"af": ["MH60"]*len(U), "sweep": 15, "washout": 10.6, "k1": 0.468, "k2": 0.320}
    for v, us in stations.items():      # station values: from --start, else neutral (keys are strings: JSON)
        cur[v] = {**{f"{u:g}": neutral[v] for u in us}, **cur.get(v, {})}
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
              f"af {'/'.join(d['af'])} sweep {d['sweep']} washout {d['washout']} k [{d['k1']}, {d['k2']}, {1-d['k1']-d['k2']:.3f}]{plan} "
              f"area {r['area']/1e4:.2f} dm2, slope {r['slope']:.2f}, spar clearance {r['sparclr']:.2f} mm, "
              f"dihedral {r['dihedral']:.1f}, Clb {r['clb']:.3f}, Cnb {r['cnb']:.4f}, yaw-in-roll {r['cnroll']:.4f} ({r['cnroll']/r['phat']:.4f}/roll rate), "
              f"stall CL {r['clst']:.2f} eta {r['etast']:.2f}, battery X {r['xbatt']:.0f}, AUW {r['auw']:.0f} g "
              f"{'' if s > 0 else '[INFEASIBLE: ' + why + ']'}", flush=True)
    show("start", cur)
    best = score(cur)[0]
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        for rnd in range(a.rounds):
            improved = False
            moves = []
            for mv in a.moves.split(","):
                if mv == "af": moves += [("af", i) for i in range(len(U))]
                elif mv in ("chord", "dsw", "dtw"): moves += [(mv, f"{u:g}") for u in stations[mv]]
                else: moves.append((mv, None))
            for var, i in moves:
                trials = []
                if var in ("chord", "dsw", "dtw"):
                    for v in cand[var]:
                        d = json.loads(json.dumps(cur)); d[var][i] = v; trials.append(d)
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
                    show(f"round {rnd + 1} {var}{'' if i is None else ' u=' + (i if isinstance(i, str) else format(U[i], '.2f'))}", cur)
            if not improved:
                break
    show("best", cur)
    json.dump(cur, open(os.path.join(TMP, "best.json"), "w"))
    r = ev(cur)
    print("\ndesign lines (paste into the design; airfoils need their includes):")
    print("airfoils = [\n" + ",\n".join(f"  [{u:g}, airfoil_{n}_slice(), airfoil_{n}_polar(), airfoil_{n}_polar()[1]]" for u, n in zip(U, cur["af"])) + "];")
    print(f"sweep = {cur['sweep']};\nwashout = {cur['washout']};\nprandtl_twist_k = [{cur['k1']}, {cur['k2']}, {1 - cur['k1'] - cur['k2']:.4f}];")
    if r is not None: print(f"dihedral = {r['dihedral']:.1f};")
    print(station_tables(cur), end="")


if __name__ == "__main__":
    main()
