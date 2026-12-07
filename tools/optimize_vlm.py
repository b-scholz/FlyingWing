#!/usr/bin/env python3
"""Wing optimiser on the vortex-lattice analysis: airfoil per station, sweep, washout, its spanwise
shape and dihedral, judged by tools/vlm_wing.py instead of the lifting line.

Why: the lifting line of lib/estimate.scad and the VLM disagree on the neutral point and on the elevon
trim (the VLM has the real elevon polars and the camber-line moments); a lifting-line optimum can be
worse in the VLM (e.g. a reflexed airfoil with less washout that needs much more up-elevon).

Objective: the VLM's best trimmed L/D with the CG at --sm % static margin on the VLM neutral point.
Constraints (all from the VLM unless noted):
  * |elevon trim| <= 4 deg at the best L/D
  * stall: first strip at CL >= 0.85, inboard (eta <= 0.5)
  * adverse yaw per unit steady roll rate (yaw in a steady roll / (pb/2V per rad)) no worse than the
    start design's by more than --yaw-tol (relative)
  * Dutch roll damped (glide), spiral not divergent faster than the start design (glide)
  * structure (lifting-line run, tools/optimize_wing.py): spar ends, servo installation, hinge slots
Winglets (designs with winglet = true; tools/vlm_wing.py models them as lifting surfaces): their toe (winglet_toe, + nose
outboard) and cant (winglet_cant, outward from vertical) are variables too (--winglet-toe, --winglet-cant candidates; empty =
fixed): they trade induced drag against the yaw stability, both judged by the VLM.
Search: coordinate descent like tools/optimize_wing.py, the candidates of one variable in parallel.
Each candidate is a temporary design designs/_opt_<hash>.scad (the Makefile ignores designs/_*), removed
afterwards.

usage: tools/optimize_vlm.py --design designs/wing1m_fs.scad --stations 0,0.5,1 [--sm 10] [--jobs 10]
       [--rounds 3] [--airfoils MH60,...] [--hinge-min 1] [--start start.json] [--yaw-tol 0.05]
       [--chord-stations ...] [--sweep-stations ...] [--twist-stations ...] [--chord-k ...] [--sweep-dx ...] [--twist-dt ...]
Planform stations as in tools/optimize_wing.py (a --start from it carries them over); their checks (planform slope,
spars inside the section along the span, report print / fit checks) count as structure.
"""
import argparse, hashlib, json, os, re, subprocess, sys, concurrent.futures as cf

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
        names = sorted(set(d["af"]))
        out += "".join(f"include <../airfoils/{n.lower()}.scad>\ninclude <../airfoils/{n.lower()}_polar.scad>\n" for n in names)
        afs = ",\n  ".join(f"[{u:.6f}, airfoil_{n}_slice(), airfoil_{n}_polar(), airfoil_{n}_polar()[1]]" for u, n in zip(ow.U, d["af"]))
        out += f"airfoils = [\n  {afs}];\n"
    if on("sweep"): out += f"sweep = {d['sweep']};\n"
    if on("washout"): out += f"washout = {d['washout']};\n"
    if on("shape"): out += f"prandtl_twist_k = [{d['k1']}, {d['k2']}, {1 - d['k1'] - d['k2']:.4f}];\n"
    if on("dih"): out += f"dihedral = {d['dih']};\n"
    return out + ow.station_tables(d)


def num(t, pat, i=0):
    m = re.search(pat, t)
    return float(m.groups()[i]) if m else None


def vlm(d):
    txt = design_text(d)
    tag = hashlib.md5(txt.encode()).hexdigest()[:10]
    path = os.path.join(ROOT, "designs", f"_opt_{tag}.scad")
    open(path, "w").write(txt)
    try:
        r = subprocess.run([PY, os.path.join(ROOT, "tools", "vlm_wing.py"), os.path.relpath(path, ROOT), "--sm", str(A.sm), "--no-flap"],
                           capture_output=True, text=True, cwd=ROOT)
    finally:
        os.remove(path)
    t = r.stdout
    best = re.search(r"best trimmed L/D \(CL\)\s+([\d.]+) \(([\d.]+), trim ([-+\d.]+)\)", t)
    if not best:
        return None
    v = dict(ld=float(best.group(1)), cl=float(best.group(2)), trim=float(best.group(3)))
    row = lambda name: [float(x) for x in re.search(re.escape(name) + r"[^\n]*", t).group(0).split()[-2:]]
    v["clda"] = row("Cl_da elevon roll (/rad)")[-1]
    v["clp"] = row("Cl_p roll damping")[-1]
    v["yaw"] = row("yaw in a steady roll (+ proverse)")[-1]
    v["yaw_roll"] = v["yaw"]/(-v["clda"]/v["clp"])
    st = re.search(r"stall: CL / eta \(elevon 0\)\s+[\d.]+ / [\d.]+\s+([\d.]+) / ([\d.]+)", t)
    v["clst"], v["etast"] = float(st.group(1)), float(st.group(2))
    dr = re.findall(r"Dutch roll\s+[-+\d.]+\s+[-+\d.]+i\s+wn\s+[\d.]+ rad/s\s+zeta ([-+\d.]+)", t)
    v["dr_zeta"] = float(dr[0]) if dr else -1                  # first block: the glide at the CG for --sm
    sp = re.search(r"spiral\s+([-+\d.]+)\s+time to (half|double)\s+([\d.]+) s", t)
    v["spiral"] = float(sp.group(1)) if sp else 1              # eigenvalue (< 0 stable)
    v["ln"] = re.search(r"best trimmed L/D[^\n]*", t).group(0)
    cdi = re.search(r"CDi Trefftz / CDp incl\. base\s+([\d.]+) / [\d.]+", t)
    v["cdi"] = float(cdi.group(1)) if cdi else None
    return v


WING_VARS = {"af", "washout", "shape", "sweep", "dih", "stations", "tip"}
REPORT_FAIL = re.compile(r"TOO TALL|DOES NOT FIT|TOO THIN|TOO SMALL|UNSTABLE|\bFAIL")


def report_fails(d):
    """the design report's failed checks of the candidate (JS engine): the structure / fit check when only the winglets vary"""
    txt = design_text(d)
    path = os.path.join(ROOT, "designs", f"_opt_{hashlib.md5(txt.encode()).hexdigest()[:10]}_r.scad")
    open(path, "w").write(txt)
    try:
        r = subprocess.run(["node", os.path.join(ROOT, "web", "cli.mjs"), path, "-D", 'part="none"'], capture_output=True, text=True, cwd=ROOT)
    finally:
        os.remove(path)
    if r.returncode:
        return None
    return [l for l in r.stdout.splitlines() if REPORT_FAIL.search(l)]


def evaluate(d):
    r = vlm(d)
    if r is None:
        return None
    if A.vars != "all" and not (set(A.vars.split(",")) & WING_VARS):
        f = report_fails(d)
        r["struct"] = None if f is None else A.base_fails - len(f)     # no failure the design does not have already
        return r
    s = ow.evaluate({k: d[k] for k in ("af", "sweep", "washout", "k1", "k2", "chord", "dsw", "dtw", "extra") if k in d})
    r["struct"] = None if s is None else min(s["main"], s["rear"], s["servo"], s["hinge"], s["sparclr"], 1 - s["slope"],
                                             -len(s["fails"]))
    return r


def main():
    global A
    ap = argparse.ArgumentParser()
    ap.add_argument("--design", required=True)
    ap.add_argument("--stations", default="0,0.5,1")
    ap.add_argument("--airfoils", default="MH60,MH45,MH61,MH62,MH64,HS520,HS522,HS525,HS526,HS3080B,HS3090B,EH2010,EH1590,S5010,S5020,TL54,TL55,TL56,RS004A,RS005A,RS005AW2,SIPKILL1710B,E184,E186,MH49")
    ap.add_argument("--sm", type=float, default=10)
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
    ap.add_argument("--winglet-cant", default="0,5,10,15,20,25,30,40",
                    help="winglet_cant candidates (deg outward from vertical); only for winglet designs; empty: fixed")
    A = ap.parse_args()
    ow.U = [float(x) for x in A.stations.split(",")]
    ow.DESIGN, ow.HINGE_MIN = A.design, A.hinge_min
    cand = {"af": A.airfoils.split(","), "sweep": [10, 12, 14, 15, 16, 18, 20, 22, 25],
            "washout": [2, 3, 4, 5, 6, 7, 8, 9, 10, 10.6, 11, 12, 13, 14], "dih": [0, 1, 2, 3],
            "shape": [(k1, k2) for k1 in [0.2, 0.35, 0.468, 0.6, 0.8, 1.0] for k2 in [-0.2, 0, 0.16, 0.32, 0.5] if k1 + k2 <= 1.3]}
    cur = json.load(open(A.start)) if A.start else {"af": ["MH60"]*len(ow.U), "sweep": 15, "washout": 10.6, "k1": 0.468, "k2": 0.32, "dih": 0}
    flist = lambda t: [float(x) for x in t.split(",") if x.strip()]
    stations = {"chord": flist(A.chord_stations), "dsw": flist(A.sweep_stations), "dtw": flist(A.twist_stations)}
    cand.update({"chord": flist(A.chord_k), "dsw": flist(A.sweep_dx), "dtw": flist(A.twist_dt)})
    if A.tip_depth:
        cur.setdefault("extra", {})["tip_thickness_scale"] = round(A.tip_depth/ow.airfoil_tc(cur["af"][-1]), 3)
        cand["tip"] = flist(A.tip_scale)
    # winglet toe / cant (the design's own values start the search)
    dtxt = open(os.path.join(ROOT, A.design)).read()
    wl_on = re.search(r"^winglet\s*=\s*true", dtxt, re.M) is not None
    wl_vars = []
    if wl_on:
        # the design's effective values (its include chain decides: a derived design inherits them)
        tmp = os.path.join(ROOT, "designs", "_opt_wl.scad")
        open(tmp, "w").write(f'include <{os.path.basename(A.design)}>\npart = "none";\necho(str("WLV ", [winglet_toe, winglet_cant]));\n')
        try:
            out = subprocess.run(["node", os.path.join(ROOT, "web", "cli.mjs"), tmp], capture_output=True, text=True, cwd=ROOT).stdout
        finally:
            os.remove(tmp)
        wlv = json.loads(re.search(r"WLV (\[[^\]]*\])", out).group(1))
        for v, key, opt, x0 in (("wl_toe", "winglet_toe", A.winglet_toe, wlv[0]), ("wl_cant", "winglet_cant", A.winglet_cant, wlv[1])):
            if not flist(opt):
                continue
            cur.setdefault("extra", {}).setdefault(key, x0)
            cand[v] = flist(opt); wl_vars.append((v, key))
    for v, us in stations.items():      # planform stations (tools/optimize_wing.py): from --start, else neutral
        cur[v] = {**{f"{u:g}": {"chord": 1.0, "dsw": 0.0, "dtw": 0.0}[v] for u in us}, **cur.get(v, {})}
    A.base_fails = len(report_fails(cur) or []) if (A.vars != "all" and not (set(A.vars.split(",")) & WING_VARS)) else 0
    cache = {}

    def ev(d):
        k = json.dumps(d, sort_keys=True)
        if k not in cache:
            cache[k] = evaluate(d)
        return cache[k]
    base = ev(cur)
    if base is None:
        raise SystemExit("start design: VLM failed")
    yaw_lim = base["yaw_roll"]*(1 + A.yaw_tol)

    def feasible(r):
        if r is None: return False, "failed"
        checks = [("trim", abs(r["trim"]) <= 4), ("stall", r["clst"] >= 0.85 and r["etast"] <= 0.5),
                  ("yaw", r["yaw_roll"] >= yaw_lim), ("dutch roll", r["dr_zeta"] > 0),
                  ("spiral", r["spiral"] <= max(0.0, base["spiral"]) + 1e-9), ("structure", r["struct"] is not None and r["struct"] >= 0)]
        bad = [n for n, ok in checks if not ok]
        return not bad, ",".join(bad)

    def violation(r):
        """how far an infeasible candidate misses the limits (scaled terms): ranks infeasible candidates, so an
        infeasible start can be walked towards feasibility"""
        if r is None: return 1e9
        return (max(0, abs(r["trim"]) - 4) + max(0, 0.85 - r["clst"])/0.05 + max(0, r["etast"] - 0.5)/0.1
                + max(0, yaw_lim - r["yaw_roll"])/0.005 + max(0, -r["dr_zeta"])/0.02
                + max(0, r["spiral"] - max(0.0, base["spiral"]))/0.02 + (10 if r["struct"] is None else max(0, -r["struct"])))

    def score(d):
        r = ev(d); ok, why = feasible(r)
        return (r["ld"] if ok else -1 - violation(r)), r, why

    def show(tag, d):
        s, r, why = score(d)
        if r is None:
            print(f"{tag}: failed", flush=True); return
        wing = (f"af {'/'.join(d['af'])} sweep {d['sweep']} washout {d['washout']} k [{d['k1']}, {d['k2']}] dihedral {d['dih']}; "
                if A.vars == "all" or set(A.vars.split(",")) & WING_VARS else "")
        print(f"{tag}: VLM L/D {r['ld']:.2f} (CL {r['cl']:.2f}, trim {r['trim']:+.1f}) {wing}stall CL {r['clst']:.2f} eta {r['etast']:.2f}, "
              f"yaw/roll {r['yaw_roll']:.4f} (limit {yaw_lim:.4f}), Dutch roll zeta {r['dr_zeta']:+.3f}, spiral {r['spiral']:+.3f}, "
              f"structure {r['struct']:.2f}" + (f", CDi {r['cdi']:.5f}" if r.get("cdi") is not None else "") + f"; {ow.station_tables(d).replace(chr(10), ' ')}{'' if s > 0 else ' [INFEASIBLE: ' + why + ']'}", flush=True)
    show("start", cur)
    best = score(cur)[0]
    with cf.ThreadPoolExecutor(A.jobs) as ex:
        for rnd in range(A.rounds):
            improved = False
            allv = ([("af", i) for i in range(len(ow.U))] + [("washout", None), ("shape", None), ("sweep", None), ("dih", None)]
                    + [(v, f"{u:g}") for v in ("chord", "dsw", "dtw") for u in stations[v]]
                    + ([("tip", None)] if A.tip_depth else []) + [(v, None) for v, _ in wl_vars])
            want = None if A.vars == "all" else set(A.vars.split(","))
            for var, i in [(v, i) for v, i in allv if want is None or v in want or (v in ("chord", "dsw", "dtw") and "stations" in want)]:
                if var in ("chord", "dsw", "dtw"):
                    trials = [json.loads(json.dumps(cur)) for _ in cand[var]]
                    for t, x in zip(trials, cand[var]): t[var][i] = x
                elif var == "af":
                    trials = [dict(cur, af=[n if j == i else a for j, a in enumerate(cur["af"])]) for n in cand["af"]]
                    if A.tip_depth and i == len(ow.U) - 1:   # tip airfoil: with the thickness scale that keeps the depth
                        for t in trials:
                            t["extra"] = dict(cur.get("extra", {}), tip_thickness_scale=round(A.tip_depth/ow.airfoil_tc(t["af"][-1]), 3))
                elif var == "tip":
                    trials = [dict(cur, extra=dict(cur.get("extra", {}), tip_thickness_scale=v)) for v in cand["tip"]]
                elif var in ("wl_toe", "wl_cant"):
                    key = dict(wl_vars)[var]
                    trials = [dict(cur, extra=dict(cur.get("extra", {}), **{key: v})) for v in cand[var]]
                elif var == "shape":
                    trials = [dict(cur, af=list(cur["af"]), k1=k1, k2=k2) for k1, k2 in cand["shape"]]
                else:
                    trials = [dict(cur, af=list(cur["af"]), **{var: v}) for v in cand[var]]
                res = list(ex.map(score, trials))
                j = max(range(len(trials)), key=lambda k: res[k][0])
                if res[j][0] > best + 1e-3:
                    best, cur, improved = res[j][0], trials[j], True
                    show(f"round {rnd + 1} {var}{'' if i is None else ' u=' + (i if isinstance(i, str) else format(ow.U[i], '.2f'))}", cur)
            if not improved:
                break
    show("best", cur)
    json.dump(cur, open(os.path.join(ow.TMP, "best_vlm.json"), "w"))


if __name__ == "__main__":
    main()
