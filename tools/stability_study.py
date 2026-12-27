#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Stability / performance study: vary design parameters one at a time (or as a grid)
and tabulate the lifting-line and stability estimate of lib/estimate.scad.

usage: tools/stability_study.py sweep=5,10,15,20,25 dihedral=-2,0,2,4 washout=6,8,10.6,12,14
       tools/stability_study.py --grid sweep=10,15,20 washout=8,10.6,13
       [--design designs/<name>.scad]
Each value is applied on top of the design (one at a time, others at their design value).
Columns: L/D at cl_design untrimmed (CG at the zero-trim position) and trimmed as built (battery in
its bay, elevon trim from the lifting line) plus the best trimmed L/D over CL, span efficiency e,
static margin at zero trim and as built, the elevon trim as built, Cl_beta (roll), Cn_beta (yaw), yaw in a steady
roll (+ proverse / - adverse), spiral (+ stable), Cm_q, stall CL and its span station.
"""
import itertools, os, re, subprocess, sys, concurrent.futures as cf
import fwrun                  # fwrun.run: subprocess.run that reports failed commands

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TMP = os.path.join(os.environ.get("TMPDIR", "/tmp"), "stabstudy"); os.makedirs(TMP, exist_ok=True)
KEYS = ["LD_EST", "LD_BUILT", "LD_BUILT_BEST[1]", "LL_E", "SM_PCT", "SM_BUILT", "DE_BUILT",
        "ST_CLB", "ST_CNB", "ST_CN_ROLL", "ST_SPIRAL", "ST_CMQ", "CL_STALL", "ETA_STALL"]
HEAD = ["L/D0", "L/Dtr", "bestTr", "e", "SM0%", "SMb%", "trim", "Clb", "Cnb", "CnRoll", "spiral", "Cmq", "CLst", "eta"]


def run(design, over):
    tag = "_".join(f"{k}{v}" for k, v in over) or "base"
    scad = os.path.join(TMP, re.sub(r"[^\w.-]", "_", tag) + ".scad")
    open(scad, "w").write(f"include <{os.path.join(ROOT, design)}>\npart = \"none\";\n"
                          + "".join(f"{k} = {v};\n" for k, v in over)
                          + "echo(str(\"STAB \", " + ", \" \", ".join(KEYS) + "));\n")
    echo = scad.replace(".scad", ".echo")
    fwrun.run(["openscad", "-o", echo, scad], capture_output=True, cwd=ROOT)
    m = re.search(r"STAB ([^\"]+)", open(echo).read()) if os.path.exists(echo) else None
    return over, ([float(x) for x in m.group(1).split()] if m else None)


def main():
    args = sys.argv[1:]; design = "designs/wing1860_fin_motor.scad"; grid = False
    if "--design" in args:
        i = args.index("--design"); design = args[i + 1]; del args[i:i + 2]
    if "--grid" in args:
        args.remove("--grid"); grid = True
    params = [(a.split("=")[0], a.split("=")[1].split(",")) for a in args]
    if grid:
        cases = [list(zip([p[0] for p in params], vs)) for vs in itertools.product(*[p[1] for p in params])]
    else:
        cases = [[]] + [[(k, v)] for k, vals in params for v in vals]
    with cf.ThreadPoolExecutor(8) as ex:
        res = list(ex.map(lambda o: run(design, o), cases))
    w = max(12, max(len(", ".join(f"{k}={v}" for k, v in o)) for o, _ in res) + 2)
    print(f"{'case':{w}}" + "".join(f"{h:>8}" for h in HEAD))
    for o, r in res:
        name = ", ".join(f"{k}={v}" for k, v in o) or "design"
        if r is None:
            print(f"{name:{w}}  (failed)"); continue
        fmt = [f"{r[0]:8.2f}", f"{r[1]:8.2f}", f"{r[2]:8.2f}", f"{r[3]:8.3f}", f"{r[4]:8.1f}", f"{r[5]:8.1f}",
               f"{r[6]:8.2f}", f"{r[7]:8.4f}", f"{r[8]:8.4f}", f"{r[9]:8.4f}", f"{r[10]*1e6:8.2f}", f"{r[11]:8.2f}",
               f"{r[12]:8.2f}", f"{r[13]:8.2f}"]
        print(f"{name:{w}}" + "".join(fmt))
    print("trim: elevon deg at the as-built CG (+ TE down); spiral x 1e6; CnRoll per rad elevon")


if __name__ == "__main__":
    main()
