#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Airfoil study: L/D, static margin and structural fit for root/tip airfoil pairs.

Each pair runs the design report with the airfoil stations overridden (root u = 0, tip u = 1) and
cm_ac from the polar tables (NeuralFoil), so all pairs are treated the same way.

usage: tools/airfoil_study.py MH60,MH62,...            (each airfoil at root and tip)
       tools/airfoil_study.py - MH64/EH2010,MH60/MH60   (explicit root/tip pairs)
problems: spar (spar end too thin), fit (servo box / arm), battery (CG needs the battery
outside its bay), elevon (touches the face), hinge-el / hinge-wing (slot < 3 mm)
"""
import sys, shutil, subprocess, re, os, concurrent.futures as cf
import fwrun                  # fwrun.run: subprocess.run that reports failed commands
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TMP = os.path.join(os.environ.get("TMPDIR", "/tmp"), "afstudy"); os.makedirs(TMP, exist_ok=True)
AF = sys.argv[1].split(",")
pairs = [p.split("/") for p in sys.argv[2].split(",")] if len(sys.argv) > 2 else [(a, a) for a in AF]
def run(pair):
    r, t = pair
    inc = "".join(f"include <{ROOT}/airfoils/{n.lower()}.scad>\ninclude <{ROOT}/airfoils/{n.lower()}_polar.scad>\n" for n in set(pair))
    scad = os.path.join(TMP, f"{r}_{t}.scad")
    open(scad, "w").write(inc + f"include <{ROOT}/designs/wing1860_fin_motor.scad>\npart = \"report\";\n"
        f"airfoils = [[0, airfoil_{r}_slice(), airfoil_{r}_polar(), airfoil_{r}_polar()[1]],\n"
        f"            [1, airfoil_{t}_slice(), airfoil_{t}_polar(), airfoil_{t}_polar()[1]]];\n"
        f"echo(str(\"STUDY \", ld_at(0.3), \" \", ld_at(0.6), \" \", min([for (i = [0:HS_N-1]) hs_depth(\"elevon\", i)]), \" \", min([for (i = [0:HS_N-1]) hs_depth(\"wing\", i)])));\n")
    # the JS engine (web/cli.mjs, same echo, ~20x faster) when Node.js is installed; FW_ENGINE=openscad: desktop OpenSCAD
    cmd = (["node", os.path.join(ROOT, "web", "cli.mjs"), scad, "-o", scad.replace(".scad", ".echo")]
           if os.environ.get("FW_ENGINE", "js") == "js" and shutil.which("node") else ["openscad", "-o", scad.replace(".scad", ".echo"), scad])
    out = fwrun.run(cmd, capture_output=True, text=True, cwd=ROOT)
    e = open(scad.replace(".scad", ".echo")).read() if os.path.exists(scad.replace(".scad", ".echo")) else ""
    g = lambda pat: (re.search(pat, e) or [None, None])[1]
    st = (re.search(r"STUDY ([-\d.e]+) ([-\d.e]+) ([-\d.e]+) ([-\d.e]+)", e) or [None]*5)
    probs = []
    if "TOO THIN" in e: probs.append("spar")
    if "DOES NOT FIT" in e: probs.append("fit")
    if "OUT OF BAY" in e: probs.append("battery")
    if "TOUCHES" in e: probs.append("elevon")
    try:
        if float(st[3]) < 3: probs.append("hinge-el")
        if float(st[4]) < 3: probs.append("hinge-wing")
    except Exception: probs.append("?")
    return dict(r=r, t=t, ld=g(r"est\. L/D ([\d.]+)"), best=g(r"best L/D ([\d.]+)"), clb=g(r"best L/D [\d.]+ at CL=([\d.]+)"),
                ld03=st[1], ld06=st[2], sm=g(r"static margin ([-\d.]+)"), wo=g(r"alpha0: ([-\d.]+)"),
                auw=g(r"AUW ([\d.]+)"), margin=g(r"highest strip cl/cl_max ([\d.]+)"), probs=",".join(probs) or "ok", err=out.stderr[-200:] if not e else "")
with cf.ThreadPoolExecutor(8) as ex:
    res = list(ex.map(run, pairs))
res.sort(key=lambda d: -float(d["best"] or 0))
f = lambda v, n=2: f"{float(v):.{n}f}" if v not in (None, "") else "-"
W = max(7, max(len(n) for d in res for n in (d["r"], d["t"])) + 1)
print(f"{'root':{W}}{'tip':{W}}{'L/D.44':>7}{'best':>7}{'@CL':>6}{'L/D.3':>7}{'L/D.6':>7}{'SM%':>7}{'washout':>8}{'AUW':>7}{'cl/max':>7}  problems")
for d in res:
    print(f"{d['r']:{W}}{d['t']:{W}}{f(d['ld'])+'':>7}{f(d['best']):>7}{f(d['clb']):>6}{f(d['ld03']):>7}{f(d['ld06']):>7}{f(d['sm'],1):>7}{f(d['wo'],1):>8}{f(d['auw'],0):>7}{f(d['margin']):>7}  {d['probs']} {d['err']}")
