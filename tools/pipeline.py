#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""One run for a design: analyse it as it is, optimise and repair it, analyse the result, check that it prints, write the documents.

    current configuration   lifting line, vortex lattice, flutter and hinges of the design as it is      -> report/before/
    optimisation            wing shape (tools/optimize_vlm.py), balance and fit (web/fix.mjs), carbon rods and hinge stations
                            (tools/optimize_structure.py), written into a NEW design file: designs/<name>_opt.scad
    analysis                everything the full report shows, on the new design; every printed part built and checked for vase mode
    documents               the full report with the comparison of before and after, the build instructions: HTML, PDF, one ZIP

The design itself is not changed. Needs Python (requirements.txt) and Node.js only; desktop OpenSCAD, when it is there, adds the
pictures of the assembly and the exploded views. AVL and XFOIL are never called (FW_EXTERNAL=0).

With --cfd the polars of the new design are also computed with OpenFOAM (tools/cfd.py), with --films the turbulent flow at two high angles of
attack is simulated and filmed (tools/cfd_flow.py); both need tools/install_openfoam.py and take 10 to 30 minutes each.

usage: tools/pipeline.py designs/x.scad [--to NAME] [--no-optimise | --keep-shape] [--jobs N] [--rounds 2] [--no-pictures] [--cfd [coarse|medium]] [--films]

Prints the tools' output and, for the server's progress bar, lines "@progress {json}": {pct, phase, phases, running, done, total, left}
(left: seconds, estimated from the times of earlier runs, output/.times.json). The result: output/<new>/report/run.json, <new>_documents.zip.
"""
import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time
import zipfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design_io as D  # noqa: E402

ROOT = D.ROOT
PY = sys.executable
PHASES = ["Current configuration", "Optimisation", "Analysis", "Documents"]
MARK = "// (made by tools/pipeline.py from "                     # in the new design file: ours, may be written again
TIMES = os.path.join(ROOT, "output", ".times.json")
CAM = {"assembly": ("0,0,0,55,0,215,1", 0), "exploded": ("0,0,0,20,0,270,1", 270), "exploded_flap": ("0,0,0,20,0,0,1", 0)}   # (as the Makefile)
DOCS = re.compile(r"\.(html|pdf|png|gif|csv|param|txt)$")


NOTE = re.compile(r"(balance|the wing shape stays as it is): ")


def watch(steps, out):
    """what the new design's user should look at, in plain sentences: strength and flutter below what is required, the balance"""
    txt = lambda f: open(p, encoding="utf-8").read() if os.path.exists(p := os.path.join(out, f)) else ""
    w = []
    for sign, n, gov, req in re.findall(r"^\| structural limit load factor, (\w+) \| \*\*(\S+ g)\*\*[^|]*?governed by ([^|]+?) \| \*\*below\*\* the (\S+ g)", txt("fem.md"), re.M):
        w.append(f"Strength: carries {n}, required are {req} ({sign}); the weakest point: {gov}.")
    a = json.loads(txt("aeroelastic.json") or "{}")
    if a and not a.get("ok", True):
        w.append(f"Flutter, divergence or roll reversal comes too early for the dive speed of {a['vd']:.0f} m/s: see Flutter in the report.")
    note = {s.name: s.note for s in steps if s.note}
    b = note.get("refit") or (note.get("balance") if not any(s.name == "refit" and s.state == "done" for s in steps) else None)
    if b:
        w.append(f"Balance: {b}.")
    sc = json.loads(txt("data.json") or "{}").get("sc")
    if sc:
        import make_report as MR
        w += [s[0].upper() + s[1:] + "." for _, s in MR.balance_flags(sc, txt("vlm.txt"))]
    if "shape" in note:
        w.append(f"Wing shape kept: {note['shape']}.")
    return w


class Step:
    """one tool run: cmd (a list) or a Python function; it starts when every step in needs has ended"""
    def __init__(self, name, title, phase, cmd, needs=(), secs=20, cores=1, must=False, out=None, env=None):
        self.name, self.title, self.phase, self.cmd, self.needs = name, title, phase, cmd, tuple(needs)
        self.secs, self.cores, self.must, self.out, self.env = secs, cores, must, out, env or {}
        self.state, self.t0, self.took, self.proc = "waiting", None, None, None
        self.note = None                             # what the user should know (Runner.say: NOTE)
        self.seen = 0.0                              # the share done the tool itself reported

    def part(self, now):
        """the share done: what the tool reported ("@step 0.4", "(3 of 23)"), or the time against the usual time; it slows down
        near the end instead of standing still"""
        if self.took is not None or self.state == "skipped":
            return 1.0
        if self.t0 is None:
            return 0.0
        t = (now - self.t0)/self.secs
        t = t if t < 0.7 else 0.7 + 0.28*(1 - math.exp(-(t - 0.7)/0.6))
        return max(self.seen, min(t, self.seen + 0.1)) if self.seen else t

    def rest(self, now):
        """seconds left of this step"""
        f = self.part(now)
        if self.t0 is None or f >= 1:
            return self.secs*(1 - f)
        return (now - self.t0)*(1 - f)/f if self.seen > 0.05 or now - self.t0 > 0.7*self.secs else self.secs*(1 - f)


class Runner:
    def __init__(self, steps, cores):
        self.steps, self.cores, self.lock, self.top = {s.name: s for s in steps}, cores, threading.RLock(), 0.0
        try:
            t = json.load(open(TIMES))
        except (OSError, ValueError):
            t = {}
        for s in steps:
            s.secs = max(1.0, t.get(s.name, s.secs))
        self.env = dict(os.environ, PYTHONUNBUFFERED="1", PYTHONUTF8="1", FW_EXTERNAL="0", FW_PROGRESS="1", MPLBACKEND="Agg")

    def say(self, s, line):
        if NOTE.match(line):
            s.note = line.split(": ", 1)[1]
        with self.lock:
            print(f"[{s.name}] {line}", flush=True)

    def work(self, s):
        s.t0, ok = time.time(), False
        try:
            if callable(s.cmd):
                ok = s.cmd(lambda l: self.say(s, l)) is not False
            else:
                out = open(s.out, "w", encoding="utf-8") if s.out else None
                s.proc = subprocess.Popen(s.cmd, cwd=ROOT, env=dict(self.env, **s.env), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                          encoding="utf-8", errors="replace", bufsize=1)
                for line in s.proc.stdout:
                    m = re.match(r"@step ([\d.]+)$", line) or re.search(r"\((\d+) of (\d+)\)$", line.rstrip())
                    if m:
                        s.seen = min(0.98, float(m.group(1))/float(m.group(2) if m.re.groups > 1 else 1))
                    if line.startswith("@step"):
                        continue
                    if out:
                        out.write(line)
                    else:
                        self.say(s, line.rstrip())
                ok = s.proc.wait() == 0
                if out:
                    out.close()
        except Exception as e:                       # (one failed step must not end the run: the report says what is missing)
            self.say(s, f"{type(e).__name__}: {e}")
        s.took = time.time() - s.t0
        s.state = "done" if ok else "failed"
        self.say(s, f"{'finished' if ok else 'FAILED'} after {s.took:.0f} s")

    def progress(self):
        now, S = time.time(), list(self.steps.values())
        total = sum(s.secs for s in S)
        part = lambda s: s.part(now)
        pct = self.top = max(self.top, sum(s.secs*part(s) for s in S)/total*100)      # (never backwards)
        run = [s for s in S if s.state == "running"]
        by = [dict(name=p, pct=round(100*sum(s.secs*part(s) for s in S if s.phase == i)/max(1e-9, sum(s.secs for s in S if s.phase == i))),
                   steps=[dict(title=s.title, state=s.state, secs=round(s.took if s.took is not None else now - s.t0 if s.t0 else 0)) for s in S if s.phase == i])
              for i, p in enumerate(PHASES) if any(s.phase == i for s in S)]
        # what is left: the longest chain of steps, or the work spread over the cores
        left = {}

        def chain(s):
            if s.name not in left:
                left[s.name] = s.rest(now) + max([chain(t) for t in S if s.name in t.needs], default=0)
            return left[s.name]
        rest = max(max((chain(s) for s in S), default=0), sum(s.rest(now)*s.cores for s in S)/self.cores)
        self.phases = by
        p = dict(pct=round(min(99.0, pct), 1), phase=PHASES[min((s.phase for s in run), default=3)], running=[s.title for s in run],
                 done=sum(s.took is not None for s in S), total=len(S), left=round(rest), phases=by)
        with self.lock:
            print("@progress " + json.dumps(p), flush=True)

    def run(self):
        while True:
            S = list(self.steps.values())
            for s in S:
                if s.state == "waiting" and any(self.steps[n].must and self.steps[n].state in ("failed", "skipped") for n in s.needs):
                    s.state = "skipped"
            busy = sum(s.cores for s in S if s.state == "running")
            ready = [s for s in S if s.state == "waiting" and all(self.steps[n].state in ("done", "failed", "skipped") for n in s.needs)]
            for s in sorted(ready, key=lambda s: (s.phase, -s.secs)):
                if busy == 0 or busy + s.cores <= self.cores:
                    s.state = "running"; busy += s.cores
                    threading.Thread(target=self.work, args=(s,), daemon=True).start()
            self.progress()
            if not any(s.state in ("waiting", "running") for s in S):
                break
            t = time.time()
            while time.time() - t < 2 and all(s.state == "running" for s in S if s.took is None and s.t0):
                time.sleep(0.1)
        try:
            t = json.load(open(TIMES))
        except (OSError, ValueError):
            t = {}
        t.update({s.name: round(s.took, 1) for s in self.steps.values() if s.state == "done"})
        json.dump(t, open(TIMES, "w"))


def ours(path):
    """a design file this tool may write: none yet, or one it made"""
    if not os.path.exists(path):
        return True
    with open(path, encoding="utf-8") as f:
        return MARK in f.read()


def new_name(name):
    """x -> x_opt, x_opt -> x_opt2 ...: the first name that is free or was made here"""
    m = re.fullmatch(r"(.*_opt)(\d*)", name)
    stem, k = (m.group(1), int(m.group(2) or 1) + 1) if m else (name[:58] + "_opt", 1)
    while not ours(os.path.join(ROOT, "designs", f"{stem}{k if k > 1 else ''}.scad")):
        k += 1
    return f"{stem}{k if k > 1 else ''}"


def copy_design(src, dst, say):
    """the new design file: a copy of the design, its header renamed"""
    if not ours(dst):
        say(f"{os.path.basename(dst)} exists and was not made by this tool: choose another name (--to)")
        return False
    a, b = (os.path.basename(p)[:-5] for p in (src, dst))
    s = open(src, encoding="utf-8").read().replace(f'Design "{a}"', f'Design "{b}"')
    s = "\n".join(l for l in s.split("\n") if not l.startswith(MARK))
    lines = s.split("\n")
    k = next((i for i, l in enumerate(lines) if not l.startswith("//")), 0)
    lines.insert(k, f"{MARK}{a}.scad, {time.strftime('%Y-%m-%d')}: optimised; the next run on {a} replaces this file)")
    open(dst, "w", encoding="utf-8", newline="\n").write("\n".join(lines))
    say(f"new design: designs/{b}.scad")
    return True


def set_np_shift(design, say):
    """the VLM's neutral point against the lifting line's, as the balance needs it (np_shift)"""
    r = subprocess.run([PY, "tools/vlm_wing.py", design], cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace", env=dict(os.environ, FW_EXTERNAL="0", PYTHONUTF8="1"))
    m = re.search(r"neutral point X \(mm\)\s+([\d.]+)\s+([\d.]+)", r.stdout)
    if not m:
        say("no neutral point from the VLM: np_shift stays"); return False
    sh = float(m.group(2)) - float(m.group(1))
    D.set_values(os.path.join(ROOT, design), {"np_shift": f"{sh:.1f}"}, tag="tools/pipeline.py")
    say(f"np_shift = {sh:.1f} mm (the VLM's neutral point behind the lifting line's)")


def fix(design, say):
    """the balance and the fits (web/fix.mjs: the wizard's repairs), written into the design"""
    r = subprocess.run(["node", "web/fix.mjs", design], cwd=ROOT, capture_output=True, text=True, encoding="utf-8")
    try:
        x = json.loads(r.stdout.strip().splitlines()[-1])
    except (IndexError, ValueError):
        say("the fits could not be checked: " + (r.stderr or r.stdout)[-400:]); return False
    if x["values"]:
        D.set_values(os.path.join(ROOT, design), x["values"], tag="tools/pipeline.py: balance and fit")
    for n in x["notes"] or ["balance and fits: nothing to repair"]:
        say(n)
    for f in x["fails"]:
        say("still open: " + f)
    return True


def report_text(design, path):
    def f(say):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        _, lines = D.evaluate(design, {"a": "1"}, part="report")
        open(path, "w", encoding="utf-8").write("\n".join(l.replace('"', "") for l in lines) + "\n")
    return f


def picture(design, part, path, say):
    cam, rot = CAM[part]
    tree = path[:-4] + ".csg"                         # (evaluated by the JS engine: OpenSCAD only draws it)
    r = subprocess.run(["node", "web/stl.mjs", design, tree, "--csg", part, "--label-rot", str(rot)], cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if r.returncode == 0:
        r = subprocess.run([os.environ.get("OPENSCAD", "openscad"), "--backend=Manifold", "-q", "--render", "--imgsize=2400,1500", "--viewall", "--autocenter", f"--camera={cam}",
                            "--projection=p", "--colorscheme=Tomorrow", "-o", path, tree], cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if os.path.exists(tree):
        os.remove(tree)
    if r.returncode or not os.path.exists(path):
        say((r.stderr or "no picture")[-300:]); return False
    return subprocess.run([PY, "tools/autocrop.py", path], cwd=ROOT).returncode == 0


def documents_zip(out, name, say):
    """the documents (no STLs): the reports as HTML with their pictures, the PDFs, the design file"""
    z = os.path.join(os.path.dirname(out), f"{name}_documents.zip")
    with zipfile.ZipFile(z + ".tmp", "w", zipfile.ZIP_DEFLATED) as f:
        for dp, _, fs in os.walk(out):
            for x in sorted(fs):
                p = os.path.join(dp, x)
                if DOCS.search(x) and not x.startswith("."):
                    f.write(p, f"{name}/" + os.path.relpath(p, out).replace(os.sep, "/"))
        f.write(os.path.join(ROOT, "designs", name + ".scad"), f"{name}/{name}.scad")
    os.replace(z + ".tmp", z)
    say(f"documents: {os.path.relpath(z, ROOT)}")


def plan(design, new, a):
    """the steps of a run on design (designs/x.scad) into the design named new"""
    d1, n0 = f"designs/{new}.scad", os.path.basename(design)[:-5]
    base = os.path.join("output", new); out = os.path.join(base, "report"); stl = os.path.join(base, "check"); bef = os.path.join(out, "before")
    ab = lambda *p: os.path.join(ROOT, *p)
    tool = lambda t, *x: [PY, "-u", os.path.join("tools", t), *x]
    n = a.jobs
    par = max(2, min(n - 2, 10))
    S = [Step("before_line", "Lifting line and masses", 0, tool("plot_analysis.py", design, "--out", bef), secs=10),
         Step("before_report", "Design checks", 0, report_text(design, ab(bef, "report.txt")), secs=2),
         Step("before_vlm", "Vortex lattice: polars, stability", 0, tool("vlm_wing.py", design, "--plot", os.path.join(bef, "vlm_loading.png")), secs=40, out=ab(bef, "vlm.txt")),
         Step("before_flutter", "Flutter and hinges", 0, tool("aeroelastic.py", design, "--out", bef, "--quick"), ["before_vlm"], secs=80)]
    if a.optimise:
        S += [Step("copy", "New design file", 1, lambda say: copy_design(ab(design), ab(d1), say), secs=1, must=True),
              Step("shape", "Wing shape: airfoils, twist, sweep, fins", 1, tool("optimize_vlm.py", "--design", d1, "--apply", "--min-gain", "1", "--no-structure", "--rounds", str(a.rounds), "--jobs", str(par),
                   *[x for x in D.tool_args(design, "optimize_vlm_args")]), ["copy"], secs=300, cores=par),
              Step("balance", "Balance and fits", 1, lambda say: (a.quick or D.is_free(ab(d1)) or set_np_shift(d1, say), fix(d1, say))[1], ["copy" if a.keep_shape else "shape"], secs=60, cores=2),
              Step("structure", "Carbon rods and hinges", 1, tool("optimize_structure.py", d1, "--apply", "--jobs", str(par)), ["balance"], secs=240, cores=par),
              Step("refit", "Balance and fits with the new rods", 1, lambda say: fix(d1, say), ["structure"], secs=10, must=False)]
        if a.keep_shape:
            S = [s for s in S if s.name != "shape"]
        ready = ["refit", "copy"]
    else:
        ready = []
    ev = D.evaluate(design, {"m": "motor", "h": "layer_height"})[0]
    motor, layer = ev["m"], ev["h"] or 0.2           # (the vase check slices at the printer's own layer height: a coarser step finds ledges that are none)
    A = lambda *a_, needs=(), **k: S.append(Step(*a_, needs=[*ready, *needs], **k))
    A("report", "Design report and checks", 2, report_text(d1, ab(stl, "report.txt")), secs=2)
    A("line", "Lifting line and masses", 2, tool("plot_analysis.py", d1, "--out", out), secs=10)
    A("vlm", "Vortex lattice: polars, stability", 2, tool("vlm_wing.py", d1, "--plot", os.path.join(out, "vlm_loading.png")), secs=40, out=ab(out, "vlm.txt"))
    A("parts", "Printed parts", 2, ["node", "web/stl.mjs", d1, stl, "--one-side", "--jobs", str(max(2, min(5, n//2)))], secs=150, cores=max(2, min(5, n//2)))
    A("print", "Vase-mode and size checks of every part", 2, tool("check_parts.py", "--stl", stl, "--design", d1, "--report", os.path.join(stl, "report.txt"), "--out", out, "--step",
      f"{layer:g}", "--one-side", "--jobs", str(max(2, min(8, n//2)))), needs=["parts", "report"], secs=90, cores=max(2, min(8, n//2)))
    A("fem", "Structure (finite elements)", 2, tool("fem_wing.py", d1, "--out", out), needs=["vlm"], secs=330, cores=2)
    A("flutter", "Flutter, divergence, hinges", 2, tool("aeroelastic.py", d1, "--out", out), needs=["vlm"], secs=200, cores=2)
    A("rods", "Carbon rods", 2, tool("spar_opt.py", d1, "--out", out, "--jobs", str(max(2, n//3))), needs=["vlm"], secs=120, cores=max(2, n//3))
    A("holes", "Lightening holes", 2, tool("fem_holes.py", d1, "--out", out), needs=["vlm"], secs=50, cores=2)
    A("robust", "Robustness", 2, tool("robustness.py", d1, "--out", out), needs=["vlm"], secs=100, cores=2)
    if motor:
        A("motor", "Motor, propeller, battery", 2, tool("propulsion.py", d1, "--out", out), needs=["line"], secs=15)
    A("flight", "Flight checks", 2, tool("flight_checks.py", d1, "--out", out), needs=["fem"], secs=120, cores=2)
    A("loaded", "Wing under load", 2, tool("loaded_shape.py", d1, "--out", out), needs=["flutter"], secs=30)
    A("service", "Service loads", 2, tool("service_loads.py", d1, "--out", out), needs=["fem", *(["motor"] if motor else [])], secs=40)
    A("controller", "Flight controller", 2, tool("fc_params.py", d1, "--out", out), needs=["flight", "fem", *(["motor"] if motor else [])], secs=30)
    if getattr(a, "cfd", None) or getattr(a, "films", False):        # OpenFOAM: on the fast cores, one after the other
        import openfoam as OF
        c, on = min(n, OF.cores()), dict(FW_CFD="1")
        if a.cfd:
            A("cfd", "OpenFOAM: polars of the whole aircraft", 2, tool("cfd.py", d1, "--out", out, "--level", a.cfd), needs=["line"], secs=dict(coarse=600, medium=960)[a.cfd], cores=c, env=on)
        if a.films:
            A("films", "OpenFOAM: turbulent flow at high angles", 2, tool("cfd_flow.py", d1, "--out", out), needs=["line", *(["cfd"] if a.cfd else [])], secs=1200, cores=c, env=on)
    # a free-flying design has no control surfaces: the tools that model them stay out; what remains: balance, parts, checks, documents
    free = D.is_free(ab(design))
    if free:
        print("free flying: this run balances, checks and documents the design; the vortex-lattice optimiser, FEM and flutter tools need control surfaces "
              "and are left out (the browser's own optimiser works on it)", flush=True)
        drop = {"before_vlm", "before_flutter", "shape", "structure", "refit", "vlm", "fem", "flutter", "rods", "holes", "robust", "flight", "loaded", "service", "controller"}
        S = [s for s in S if s.name not in drop]
        for s in S:
            s.needs = tuple(dict.fromkeys({"refit": "balance", "shape": "copy"}.get(n, n) for n in s.needs if n not in drop - {"refit", "shape"}))
        ready = ["balance" if n == "refit" else n for n in ready]
    pics = a.pictures and shutil.which(os.environ.get("OPENSCAD", "openscad")) is not None
    for p in [c for c in CAM if not (free and c == "exploded_flap")] if pics else ():
        A("pic_" + p, {"assembly": "Picture: assembly", "exploded": "Picture: exploded view", "exploded_flap": "Picture: flap section"}[p], 2,
          lambda say, p=p: picture(d1, p, ab(out, p + ".png"), say), secs=80, cores=2)
    every = [s.name for s in S]
    S += [Step("build", "Build instructions", 3, tool("build_guide.py", d1, "--out", out, "--stl", stl), [*ready, "parts"], secs=10),
          Step("write", "Full report with before and after", 3, tool("make_report.py", d1, "--out", out, "--stl", stl, "--before", bef, "--before-design", design), [*every, "build"], secs=15),
          Step("html", "HTML", 3, tool("export_report.py", out, "--html"), ["write"], secs=5),
          Step("pdf", "PDF", 3, tool("export_report.py", out, "--pdf"), ["html"], secs=20),
          Step("zip", "Documents to download", 3, lambda say: documents_zip(ab(out), new, say), ["pdf", "html"], secs=2)]
    if a.quick:
        keep = {"before_line", "before_report", "copy", "balance", "report", "line", "parts", "build", "write", "html", "pdf", "zip"}
        S = [s for s in S if s.name in keep]
        for s in S:
            s.needs = tuple(n for n in s.needs if n in keep) or (("copy",) if s.phase >= 1 and s.name != "copy" and a.optimise else ())
            if s.name == "parts":
                s.cmd += ["--parts", "servo_box" if D.evaluate(design, {"p": "servo_place"})[0]["p"] == "wing" else "root"]
    return S, dict(design=n0, new=new, out=out, stl=stl, before=bef)


def clean(info):
    """empty the run's own folders: results of an earlier run must not pass as this one's (the STLs in output/<name>/stl/ stay)"""
    for k in ("before", "stl"):
        shutil.rmtree(os.path.join(ROOT, info[k]), ignore_errors=True)
    out = os.path.join(ROOT, info["out"])
    os.makedirs(out, exist_ok=True)
    for f in os.listdir(out):
        if os.path.isfile(os.path.join(out, f)):
            os.remove(os.path.join(out, f))
    for k in ("before", "stl"):
        os.makedirs(os.path.join(ROOT, info[k]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("design"); ap.add_argument("--to", default=None, help="name of the new design (default: <name>_opt)")
    ap.add_argument("--no-optimise", dest="optimise", action="store_false", help="analyse and document the design as it is")
    ap.add_argument("--keep-shape", action="store_true", help="optimise the carbon rods and the hinges only (and the balance): the wing's shape stays")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 4); ap.add_argument("--rounds", type=int, default=2, help="rounds of the shape search")
    ap.add_argument("--no-pictures", dest="pictures", action="store_false", help="no OpenSCAD pictures")
    ap.add_argument("--cfd", nargs="?", const="coarse", choices=["coarse", "medium"], help="polars of the whole aircraft with OpenFOAM, too (coarse: about 10 min, medium: 15, on 10 fast cores)")
    ap.add_argument("--films", action="store_true", help="simulate and film the turbulent flow at two high angles of attack with OpenFOAM (about 20 min)")
    ap.add_argument("--plan", action="store_true", help="list the steps, run nothing")
    ap.add_argument("--quick", action="store_true", help="for tests: balance only, no vortex lattice, FEM or flutter, one printed part (also FW_QUICK=1)")
    a = ap.parse_args()
    a.quick = a.quick or os.environ.get("FW_QUICK") == "1"
    name = os.path.basename(a.design)[:-5]
    design = f"designs/{name}.scad"
    if not os.path.exists(os.path.join(ROOT, design)):
        sys.exit(f"no {design}")
    new = name if not a.optimise else a.to or new_name(name)
    if not re.fullmatch(r"[A-Za-z0-9][\w-]{0,63}", new) or (a.optimise and new == name):
        sys.exit(f"bad name for the new design: {new}")
    if a.cfd or a.films:
        import openfoam as OF
        os.environ["FW_CFD"] = "1"
        if not (OF.found() and OF.gmsh_found()):
            sys.exit("OpenFOAM is not installed: python tools/install_openfoam.py, or run without --cfd and --films")
    if not shutil.which("node"):
        sys.exit("Node.js is missing: start the server with start_server, it sets it up")
    if a.optimise and not ours(os.path.join(ROOT, "designs", new + ".scad")):
        sys.exit(f"designs/{new}.scad exists and was not made by this tool: rename the design or use --to")
    t0 = time.time()
    steps, info = plan(design, new, a)
    if a.plan:
        for s in steps:
            print(f"{PHASES[s.phase]:24}{s.name:16}{s.title:46}after {', '.join(s.needs) or '-'}")
        return
    clean(info)
    R = Runner(steps, a.jobs)
    R.run()
    out = os.path.join(ROOT, info["out"])
    txt = lambda f: open(p, encoding="utf-8").read() if os.path.exists(p := os.path.join(out, f)) else ""
    bad = [s.title for s in steps if s.state in ("failed", "skipped") and s.name != "print"]
    cmp_ = json.loads(txt("compare.json") or "{}")
    res = dict(design=info["design"], new=new, seconds=round(time.time() - t0), missing=bad, vase="vase: OK" in txt("vase_check.txt") if txt("vase_check.txt") else None, geometry="geometry: OK" in txt("geometry_check.txt") if txt("geometry_check.txt") else None,
               metrics=cmp_.get("metrics", []), polars=json.loads(txt("polars.json") or "{}").get("methods", []),
               films=[dict(file=r["gif"], alpha=r["alpha"]) for r in json.loads(txt("flow.json") or "{}").get("runs", [])], watch=watch(steps, out), documents=f"{new}_documents.zip", html=os.path.exists(os.path.join(out, "report.html")), pdf=os.path.exists(os.path.join(out, "report.pdf")))
    json.dump(res, open(os.path.join(out, "run.json"), "w"), indent=1)
    print("@progress " + json.dumps(dict(pct=100, phase="Done", running=[], done=len(steps), total=len(steps), left=0, phases=R.phases)), flush=True)
    print(f"finished after {res['seconds']/60:.0f} min: output/{new}/report/report.html, output/{new}/{res['documents']}"
          + (f"\nnot available: {', '.join(bad)}" if bad else ""), flush=True)
    sys.exit(0 if res["html"] else 1)


if __name__ == "__main__":
    main()
