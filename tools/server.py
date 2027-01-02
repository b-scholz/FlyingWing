#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Local server for the browser designer: the web app (web/dist/flyingwing.html) drives the repository's tools
over a small JSON / HTTP protocol: one run analyses a design, optimises it into a new one, checks that it prints and writes the documents. A design is
one file (designs/<name>.scad, its options included); everything else is derived from it into output/<name>/.

    python tools/server.py [--port 8765] [--host 127.0.0.1] [--workers 1]      (start_server.bat / .command / .sh, make serve)

then open http://localhost:8765/ (the designer, served by this server) - or the flyingwing.html file itself: it finds
the server on localhost:8765.

Protocol (JSON bodies; errors: {"error": text} with a 4xx / 5xx status)

  GET  /api/info                      server version, tools found (openscad, node, python), tasks, designs
  GET  /api/files                     {path: text} of lib/, designs/, airfoils/ *.scad (the engine's sources)
  GET  /api/designs                   [{name, title, mtime, outputs: {report, build, stl}}]
  GET  /api/designs/<name>            {name, text, mtime}
  PUT  /api/designs/<name>            {text, overwrite?: bool} -> {name, mtime}; an existing file needs overwrite
  POST /api/jobs                      {design, task, args?: [str], apply?: bool} -> {id, ...job}
  GET  /api/jobs                      [job] (newest first; without the log)
  GET  /api/jobs/<id>?since=<n>       job with log lines n.. : {id, design, task, cmd, state (queued | running | done |
                                      failed | cancelled), rc, created, started, ended, log, next, design_changed};
                                      task run: also progress {pct, phase, phases, running, done, total, left (s)},
                                      new (the new design's name) and, at the end, result (report/run.json)
  POST /api/jobs/<id>/cancel          stops a queued / running job
  GET  /api/outputs/<name>            [{path, size, mtime}] under output/<name>/ (report/, stl/)
  GET  /out/<name>/<path>             a file of output/<name>/ (report.html and its images, build.html, *.md, *.stl ...)

Task run: tools/pipeline.py, the page's Run button (args: --no-optimise, --keep-shape, --to NAME, --rounds N, --no-pictures, --cfd [coarse|medium], --films). It needs only
Python and Node.js; its documents are in output/<new>/report/ and in output/<new>/<new>_documents.zip.
Single tasks: report-txt, stl, check, report, all, build-guide, renders, vlm, fem, propulsion (make targets with
DESIGN=designs/<name>.scad), optimize, optimize-vlm (the optimisers with the design's optimize_args first; args are
added, apply=true writes the result into the design file). Jobs run one at a time per worker (--workers); make
itself runs in parallel (-j, the CPU count).

Safety: listens on 127.0.0.1 only (unless --host); answers only requests whose Host is that address (no DNS
rebinding) and, for cross-origin calls, only the origins of the designer (file:// = "null", localhost pages);
writes only designs/<name>.scad (name: letters, digits, _ -) and runs only the tasks above (no shell).
"""
import argparse
import json
import mimetypes
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import uuid
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlparse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import openfoam as OF  # noqa: E402
from design_io import title_of as design_title  # noqa: E402
from pipeline import new_name  # noqa: E402

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
VERSION = 2
NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")
ARG_RE = re.compile(r"^[A-Za-z0-9_.,:=+\-/ ]{1,200}$")
PY = sys.executable
NPROC = os.cpu_count() or 2
MAKE_TASKS = {"report-txt": "the OpenSCAD design report (report.txt)", "stl": "every printable part (STL) + report.txt",
              "check": "geometry and vase-mode checks of the STLs", "report": "the full report folder (README.md, HTML, PDF)",
              "all": "STLs + report + checks", "build-guide": "the build instructions (build.md)",
              "renders": "assembly and exploded-view renders", "vlm": "vortex-lattice analysis", "fem": "structural analysis",
              "propulsion": "motor / prop / battery selection", "avl": "AVL check: spiral, Dutch roll, tip stall (avl.md)",
              "xfoil": "XFOIL check of the NeuralFoil polars (xfoil.md)",
              "cfd": "polars of the whole aircraft with OpenFOAM, 15 minutes or so (cfd.md)",
              "robustness": "robustness to CG, twist, Re and Ncrit errors (robustness.md)",
              "loaded": "loaded shape (elastic twist, flexible NP) and body-freedom flutter (loaded.md)"}
TOOL_TASKS = {"run": ("tools/pipeline.py", "analyse, optimise, analyse the new design, check the parts, write the documents", "positional"),
              "optimize": ("tools/optimize_wing.py", "lifting-line optimiser (designed airfoils, spanwise load, planform)"),
              "optimize-vlm": ("tools/optimize_vlm.py", "vortex-lattice optimiser (multi-point, camber flaps, designed airfoils)"),
              "optimize-structure": ("tools/optimize_structure.py", "carbon rods and hinge stations: apply writes them", "positional"),
              "loaded-shape": ("tools/loaded_shape.py", "loaded shape: apply writes elastic_twist and np_flex", "positional"),
              "sweep-corr": ("tools/sweep_correct.py", "sweep load correction of the lifting line: apply writes sweep_corr", "positional")}
LOG_MAX = 50000


def read_text(p):
    with open(p, encoding="utf-8") as f:
        return f.read()


def make_python():
    """the Python for make: on Windows relative and with /, as its shell needs it"""
    return os.path.relpath(PY, ROOT).replace("\\", "/") if os.name == "nt" and PY.lower().startswith(ROOT.lower() + os.sep) else PY


def design_path(name):
    return os.path.join(ROOT, "designs", name + ".scad")


def missing_includes(text):
    """the files a design in designs/ includes that are not in this project folder"""
    base = os.path.join(ROOT, "designs")
    return [os.path.basename(f) for f in re.findall(r"^[ \t]*(?:include|use)[ \t]*<([^>\n]+)>", text, re.M)
            if not os.path.exists(os.path.join(base, f))]


class Job:
    def __init__(self, design, task, args, apply):
        self.id = uuid.uuid4().hex[:10]
        self.design, self.task, self.args, self.apply = design, task, args, apply
        self.state, self.rc = "queued", None
        self.created, self.started, self.ended = time.time(), None, None
        self.log, self.proc, self.lock = [], None, threading.Lock()
        self.cancelled = False
        self.mtime0 = None
        self.progress, self.new = None, None
        if task == "run":
            self.new = design if "--no-optimise" in args else args[args.index("--to") + 1] if "--to" in args[:-1] else new_name(design)
        self.cmd = self.command()

    def command(self):
        d = f"designs/{self.design}.scad"
        if self.task in MAKE_TASKS:
            extra = []
            if self.task == "propulsion" and self.args:
                extra = ["PROP_ARGS=" + " ".join(self.args + (["--apply"] if self.apply else []))]
            elif self.task == "propulsion" and self.apply:
                extra = ["PROP_ARGS=--apply"]
            return ["make", f"-j{NPROC}", "--no-print-directory", self.task, f"DESIGN={d}", f"PY={make_python()}"] + extra
        script, _, *how = TOOL_TASKS[self.task]
        dd = [d] if how and how[0] == "positional" else ["--design", d]
        return [PY, "-u", os.path.join(ROOT, script)] + dd + self.args + (["--apply"] if self.apply and self.task != "run" else [])

    def add(self, line):
        if self.task == "run" and line.startswith("@progress "):
            try:
                self.progress = json.loads(line[10:])
            except ValueError:
                pass
            return
        with self.lock:
            self.log.append(line.rstrip("\n"))
            if len(self.log) > LOG_MAX:
                del self.log[:len(self.log) - LOG_MAX]

    def view(self, since=None):
        p = design_path(self.design)
        changed = self.mtime0 is not None and os.path.exists(p) and os.path.getmtime(p) != self.mtime0
        v = dict(id=self.id, design=self.design, task=self.task, args=self.args, apply=self.apply, cmd=self.cmd,
                 state=self.state, rc=self.rc, created=self.created, started=self.started, ended=self.ended,
                 design_changed=changed, lines=len(self.log))
        if self.task == "run":
            v.update(progress=self.progress, new=self.new)
            if self.state == "done":
                try:
                    v["result"] = json.loads(read_text(os.path.join(ROOT, "output", self.new, "report", "run.json")))
                except (OSError, ValueError):
                    v["result"] = None
        if since is not None:
            with self.lock:
                v["log"] = self.log[since:]
                v["next"] = len(self.log)
        return v

    def run(self):
        if self.cancelled:
            return
        self.state, self.started = "running", time.time()
        p = design_path(self.design)
        self.mtime0 = os.path.getmtime(p) if os.path.exists(p) else None
        self.add(f"$ {' '.join(self.cmd)}")
        env = dict(os.environ, PYTHONUNBUFFERED="1", PYTHONUTF8="1")
        try:
            self.proc = subprocess.Popen(self.cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                         encoding="utf-8", errors="replace", bufsize=1, env=env, start_new_session=True)
            for line in self.proc.stdout:
                self.add(line)
            self.rc = self.proc.wait()
        except FileNotFoundError as e:
            self.add(f"cannot run {self.cmd[0]}: {e}"); self.rc = 127
            if self.cmd[0] == "make":
                self.add("this task needs GNU make" + (": run the server in WSL (see the README)" if os.name == "nt" else ""))
        self.ended = time.time()
        self.state = "cancelled" if self.cancelled else "done" if self.rc == 0 else "failed"
        self.add(f"[{self.state}, exit {self.rc}, {self.ended - self.started:.0f} s]")

    def cancel(self):
        self.cancelled = True
        if self.proc and self.proc.poll() is None:
            if os.name == "nt":                                    # (with its child processes)
                subprocess.run(["taskkill", "/T", "/F", "/PID", str(self.proc.pid)], capture_output=True)
                return
            try:
                os.killpg(self.proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        elif self.state == "queued":
            self.state = "cancelled"


class Jobs:
    def __init__(self, workers):
        self.jobs, self.order, self.cv = {}, [], threading.Condition()
        self.queue = []
        for _ in range(workers):
            threading.Thread(target=self.worker, daemon=True).start()

    def submit(self, job):
        with self.cv:
            self.jobs[job.id] = job; self.order.insert(0, job.id); self.queue.append(job)
            self.cv.notify()
        return job

    def worker(self):
        while True:
            with self.cv:
                while not self.queue:
                    self.cv.wait()
                # the first queued job whose design has no running job (one job per design at a time)
                busy = {j.design for j in self.jobs.values() if j.state == "running"}
                job = next((j for j in self.queue if j.design not in busy), None)
                if job is None:
                    self.cv.wait(1.0); continue
                self.queue.remove(job)
            job.run()
            with self.cv:
                self.cv.notify_all()


def tools_found():
    return {"openscad": shutil.which(os.environ.get("OPENSCAD", "openscad")) is not None, "node": shutil.which("node") is not None,
            "openfoam": bool(OF.found() and OF.gmsh_found()), "make": shutil.which("make") is not None, "python": sys.version.split()[0],
            "web": os.path.exists(os.path.join(ROOT, "web", "dist", "flyingwing.html"))}


def designs_list():
    out = []
    for f in sorted(os.listdir(os.path.join(ROOT, "designs"))):
        if not f.endswith(".scad") or f.startswith("_"):
            continue
        n = f[:-5]; p = design_path(n)
        o = os.path.join(ROOT, "output", n)
        out.append(dict(name=n, title=design_title(read_text(p)), mtime=os.path.getmtime(p),
                        outputs={"report": os.path.exists(os.path.join(o, "report", "report.html")),
                                 "readme": os.path.exists(os.path.join(o, "report", "README.md")),
                                 "build": os.path.exists(os.path.join(o, "report", "build.md")),
                                 "build_html": os.path.exists(os.path.join(o, "report", "build.html")),
                                 "pdf": os.path.exists(os.path.join(o, "report", "report.pdf")),
                                 "documents": os.path.exists(os.path.join(o, n + "_documents.zip")),
                                 "stl": os.path.isdir(os.path.join(o, "stl"))}))
    return out


def repo_files():
    files = {}
    for d in ("lib", "designs", "airfoils"):
        for f in sorted(os.listdir(os.path.join(ROOT, d))):
            if f.endswith(".scad") and not f.startswith("_"):
                files[f"{d}/{f}"] = read_text(os.path.join(ROOT, d, f))
    return files


def make_handler(jobs, allowed_hosts):
    class H(BaseHTTPRequestHandler):
        server_version = f"FlyingWing/{VERSION}"

        def log_message(self, fmt, *a):
            if os.environ.get("FW_SERVER_LOG"):
                super().log_message(fmt, *a)

        # ---- helpers
        def origin_ok(self):
            o = self.headers.get("Origin")
            if o is None or o == "null":
                return True
            return re.match(r"^https?://(localhost|127\.0\.0\.1|\[::1\])(:\d+)?$", o) is not None

        def host_ok(self):
            return (self.headers.get("Host") or "").lower() in allowed_hosts

        def cors(self):
            o = self.headers.get("Origin")
            if o and self.origin_ok():
                self.send_header("Access-Control-Allow-Origin", o)
                self.send_header("Vary", "Origin")
                self.send_header("Access-Control-Allow-Methods", "GET, PUT, POST, OPTIONS")
                self.send_header("Access-Control-Allow-Headers", "Content-Type")
                self.send_header("Access-Control-Allow-Private-Network", "true")

        def send(self, code, obj=None, body=None, ctype="application/json", download=None):
            data = body if body is not None else json.dumps(obj).encode()
            self.send_response(code)
            self.cors()
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            if download:
                self.send_header("Content-Disposition", f'attachment; filename="{download}"')
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            if self.command != "HEAD":
                self.wfile.write(data)

        def err(self, code, text):
            self.send(code, {"error": text})

        def body(self):
            n = int(self.headers.get("Content-Length") or 0)
            if n > 20_000_000:
                raise ValueError("request too large")
            if n and not (self.headers.get("Content-Type") or "").startswith("application/json"):
                raise ValueError("Content-Type must be application/json")
            return json.loads(self.rfile.read(n) or b"{}")

        def guard(self):
            if not self.host_ok():
                self.err(HTTPStatus.FORBIDDEN, "bad Host header"); return False
            if not self.origin_ok():
                self.err(HTTPStatus.FORBIDDEN, "origin not allowed"); return False
            return True

        # ---- methods
        def do_OPTIONS(self):
            if not self.guard(): return
            self.send_response(HTTPStatus.NO_CONTENT); self.cors(); self.end_headers()

        def do_HEAD(self):
            self.do_GET()

        def do_GET(self):
            if not self.guard(): return
            u = urlparse(self.path); p = unquote(u.path); q = parse_qs(u.query)
            try:
                if p in ("/", "/index.html", "/flyingwing.html"):
                    f = os.path.join(ROOT, "web", "dist", "flyingwing.html")
                    if not os.path.exists(f):
                        return self.send(200, body=b"<p>web/dist/flyingwing.html is missing: run <code>make web</code>, or start the server with <code>start_server</code>.</p>", ctype="text/html")
                    return self.send(200, body=open(f, "rb").read(), ctype="text/html; charset=utf-8")
                if p == "/api/info":
                    return self.send(200, dict(server="flyingwing", version=VERSION, root=os.path.basename(ROOT), tools=tools_found(),
                                               tasks={**MAKE_TASKS, **{k: v[1] for k, v in TOOL_TASKS.items()}},
                                               designs=[d["name"] for d in designs_list()]))
                if p == "/api/files":
                    return self.send(200, repo_files())
                if p == "/api/designs":
                    return self.send(200, designs_list())
                m = re.fullmatch(r"/api/designs/([^/]+)", p)
                if m:
                    n = m.group(1)
                    if not NAME_RE.match(n) or not os.path.exists(design_path(n)):
                        return self.err(404, f"no design {n}")
                    return self.send(200, dict(name=n, text=read_text(design_path(n)), mtime=os.path.getmtime(design_path(n))))
                if p == "/api/jobs":
                    return self.send(200, [jobs.jobs[i].view() for i in jobs.order[:200]])
                m = re.fullmatch(r"/api/jobs/([0-9a-f]+)", p)
                if m:
                    j = jobs.jobs.get(m.group(1))
                    if not j: return self.err(404, "no such job")
                    return self.send(200, j.view(int((q.get("since") or ["0"])[0])))
                m = re.fullmatch(r"/api/outputs/([^/]+)", p)
                if m:
                    n = m.group(1)
                    if not NAME_RE.match(n): return self.err(400, "bad name")
                    base = os.path.join(ROOT, "output", n); out = []
                    for dp, _, fs in os.walk(base):
                        for f in sorted(fs):
                            fp = os.path.join(dp, f)
                            out.append(dict(path=os.path.relpath(fp, base).replace(os.sep, "/"), size=os.path.getsize(fp), mtime=os.path.getmtime(fp)))
                    return self.send(200, out)
                m = re.fullmatch(r"/out/([^/]+)/(.+)", p)
                if m:
                    n, rel = m.group(1), m.group(2)
                    base = os.path.realpath(os.path.join(ROOT, "output", n))
                    fp = os.path.realpath(os.path.join(base, rel))
                    if not NAME_RE.match(n) or not fp.startswith(base + os.sep) or not os.path.isfile(fp):
                        return self.err(404, "not found")
                    ct = mimetypes.guess_type(fp)[0] or "application/octet-stream"
                    if fp.endswith((".md", ".txt", ".param", ".csv")): ct = "text/plain; charset=utf-8"
                    with open(fp, "rb") as f:
                        return self.send(200, body=f.read(), ctype=ct, download=os.path.basename(fp) if fp.endswith(".zip") else None)
                return self.err(404, "unknown path")
            except BrokenPipeError:
                pass
            except Exception as e:        # (a bug here must not kill the server)
                return self.err(500, f"{type(e).__name__}: {e}")

        def do_PUT(self):
            if not self.guard(): return
            p = unquote(urlparse(self.path).path)
            m = re.fullmatch(r"/api/designs/([^/]+)", p)
            if not m: return self.err(404, "unknown path")
            n = m.group(1)
            if not NAME_RE.match(n): return self.err(400, "design names: letters, digits, _ and - (max 64)")
            try:
                b = self.body()
            except ValueError as e:
                return self.err(400, str(e))
            text = b.get("text")
            if not isinstance(text, str) or not text.strip():
                return self.err(400, "text missing")
            if re.search(rf"^\s*include\s*<(\.\./designs/)?{re.escape(n)}\.scad>", text, re.M):
                return self.err(400, f"the design includes itself ({n}.scad): choose another name")
            miss = missing_includes(text)
            if miss:                                                   # (a page newer than this folder has designs and airfoils that are not here)
                return self.err(400, f"this server's project folder has no {', '.join(miss)}: the page is newer than the folder. "
                                     "Update the folder (git pull), start the server again and reload the page")
            f = design_path(n)
            if os.path.exists(f) and not b.get("overwrite"):
                return self.err(409, f"designs/{n}.scad exists (overwrite: true to replace it)")
            if any(j.design == n and j.state == "running" for j in jobs.jobs.values()):
                return self.err(409, f"a job is running on {n}")
            tmp = f + ".tmp"
            open(tmp, "w", encoding="utf-8", newline="\n").write(text if text.endswith("\n") else text + "\n")
            os.replace(tmp, f)
            return self.send(200, dict(name=n, mtime=os.path.getmtime(f)))

        def do_POST(self):
            if not self.guard(): return
            p = unquote(urlparse(self.path).path)
            try:
                b = self.body()
            except ValueError as e:
                return self.err(400, str(e))
            if p == "/api/jobs":
                n, t = b.get("design"), b.get("task")
                args = b.get("args") or []
                if not isinstance(n, str) or not NAME_RE.match(n) or not os.path.exists(design_path(n)):
                    return self.err(400, f"no design {n}")
                if t not in MAKE_TASKS and t not in TOOL_TASKS:
                    return self.err(400, f"unknown task {t} (tasks: {', '.join([*MAKE_TASKS, *TOOL_TASKS])})")
                if not isinstance(args, list) or not all(isinstance(x, str) and ARG_RE.match(x) for x in args):
                    return self.err(400, "args: a list of plain option strings")
                if t in MAKE_TASKS and t != "propulsion" and args:
                    return self.err(400, f"task {t} takes no args (its options are in the design file)")
                j = Job(n, t, args, bool(b.get("apply")))
                if t == "run" and not NAME_RE.match(j.new or ""):
                    return self.err(400, "bad name for the new design")
                if t == "run" and any(o.task == "run" and o.state in ("queued", "running") and o.new == j.new for o in jobs.jobs.values()):
                    return self.err(409, f"a run into {j.new} is already going on")
                jobs.submit(j)
                return self.send(201, j.view(0))
            m = re.fullmatch(r"/api/jobs/([0-9a-f]+)/cancel", p)
            if m:
                j = jobs.jobs.get(m.group(1))
                if not j: return self.err(404, "no such job")
                j.cancel()
                return self.send(200, j.view())
            return self.err(404, "unknown path")

    return H


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--workers", type=int, default=1, help="jobs run at the same time (different designs)")
    ap.add_argument("--open", action="store_true", help="open the page in the browser")
    a = ap.parse_args()
    jobs = Jobs(a.workers)
    hosts = {f"{h}:{a.port}" for h in ("127.0.0.1", "localhost", "[::1]", a.host)}
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(jobs, hosts))
    srv.daemon_threads = True
    print(f"PlankCraft server on http://{'localhost' if a.host in ('127.0.0.1', '0.0.0.0', '') else a.host}:{a.port}/  "
          f"(designs in {os.path.join(ROOT, 'designs')}; Ctrl-C stops)", flush=True)
    # (Linux without a desktop: a text browser would take over the terminal)
    if a.open and (os.name == "nt" or sys.platform == "darwin" or os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        threading.Thread(target=webbrowser.open, args=(f"http://localhost:{a.port}/",), daemon=True).start()
    def stop(*_):                                                  # (make shutdown: the jobs are stopped too, as with Ctrl-C)
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for j in jobs.jobs.values():
            j.cancel()


if __name__ == "__main__":
    main()
