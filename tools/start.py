#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Set up and start the local server on Windows, macOS and Linux (standard library only).

    start_server.bat | start_server.command | start_server.sh      (or: python tools/start.py)

First run: creates the virtual environment .venv, installs the packages of requirements.lock and the tools of this
repository into it, Node.js too when the computer has none, builds the designer page and gets the flow solver OpenFOAM
(tools/install_openfoam.py; into .tools/, no administrator rights). Only Python must be installed.
Later runs only do what changed. Then the server starts and the browser opens.

  --port N        port (default 8765)          --setup-only    set up, do not start the server
  --no-browser    do not open the browser      --no-web        leave the page as it is
  --venv DIR      the environment (.venv)      --no-openfoam   without the flow solver (260 to 400 MB to download)
  other options go to tools/server.py (--workers N)
"""
import argparse
import hashlib
import json
import os
import re
import shutil
import ssl
import subprocess
import sys
import tempfile
import urllib.error
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WIN = os.name == "nt"
MIN = (3, 11)                                                       # requires-python of pyproject.toml
REPO = "https://github.com/b-scholz/FlyingWing"
PAGE = os.path.join(ROOT, "web", "dist", "flyingwing.html")


def say(s):
    print("[setup] " + s, flush=True)


def stop(s):
    print("\n[setup] ERROR: " + s, file=sys.stderr, flush=True)
    sys.exit(1)


def read(*p):
    with open(os.path.join(ROOT, *p), encoding="utf-8") as f:
        return f.read()


# ---------------------------------------------------------------- Python and the environment
def newer_python():
    """run this script again with a Python that is new enough, when the one that started it is not"""
    if sys.version_info[:2] >= MIN:
        return
    ask = ["-c", "import sys; print(sys.version_info[:2] >= (%d, %d))" % MIN]
    names = [["python3.%d" % m] for m in range(20, MIN[1] - 1, -1)] + ([["py", "-3"]] if WIN else [])
    for c in names:
        exe = shutil.which(c[0])
        if exe and subprocess.run([exe] + c[1:] + ask, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL).stdout.strip() == b"True":
            sys.exit(subprocess.call([exe] + c[1:] + [os.path.abspath(__file__)] + sys.argv[1:]))
    stop("Python %d.%d or later is needed, this is %s. Get it from https://www.python.org/downloads/" % (MIN + (sys.version.split()[0],)))


def venv_python(venv):
    return os.path.join(venv, "Scripts", "python.exe") if WIN else os.path.join(venv, "bin", "python")


def works(py):
    try:
        return subprocess.run([py, "-m", "pip", "--version"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
    except OSError:
        return False


def setup_venv(venv):
    py, stamp = venv_python(venv), os.path.join(venv, ".flyingwing")
    if not works(py):
        if os.path.isdir(venv) and os.listdir(venv) and not os.path.exists(os.path.join(venv, "pyvenv.cfg")):
            stop("%s exists and is not a virtual environment" % venv)
        say("creating the virtual environment %s (Python %s)" % (venv, sys.version.split()[0]))
        # (--clear: an environment whose Python is gone, e.g. after a Python upgrade)
        if subprocess.call([sys.executable, "-m", "venv", "--clear", venv]) != 0:
            stop("no virtual environment." + ("" if WIN or sys.platform == "darwin" else " On Debian / Ubuntu: sudo apt install python3-venv"))
    want = hashlib.sha256((read("requirements.lock") + read("requirements.txt") + read("pyproject.toml")).encode()).hexdigest()
    if os.path.exists(stamp) and open(stamp).read() == want:
        return py
    pip = [py, "-m", "pip", "install", "--disable-pip-version-check", "-q"]
    say("installing the Python packages (the first time this takes a few minutes)")
    if subprocess.call(pip + ["--only-binary", ":all:", "-r", "requirements.lock"], cwd=ROOT) != 0:
        say("the tested versions do not exist for this Python: taking versions that fit (requirements.txt)")
        if subprocess.call(pip + ["-r", "requirements.txt"], cwd=ROOT) != 0:
            stop("the packages could not be installed (see above). Is the computer online?")
    if subprocess.call(pip + ["--no-deps", "-e", "."], cwd=ROOT) != 0:         # (the command flyingwing-server)
        stop("the FlyingWing tools could not be installed (see above)")
    with open(stamp, "w") as f:
        f.write(want)
    return py


def setup_node(py, venv):
    """Node.js 18 or later: the computer's own, else a copy in the virtual environment (the package nodejs-wheel)"""
    bindir = os.path.dirname(py)
    if node_ok():
        return
    os.environ["PATH"] = bindir + os.pathsep + os.environ.get("PATH", "")
    if node_ok():
        return
    say("Node.js is not installed: putting a copy into %s" % venv)
    if subprocess.call([py, "-m", "pip", "install", "--disable-pip-version-check", "-q", "--only-binary", ":all:", "nodejs-wheel>=22,<25"], cwd=ROOT) != 0 or not node_ok():
        stop("no Node.js: install version 18 or later from https://nodejs.org/ and start again")


def node_ok():
    node, npm = shutil.which("node"), shutil.which("npm")
    if not node or not npm:
        return False
    v = subprocess.run([node, "--version"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL).stdout.decode()
    return int((re.findall(r"\d+", v) or ["0"])[0]) >= 18


# ---------------------------------------------------------------- the page
def page_is_current():
    if not os.path.exists(PAGE):
        return False
    t = os.path.getmtime(PAGE)
    for d in ("web/src", "web/src/scad", "lib", "designs", "airfoils"):
        for f in os.listdir(os.path.join(ROOT, d)):
            if f.endswith((".js", ".html", ".css", ".scad")) and not f.startswith("_") and os.path.getmtime(os.path.join(ROOT, d, f)) > t:
                return False
    return os.path.getmtime(os.path.join(ROOT, "web", "build.mjs")) <= t


def build_page():
    if not node_ok():
        return False
    node, npm = shutil.which("node"), shutil.which("npm")
    web, have = os.path.join(ROOT, "web"), os.path.join(ROOT, "web", "node_modules", "esbuild")
    if not os.path.isdir(have):
        say("installing the page's Node.js packages")
        if subprocess.call([npm, "ci", "--no-audit", "--no-fund", "--loglevel=error"], cwd=web) != 0:
            return False
    say("building the designer page")
    return subprocess.call([node, "build.mjs"], cwd=web) == 0


def download_page():
    url = "%s/releases/download/v%s/flyingwing.html" % (REPO, re.search(r'^version = "(.+)"', read("pyproject.toml"), re.M).group(1))
    say("downloading the designer page: " + url)
    ctx = ssl.create_default_context()
    try:                                                            # (python.org's Python on macOS comes without certificates)
        from pip._vendor import certifi
        ctx.load_verify_locations(certifi.where())
    except ImportError:
        pass
    try:
        with urllib.request.urlopen(url, timeout=60, context=ctx) as r:
            data = r.read()
        if b"<html" not in data[:2000].lower():
            raise OSError("not a page")
    except OSError as e:
        say("no page: %s. Install Node.js 18 or later (https://nodejs.org/) and start again" % e)
        return
    os.makedirs(os.path.dirname(PAGE), exist_ok=True)
    with open(PAGE + ".tmp", "wb") as f:
        f.write(data)
    os.replace(PAGE + ".tmp", PAGE)


def setup_page():
    if page_is_current() or build_page():
        return
    if os.path.exists(PAGE):
        say("the page is older than the sources and could not be rebuilt: using it as it is")
    else:
        download_page()


def setup_openfoam(py):
    """OpenFOAM for the CFD polars, once: a failure is told and not tried again by itself (everything else works without it)"""
    stamp, want = os.path.join(ROOT, ".tools", "openfoam.txt"), hashlib.sha256(read("tools", "install_openfoam.py").encode()).hexdigest()
    if os.path.exists(stamp) and want in open(stamp).read():
        return
    say("the flow solver OpenFOAM (for polars with a Navier-Stokes solver; --no-openfoam: without it)")
    r = subprocess.call([py, os.path.join(ROOT, "tools", "install_openfoam.py")], cwd=ROOT)
    if r != 0:
        say("no OpenFOAM: everything else works. To try again: %s tools/install_openfoam.py" % os.path.relpath(py, ROOT))
    os.makedirs(os.path.dirname(stamp), exist_ok=True)
    with open(stamp, "w") as f:
        f.write(("ok " if r == 0 else "failed ") + want)


# ---------------------------------------------------------------- the programs the tools call
def environment():
    """PATH with the usual places of OpenSCAD, Node.js and (Windows) the Unix tools of Git; UTF-8 files everywhere"""
    env = dict(os.environ, PYTHONUTF8="1")
    env.setdefault("TMPDIR", tempfile.gettempdir())
    add = []
    if WIN:
        pf = [os.environ[k] for k in ("ProgramFiles", "ProgramFiles(x86)", "LocalAppData") if os.environ.get(k)]
        add = [os.path.join(p, *d) for p in pf for d in (["OpenSCAD (Nightly)"], ["OpenSCAD"], ["nodejs"], ["Git", "usr", "bin"], ["Programs", "Git", "usr", "bin"])]
    elif sys.platform == "darwin":                                  # (a double click does not read the shell's PATH)
        add = ["/opt/homebrew/bin", "/usr/local/bin", "/Applications/OpenSCAD.app/Contents/MacOS"]
    env["PATH"] = os.pathsep.join([env.get("PATH", "")] + [d for d in add if os.path.isdir(d)])
    return env


def missing():
    if not shutil.which(os.environ.get("OPENSCAD", "openscad")):
        say("no desktop OpenSCAD: everything works, the report has no pictures of the assembly (https://openscad.org/)")


def running(port):
    """what listens on the port: "" (nothing), "flyingwing", "other" """
    try:
        with urllib.request.urlopen("http://127.0.0.1:%d/api/info" % port, timeout=3) as r:
            return "flyingwing" if json.loads(r.read().decode()).get("server") == "flyingwing" else "other"
    except urllib.error.HTTPError:
        return "other"
    except ValueError:
        return "other"
    except OSError as e:
        return "" if isinstance(getattr(e, "reason", e), ConnectionRefusedError) else "other"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--venv", default=os.path.join(ROOT, ".venv"))
    for o in ("--setup-only", "--no-browser", "--no-web", "--no-openfoam"):
        ap.add_argument(o, action="store_true")
    a, rest = ap.parse_known_args()
    newer_python()
    env = environment()
    os.environ.update(env)
    py = setup_venv(os.path.abspath(a.venv))
    setup_node(py, os.path.abspath(a.venv))
    env["PATH"] = os.environ["PATH"]
    if not a.no_web:
        setup_page()
    if not a.no_openfoam:
        setup_openfoam(py)
    if a.setup_only:
        return say("ready")
    url = "http://localhost:%d/" % a.port
    on = running(a.port)
    if on == "flyingwing":
        say("the server is already running: " + url)
        if not a.no_browser:
            import webbrowser
            webbrowser.open(url)
        return
    if on:
        stop("port %d is used by another program: choose another one with --port" % a.port)
    missing()
    cmd = [py, os.path.join(ROOT, "tools", "server.py"), "--port", str(a.port)] + ([] if a.no_browser else ["--open"]) + rest
    if not WIN:
        os.execve(py, cmd, env)
    p = subprocess.Popen(cmd, env=env)
    while True:                                                     # (Ctrl-C reaches the server too: wait for its end)
        try:
            sys.exit(p.wait())
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
