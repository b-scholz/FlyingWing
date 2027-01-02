#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""OpenFOAM (GPL, https://www.openfoam.com) for tools/cfd.py: where it is, and how to run one of its programs on macOS, Linux and Windows.

Looked for in this order: $OPENFOAM (the `openfoam` start script, or an installation's folder), the environment of a shell that already has it
(WM_PROJECT_DIR), .tools/ (tools/install_openfoam.py: an app on macOS, a conda environment on Linux, a folder of programs on Windows),
/Applications/OpenFOAM-v*.app, `openfoam` on the PATH, /usr/lib/openfoam.
"""
import functools
import glob
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WINDIR = "win64MingwDPInt32Opt"
HOW = "OpenFOAM not found: python tools/install_openfoam.py (or make cfd-install)"


def found():
    """(command in front of a program, environment to add, folder with the programs or None), or None: not installed"""
    if os.environ.get("FW_EXTERNAL") == "0" and os.environ.get("FW_CFD") != "1":      # (the standard run, tools/pipeline.py, calls nothing external; --cfd does)
        return None
    c = []; e = os.environ.get("OPENFOAM"); own = os.path.join(ROOT, ".tools")
    if e: c += [e, os.path.join(e, "etc", "openfoam"), os.path.join(e, "Contents", "Resources", "etc", "openfoam")]
    elif os.environ.get("WM_PROJECT_DIR") and shutil.which("simpleFoam"): return [], {}, None
    for d, b in ((os.path.join(own, "OpenFOAM-env"), "bin"), *((w, os.path.join("platforms", WINDIR, "bin")) for w in sorted(glob.glob(os.path.join(own, "OpenFOAM-v*")), reverse=True))):
        p = os.path.join(d, b)
        if not e and os.path.isfile(os.path.join(p, "simpleFoam" + (".exe" if b != "bin" else ""))):
            return [], dict(WM_PROJECT_DIR=d, WM_PROJECT="OpenFOAM", FOAM_ETC=os.path.join(d, "etc"), FOAM_APPBIN=p, FOAM_LIBBIN=os.path.join(d, "lib"), PATH=p + os.pathsep + os.environ.get("PATH", "")), p
    for d in (own, "/Applications"):
        c += [os.path.join(a, "Contents", "Resources", "etc", "openfoam") for a in sorted(glob.glob(os.path.join(d, "OpenFOAM-v*.app")), reverse=True)]
    c += [shutil.which("openfoam") or ""] + sorted(glob.glob("/usr/lib/openfoam/openfoam*/etc/openfoam"), reverse=True)
    for p in c:
        if p and os.path.isfile(p) and os.access(p, os.X_OK): return [p], {}, None
    return None


def call(cmd, np=1, **k):
    """subprocess.run of an OpenFOAM program"""
    f = found()
    if f is None: sys.exit(HOW)
    pre, env, d = f; cmd = list(cmd); mpi = []
    if d:                                                                 # (Windows looks for programs on the PATH of this process, not on the new one's)
        x = ".exe" if os.path.exists(os.path.join(d, cmd[0] + ".exe")) else ""; cmd[0] = os.path.join(d, cmd[0] + x); mpi = [os.path.join(d, "mpiexec" + x)]
    full = pre + ((mpi or ["mpirun"]) + ["-n", str(np)] if np > 1 else []) + cmd + (["-parallel"] if np > 1 else [])
    return subprocess.run(full, env=dict(os.environ, **env), **k)


def run(case, *cmd, np=1, log=None):
    """run an OpenFOAM program in the case folder, output to log.<program>; a failure ends with the log's tail"""
    fn = os.path.join(case, log or "log." + cmd[0])
    with open(fn, "w", encoding="utf-8") as f: r = call(cmd, np, cwd=case, stdout=f, stderr=subprocess.STDOUT)
    if r.returncode:
        with open(fn, encoding="utf-8", errors="replace") as f: tail = f.read()[-2500:]
        raise RuntimeError(f"{cmd[0]} failed ({r.returncode}), {fn}:\n{tail}")


def folder(p):
    """where the case files of p go: p itself, or a temporary folder if p has a space in its name, which OpenFOAM does not take"""
    p = os.path.abspath(p)
    return p if " " not in p else os.path.join(tempfile.gettempdir(), "fwcfd_" + hashlib.md5(p.encode()).hexdigest()[:10])


def head(obj, cls="dictionary"):
    return f"FoamFile\n{{\n    version 2.0;\n    format ascii;\n    class {cls};\n    object {obj};\n}}\n"


def check(np=1):
    """mesh a small box in np parts; an error says what does not work"""
    with tempfile.TemporaryDirectory(prefix="fwof_") as d:
        for n, t in (("blockMeshDict", "vertices ((0 0 0) (1 0 0) (1 1 0) (0 1 0) (0 0 1) (1 0 1) (1 1 1) (0 1 1));\nblocks (hex (0 1 2 3 4 5 6 7) (8 8 8) simpleGrading (1 1 1));\nboundary ();\n"),
                     ("controlDict", "application simpleFoam;\nstartFrom latestTime;\nstartTime 0;\nstopAt endTime;\nendTime 1;\ndeltaT 1;\nwriteControl timeStep;\nwriteInterval 1;\n"),
                     ("decomposeParDict", f"numberOfSubdomains {np};\nmethod scotch;\n"), ("fvSchemes", "gradSchemes {}\ndivSchemes {}\nlaplacianSchemes {}\n"), ("fvSolution", "")):
            os.makedirs(os.path.join(d, "system"), exist_ok=True)
            with open(os.path.join(d, "system", n), "w", encoding="utf-8") as f: f.write(head(n) + t)
        run(d, "blockMesh")
        if np > 1: run(d, "decomposePar")
        run(d, "checkMesh", np=np)


@functools.lru_cache(None)
def parallel():
    """does MPI work here?"""
    try: check(2); return True
    except (RuntimeError, OSError): return False


def cores():
    """the processes worth starting: the fast cores on Apple silicon, else all but two (at most 16); 1 without a working MPI"""
    if not parallel(): return 1
    try:
        if sys.platform == "darwin": return max(1, int(subprocess.run(["sysctl", "-n", "hw.perflevel0.physicalcpu"], capture_output=True, text=True).stdout))
    except ValueError:
        pass
    return max(1, min(16, (os.cpu_count() or 2) - 2))


def gmsh_python():
    """the Python that has Gmsh: this one, or that of the Linux environment (its graphics libraries come with it)"""
    p = os.path.join(ROOT, ".tools", "OpenFOAM-env", "bin", "python")
    if os.path.exists(p): return p
    try: import gmsh  # noqa: F401
    except (ImportError, OSError): return None
    return sys.executable


def gmsh_found():
    return gmsh_python() is not None
