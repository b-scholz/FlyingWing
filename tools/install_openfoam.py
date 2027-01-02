#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Install the flow solver of tools/cfd.py: OpenFOAM and the mesher Gmsh. Everything goes into .tools/ of this folder (Gmsh into .venv), nothing
needs administrator rights; delete .tools/OpenFOAM* to remove it. tools/start.py calls it when the server is set up (--no-openfoam: not).

    macOS, Apple silicon   OpenFOAM v2606, the app of https://github.com/gerlero/openfoam-app               260 MB to download, 1.3 GB on disk
    Linux, x86-64          OpenFOAM v2412 and Gmsh from conda-forge, set up by micromamba                    400 MB, 1.8 GB
    Windows, x86-64        OpenFOAM v2606, unpacked from OpenCFD's own Windows package, with Microsoft MPI   215 MB, 0.7 GB
    others                 none ready-made: the message says what to do

Every download is checked against the SHA-256 written here. usage: python tools/install_openfoam.py [--force]
"""
import argparse
import bz2
import glob
import hashlib
import io
import os
import platform
import shutil
import ssl
import subprocess
import sys
import tarfile
import tempfile
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import openfoam as OF  # noqa: E402

TOOLS = os.path.join(OF.ROOT, ".tools")
MAC = ("https://github.com/gerlero/openfoam-app/releases/download/v2.3.1/openfoam2606-app.zip", "f288453a467aee4d6aa411302f49dc5c9a873366873f35b2892cacab34c92654")
MAMBA = ("https://github.com/mamba-org/micromamba-releases/releases/download/2.10.0-1/micromamba-linux-64", "73ffc9f5294c552c6abf3c647a014e3076a19e6dccd01286302e923a1cba9d1d")
LINUX = ["openfoam=2412", "python=3.12", "python-gmsh=4.15", "numpy", "scipy"]
WIN = ("https://dl.openfoam.com/source/v2606/OpenFOAM-v2606-windows-mingw.exe", "020321d58b42e1d2ad0b616cdde17f92503608edd902388fb8c73e94e9cb1e25")
MPI = ("https://conda.anaconda.org/conda-forge/win-64/msmpi-10.1.1-h3502643_7.tar.bz2", "1c69dc018dbb249e988b4c9ce246ff51ad090eef0138798727632b4952f754a9")
HAND = {"Linux": "no ready-made OpenFOAM for this processor. Debian and Ubuntu have packages: curl -s https://dl.openfoam.com/add-debian-repo.sh | sudo bash; "
                 "sudo apt-get install openfoam2606-default. FlyingWing finds it then.",
        "Darwin": "no ready-made OpenFOAM for Intel Macs: build it from source, then set OPENFOAM to its start script.",
        "Windows": "no ready-made OpenFOAM for this processor."}


def say(s): print("[openfoam] " + s, flush=True)


def fetch(src, to):
    """download src = (url, sha256) into the file to; a wrong checksum is an error (SourceForge, which has the Windows package, turns away programs that call themselves a browser)"""
    url, want = src; ctx = ssl.create_default_context(); h = hashlib.sha256()
    try:                                                            # (python.org's Python on macOS comes without certificates)
        from pip._vendor import certifi
        ctx.load_verify_locations(certifi.where())
    except ImportError: pass
    with urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "openfoam-installer/1.0"}), timeout=60, context=ctx) as r, open(to, "wb") as f:
        n, all_, mark = 0, int(r.headers.get("Content-Length") or 0), 0
        while b := r.read(1 << 20):
            f.write(b); h.update(b); n += len(b)
            if all_ and 10*n//all_ > mark: mark = 10*n//all_; say(f"  {mark*10} % of {all_/1e6:.0f} MB")
    if h.hexdigest() != want: raise RuntimeError(f"{url}: the checksum is wrong, nothing installed")


def pip(*what):
    subprocess.run([sys.executable, "-m", "pip", "install", "--disable-pip-version-check", "-q", *what], check=True)


def mac(tmp):
    z = os.path.join(tmp, "of.zip"); fetch(MAC, z); subprocess.run(["unzip", "-q", z, "-d", tmp], check=True)
    shutil.move(os.path.join(tmp, "OpenFOAM-v2606.app"), os.path.join(TOOLS, "OpenFOAM-v2606.app"))


def linux(tmp):
    mm = os.path.join(tmp, "micromamba"); fetch(MAMBA, mm); os.chmod(mm, 0o755); to = os.path.join(TOOLS, "OpenFOAM-env")
    say("  OpenFOAM, Gmsh and what they need, from conda-forge (400 MB)")
    env = {k: v for k, v in os.environ.items() if not k.startswith(("CONDA", "MAMBA"))}
    r = subprocess.run([mm, "create", "-y", "-q", "--no-rc", "-r", os.path.join(tmp, "root"), "-p", to, "-c", "conda-forge", "--override-channels", *LINUX], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                       text=True, env=env)
    if r.returncode: shutil.rmtree(to, ignore_errors=True); raise RuntimeError(r.stdout[-1500:])
    for m in glob.glob(os.path.join(to, "lib", "mpich-*", "lib*.so")):   # (the programs' built-in search path finds the folder dummy first, whose libPstream has no MPI)
        if os.path.exists(d := os.path.join(to, "lib", "dummy", os.path.basename(m))): shutil.copy2(m, d)
    shutil.rmtree(os.path.join(to, "tutorials"), ignore_errors=True); spaces(os.path.join(to, "etc", "controlDict"))


def payload(exe, to):
    """the 7z archive inside OpenCFD's installer (stored as it is) -> the file to: nothing of the installer is run"""
    with open(exe, "rb") as f: b = f.read()
    i = b.find(b"7z\xbc\xaf\x27\x1c")
    if i < 0: raise RuntimeError("the Windows package has another layout")
    size = 32 + int.from_bytes(b[i + 12:i + 20], "little") + int.from_bytes(b[i + 20:i + 28], "little")      # (the 7z header says where the archive ends)
    with open(to, "wb") as f: f.write(b[i:i + size])


def windows(tmp):
    pip("py7zr"); import py7zr
    exe, z = os.path.join(tmp, "of.exe"), os.path.join(tmp, "of.7z"); fetch(WIN, exe); payload(exe, z); say("  unpacking"); pre = "msys64/home/ofuser/OpenFOAM/OpenFOAM-v2606/"
    with py7zr.SevenZipFile(z) as a: a.extract(tmp, [n for n in a.getnames() if n.startswith((pre + "platforms/", pre + "etc/"))])
    src = os.path.join(tmp, *pre.strip("/").split("/")); m = os.path.join(tmp, "mpi.tar.bz2"); fetch(MPI, m)
    with open(m, "rb") as f: t = tarfile.open(fileobj=io.BytesIO(bz2.decompress(f.read())))
    for n in ("msmpi.dll", "mpiexec.exe", "smpd.exe", "msmpiLaunchSvc.exe"):
        with open(os.path.join(src, "platforms", OF.WINDIR, "bin", n), "wb") as f: f.write(t.extractfile("Library/bin/" + n).read())
    with open(os.path.join(src, "LICENSE.msmpi.txt"), "wb") as f: f.write(t.extractfile("info/licenses/LICENSE.txt").read())
    spaces(os.path.join(src, "etc", "controlDict")); shutil.move(src, os.path.join(TOOLS, "OpenFOAM-v2606"))


def spaces(f):
    """let OpenFOAM work in folders with a space in their name (C:\\Users\\First Last)"""
    with open(f, encoding="utf-8") as h: s = h.read()
    with open(f, "w", encoding="utf-8", newline="\n") as h: h.write(s.replace("allowSpaceInFileName    0;", "allowSpaceInFileName    1;"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument("--force", action="store_true", help="install again")
    a = ap.parse_args(); sy, arch = platform.system(), platform.machine().lower(); os.environ.pop("FW_EXTERNAL", None)
    if not OF.found() or a.force:
        how = {("Darwin", "arm64"): mac, ("Linux", "x86_64"): linux, ("Windows", "amd64"): windows}.get((sy, arch))
        if how is None: sys.exit("[openfoam] " + HAND.get(sy, "no ready-made OpenFOAM for this system"))
        os.makedirs(TOOLS, exist_ok=True)
        if shutil.disk_usage(TOOLS).free < 4e9: sys.exit("[openfoam] less than 4 GB free on this disk: not installed")
        for n in ("OpenFOAM-v2606.app", "OpenFOAM-env", "OpenFOAM-v2606"):
            if a.force and os.path.isdir(os.path.join(TOOLS, n)): shutil.rmtree(os.path.join(TOOLS, n))
        say("downloading OpenFOAM, the flow solver of the CFD polars (once)")
        with tempfile.TemporaryDirectory(dir=TOOLS, prefix="tmp_") as tmp: how(tmp)
    if not OF.gmsh_found(): pip("gmsh>=4.12")
    say("checking"); OF.check(); say("ready" + ("" if OF.cores() > 1 else ": without MPI here, so a run uses one core only and takes hours"))


if __name__ == "__main__":
    main()
