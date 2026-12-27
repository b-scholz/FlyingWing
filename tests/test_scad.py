# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Runs the OpenSCAD unit tests (tests/scad/test_*.scad) and turns their "TEST PASS/FAIL" echo lines into pytest
results: one pytest test per file and engine. A file fails on any FAIL line, on an ERROR or WARNING of the engine
(an undefined variable or operation in the library is a bug), or when it reports no check at all.

Engines: the JS engine (web/cli.mjs, Node.js, ~20x faster: the default) and desktop OpenSCAD (marked openscad and
slow; run with -m openscad, or FW_TEST_OPENSCAD=1 to include it in a plain run). Both must agree: the JS engine
replaces OpenSCAD in the tools, so the same tests on both also check the engine.
"""
import glob
import os
import re
import subprocess
import tempfile

import pytest

from conftest import ROOT, have_node, have_openscad

SCAD_DIR = os.path.join(ROOT, "tests", "scad")
FILES = sorted(glob.glob(os.path.join(SCAD_DIR, "test_*.scad")))
LINE = re.compile(r'^ECHO: "TEST (PASS|FAIL) (.*)"$')
BENIGN = ("begin is greater",)                  # (OpenSCAD's notice for an empty [a:b] range with a > b)


def run_file(path, engine):
    """(passed names, failed lines, engine problems) of one test file"""
    with tempfile.TemporaryDirectory() as t:
        echo = os.path.join(t, "out.echo")
        if engine == "js":
            cmd = ["node", os.path.join(ROOT, "web", "cli.mjs"), path, "-o", echo]
        else:
            cmd = [os.environ.get("OPENSCAD", "openscad"), "-o", echo, path]
        r = subprocess.run(cmd, capture_output=True, text=True, cwd=ROOT, timeout=600)
        out = open(echo).read() if os.path.exists(echo) else ""
    passed, failed, problems = [], [], []
    for l in (out + "\n" + r.stderr).splitlines():
        m = LINE.match(l.strip())
        if m:
            (passed if m.group(1) == "PASS" else failed).append(m.group(2))
        elif re.match(r"^(ERROR|WARNING)", l.strip()) and not any(b in l for b in BENIGN):
            problems.append(l.strip())
    if r.returncode != 0 and not problems:
        problems.append(f"exit code {r.returncode}: {r.stderr.strip()[-500:]}")
    return passed, failed, problems


def engines():
    out = []
    if have_node():
        out.append(pytest.param("js", id="js"))
    marks = [pytest.mark.openscad, pytest.mark.slow]
    if not have_openscad():
        marks.append(pytest.mark.skip(reason="no desktop OpenSCAD"))
    elif not os.environ.get("FW_TEST_OPENSCAD"):
        marks.append(pytest.mark.skipif("'openscad' not in (config.getoption('markexpr') or '')",
                                        reason="desktop OpenSCAD: -m openscad or FW_TEST_OPENSCAD=1"))
    out.append(pytest.param("openscad", id="openscad", marks=marks))
    return out


@pytest.mark.parametrize("engine", engines())
@pytest.mark.parametrize("path", FILES, ids=[os.path.basename(f)[:-5] for f in FILES])
def test_scad_file(path, engine):
    passed, failed, problems = run_file(path, engine)
    msg = [f"{len(failed)} of {len(passed) + len(failed)} checks failed:"] + [f"  FAIL {f}" for f in failed]
    msg += [f"  {p}" for p in problems]
    assert not failed and not problems, "\n".join(msg)
    assert passed, f"{os.path.basename(path)} reported no checks"
