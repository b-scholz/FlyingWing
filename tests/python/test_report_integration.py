# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The report chain end to end on designs/wing1000_fin_motor.scad (in-process, never --apply): the analysis plots, VLM evaluation,
AVL check (VLM-only without AVL), robustness, propulsion, flight-controller parameters, build guide and the report
builder. The tools that read earlier results run on a copy of output/wing1000_fin_motor/report (skipped if it was not built:
make report DESIGN=designs/wing1000_fin_motor.scad). Marked `integration` (pytest -m integration)."""
import json
import os
import shutil
import sys

import pytest

from conftest import ROOT, needs_node

pytestmark = [pytest.mark.integration, pytest.mark.slow, needs_node]

DESIGN = "designs/wing1000_fin_motor.scad"
REPORT = os.path.join(ROOT, "output", "wing1000_fin_motor", "report")
STL = os.path.join(ROOT, "output", "wing1000_fin_motor", "stl")


@pytest.fixture
def out(tmp_path, monkeypatch):
    """a copy of the built report folder; the tools' scratch folders under tmp_path"""
    if not os.path.isdir(REPORT) or not os.path.exists(os.path.join(REPORT, "data.json")):
        pytest.skip("output/wing1000_fin_motor/report not built")
    import aeroelastic as AE
    import fem_wing as F
    import vlm_wing as VW
    for mod in (F, AE, VW):
        d = tmp_path / ("tmp_" + mod.__name__); d.mkdir()
        monkeypatch.setattr(mod, "TMP", str(d))
    o = tmp_path / "report"
    shutil.copytree(REPORT, o)
    return o


def run(monkeypatch, mod, *argv):
    monkeypatch.setattr(sys, "argv", [mod.__name__, *argv])
    try:
        mod.main()
    except SystemExit as e:
        assert not e.code, f"{mod.__name__} exit {e.code}"


def fresh(path, t0):
    return os.path.exists(path) and os.path.getmtime(path) >= t0


def test_plot_analysis(out, monkeypatch, tmp_path):
    import plot_analysis as PA
    o = tmp_path / "pa"
    run(monkeypatch, PA, DESIGN, "--out", str(o))
    js = json.loads((o / "data.json").read_text())
    assert js["name"] == "wing1000_fin_motor" and js["sc"]["span"] > 0
    assert any(p.suffix == ".png" for p in o.iterdir())


def test_vlm_eval_json(out, monkeypatch, capsys):
    import vlm_eval as VE
    run(monkeypatch, VE, DESIGN, "--lat", "--json")
    line = next(x for x in capsys.readouterr().out.splitlines() if x.startswith("VLMEVAL "))
    r = json.loads(line[8:])
    assert r["obj"] > 0 and r["ld"] > 5 and 0 < r["dr_zeta_py"] < 1


def test_avl_check_vlm_only(out, monkeypatch):
    import avl_check as AC
    monkeypatch.setattr(AC, "find_avl", lambda p=None: None)
    run(monkeypatch, AC, DESIGN, "--out", str(out), "--ns", "32")
    md = (out / "avl.md").read_text()
    assert "Dutch roll" in md


def test_robustness(out, monkeypatch):
    import robustness as RB
    run(monkeypatch, RB, DESIGN, "--out", str(out), "--ns", "32")
    md = (out / "robustness.md").read_text()
    assert "CG" in md and "twist" in md


def test_propulsion(out, monkeypatch):
    import propulsion as PR
    run(monkeypatch, PR, DESIGN, "--out", str(out), "--diameters", "7,8", "--pitches", "4,6")
    assert (out / "propulsion.md").exists()


def test_fc_params(out, monkeypatch):
    import fc_params as FCP
    run(monkeypatch, FCP, DESIGN, "--out", str(out))
    assert "set " in (out / "fc_inav.txt").read_text()
    assert (out / "fc_ardupilot.param").read_text().strip()


def test_build_guide_and_report(out, monkeypatch):
    import build_guide as BG
    import make_report as MR
    if not os.path.isdir(STL):
        pytest.skip("output/wing1000_fin_motor/stl not built")
    run(monkeypatch, BG, DESIGN, "--out", str(out), "--stl", STL)
    assert "##" in (out / "build.md").read_text()
    (out / "weights.md").write_text("old")
    run(monkeypatch, MR, DESIGN, "--out", str(out), "--stl", STL)
    readme = (out / "README.md").read_text()
    for h in ("## 1 Overview", "## 2 Configuration", "## 3 Weights and balance", "## 4 Performance", "## 6 Stability"):
        assert h in readme, h
    assert not (out / "weights.md").exists()                    # the old multi-file layout is removed


def test_check_parts(out, monkeypatch):
    """geometry and vase checks on three small parts of the built STLs (the part list fixed, not exported)"""
    import check_parts as CP
    if not os.path.isdir(STL):
        pytest.skip("output/wing1000_fin_motor/stl not built")
    parts = ["joiner_collar_left", "hinges", "fin"]
    monkeypatch.setattr(CP, "design_params", lambda d: ([256.0, 256.0, 256.0], 0.45, 0.5, parts, 0.0))
    try:
        run(monkeypatch, CP, "geometry", "vase", "--stl", STL, "--design", DESIGN, "--out", str(out), "--jobs", "2", "--step", "1")
    except AssertionError:
        pass                                                   # a failing check exits 1: the report is what is tested
    geo = (out / "geometry_check.txt").read_text()
    assert all(p in geo for p in parts) and "geometry:" in geo
    vase = (out / "vase_check.txt").read_text()
    assert "fin" in vase and "joiner_collar_left" not in vase    # only vase parts are sliced
