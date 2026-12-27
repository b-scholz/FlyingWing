# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Helpers of the smaller tools: SVG loops and point-in-polygon (vase_check), the library layering check
(check_deps), Chrome lookup (export_report), the lifting-line sweep correction's grid mean (sweep_correct), the
elastic-twist table and body-freedom-flutter summary (loaded_shape) and the build guide's formatters."""
import json
import sys

import numpy as np
import pytest

import build_guide as BG
import check_deps as CD
import export_report as ER
import loaded_shape as LS
import sweep_correct as SC
import vase_check as VC


# ---------------------------------------------------------------- vase_check
SVG = '<svg><path d="M 0,0 L 10,0 L 10,10 L 0,10 z M 2,2 L 4,2 L 4,4 L 2,4 z"/><path d="M 20,0 L 30,0 L 25,5 z"/></svg>'


def test_loops_area_inside():
    L = VC.loops(SVG)
    assert len(L) == 3 and L[0][0] == (0.0, 0.0)
    assert abs(VC.area(L[0])) == 100 and abs(VC.area(L[1])) == 4 and abs(VC.area(L[2])) == 25
    assert VC.area([(0, 0), (1, 0), (0, 1)]) == 0.5               # counter-clockwise positive
    assert VC.inside((5, 5), L[0]) and not VC.inside((15, 5), L[0]) and VC.inside(L[1][0], L[0])
    # the islands count of islands(): outers are the loops inside an even number of others
    depth = [sum(VC.inside(l[0], m) for m in L if m is not l) for l in L]
    assert depth == [0, 1, 0]


def test_loops_exponents():
    assert VC.loops('<path d="M 1e1,0 L -2.5E-1,3 L 0,-4"/>') == [[(10.0, 0.0), (-0.25, 3.0), (0.0, -4.0)]]


# ---------------------------------------------------------------- check_deps
def test_strip():
    s = 'a = "x // y"; // gone\n/* block\n b = 1; */ c = 2;'
    assert CD.strip(s) == 'a = ""; \n c = 2;'


def test_layering_ok(monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["check_deps", "--graph"])
    with pytest.raises(SystemExit) as e:
        CD.main()
    out = capsys.readouterr().out
    assert e.value.code == 0 and "layering: OK" in out and "<-" in out


def test_layering_forward_ref(tmp_path, monkeypatch, capsys):
    (tmp_path / "flyingwing.scad").write_text("include <a.scad>\ninclude <b.scad>\n")
    (tmp_path / "a.scad").write_text("x = later();\nfunction dup() = 1;\n")
    (tmp_path / "b.scad").write_text("function later() = 1;\nfunction dup() = 2;\n")
    monkeypatch.setattr(CD, "LIB", str(tmp_path)); monkeypatch.setattr(sys, "argv", ["check_deps"])
    with pytest.raises(SystemExit) as e:
        CD.main()
    out = capsys.readouterr().out
    assert e.value.code == 1
    assert "forward reference: a.scad uses later (defined later in b.scad)" in out
    assert "duplicate definition: dup" in out


# ---------------------------------------------------------------- export_report
def test_find_chrome(tmp_path, monkeypatch):
    exe = tmp_path / "chrome"; exe.write_text("")
    assert ER.find_chrome(str(exe)) == str(exe)
    monkeypatch.setattr(ER, "CHROMES", [])
    assert ER.find_chrome(None) is None
    assert ER.find_chrome(str(tmp_path / "missing")) is None


def test_export_report_needs_readme(tmp_path, monkeypatch):
    monkeypatch.setattr(sys, "argv", ["export_report", str(tmp_path), "--html"])
    with pytest.raises(SystemExit):
        ER.main()


# ---------------------------------------------------------------- sweep_correct / loaded_shape
def test_on_grid():
    eta = np.linspace(0, 1, 201); cl = 0.5 + 0.2*eta
    g = SC.on_grid(eta, cl, [0, 0.5, 1])
    assert g[0] == pytest.approx(0.5 + 0.2*0.02, abs=1e-3)       # window [0, 0.04] -> its mean
    assert g[1] == pytest.approx(0.6, abs=1e-9)
    assert g[2] == pytest.approx(0.5 + 0.2*0.965, abs=1e-3)      # the tip is held at 0.97, its window cut at 1
    sparse = SC.on_grid(np.array([0.0, 1.0]), np.array([1.0, 3.0]), [0.5])
    assert sparse[0] == pytest.approx(2.0)                       # no sample in the window: interpolated


def test_elastic_twist_table():
    rows = LS.table(np.array([0.5, 1.0]), np.array([-0.5, -1.2]))
    assert [r[0] for r in rows] == list(LS.ETAS)
    d = dict((u, t) for u, t in rows)
    assert d[LS.ETAS[0]] == pytest.approx(np.interp(LS.ETAS[0], [0, 0.5, 1], [0, -0.5, -1.2]), abs=1e-3)
    assert d[1.0] == -1.2 and d[0.0] == 0.0


def test_bff(tmp_path):
    assert LS.bff(str(tmp_path)) is None
    js = dict(vd=25, margin=1.2, flutter_sym=[40.0, 3.1, "short period"],
              sensitivity={"drive 10 %": [[33.0, 2.0, "x"], None], "empty": [None]})
    (tmp_path / "aeroelastic.json").write_text(json.dumps(js))
    b = LS.bff(str(tmp_path))
    assert b["vd"] == 25 and [k for k, _ in b["rows"]] == ["nominal", "drive 10 %"]
    assert len(b["all"]) == 3


# ---------------------------------------------------------------- build_guide
def test_build_guide_formatters():
    assert BG.kind("mid2") == "mid" and BG.kind("flaperon10") == "flaperon" and BG.kind("tip") == "tip"
    t = BG.table(["a", "b"], [("x|y", 1.5)], ["l", "r"])
    assert t == ["| a | b |", "| --- | ---: |", "| x\\|y | 1.5 |"]
    assert BG.f1(2.345, 1) == "2.3" and BG.f1(2.6) == "3"


def test_turbulators_none_for_plain_design(root):
    assert BG.turbulators("designs/does_not_exist.scad", {}) == []
