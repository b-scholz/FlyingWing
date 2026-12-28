# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The hinge search's rules (aeroelastic.py) on a made-up control surface, the vectorised strip aerodynamics, the rod search's limits."""
import types

import numpy as np
import pytest

import aeroelastic as AE
import spar_opt as SO


def surface(hs, free=((34, 197), (212, 391)), fs=True):
    """a 400 mm flap in two parts on a fuselage servo, with room for full slots everywhere"""
    A = dict(HS_W=10, HS_SW=1, HS_TAPER=4.5, hinge_slot=[10, 12, 1.0], lw=0.45, SLH=11.05, EL_PIN=0, EL_TWO=0, EL_JS=[], PIN_Z=[], WJ=[200], SV_CC=[0, 0], servo_size=[23, 12, 22])
    S = types.SimpleNamespace(surf="fp", s0=1.0, s1=399.0, hs=list(hs), AE=A, fs=fs, free=[tuple(f) for f in free])
    S.zone = lambda s: AE.Surface.zone(S, s)
    S.depth = lambda s: (12.0, 12.0)
    S.gap = lambda s: 2.0
    return S


@pytest.fixture
def even_load(monkeypatch):
    """utilisation = the longest free length in units of 100 mm: any search has to spread the hinges"""
    def res(D, S, hs, cases):
        p = [S.s0, *sorted(hs), S.s1]
        return max(max(np.diff(p[1:-1])), 2*(p[1] - p[0]), 2*(p[-1] - p[-2]))/200, []
    monkeypatch.setattr(AE, "layout_results", res)


def test_search_leaves_a_clustered_layout(even_load):
    S = surface([159, 187, 275, 340])
    h = AE.place_hinges(None, S, [])
    assert h["new"] and h["new"][0] < 70 and h["new"][-1] > 340 and h["u_best"] < h["u_cur"]
    assert h["sp_cur"] > 0.5 and h["sp_best"] < 0.05


def test_good_layout_is_kept(even_load):
    S = surface([159, 187, 275, 340])
    S.hs = AE.place_hinges(None, S, [])["new"]
    assert AE.place_hinges(None, S, [])["new"] is None


def test_feasible_rules():
    S = surface([60, 150, 250, 350]); lim = AE.limits(S)
    assert AE.feasible(S, [60, 150, 250, 350], lim)
    assert not AE.feasible(S, [40, 150, 250, 350], lim)          # in the servo horn's slot
    assert not AE.feasible(S, [60, 150, 200, 350], lim)          # across the part joint
    assert not AE.feasible(S, [60, 150, 221, 350], lim)          # in the sleeve beyond the joint
    assert not AE.feasible(S, [60, 250, 300, 350], lim)          # one hinge in the first part
    assert not AE.feasible(S, [60, 70, 250, 350], lim)           # overlapping slots


def test_a_slot_in_the_sleeve_is_never_excused(even_load):
    S = surface([60, 136, 194, 221, 300, 380])                   # as wing2500's flaps once: the hinge at 221 cuts the first part's sleeve
    h = AE.place_hinges(None, S, [])
    assert not h["ok_cur"] and h["new"] and all(S.zone(s)[0] > 211 or S.zone(s)[1] < 200 for s in h["new"])


def test_strips_equal_the_scalar_formula():
    st = [dict(b=0.1, a=-0.2, c=0.5, f=0.8, eta=0.7, flap=True, dy=0.02, rows=np.eye(4)), dict(b=0.12, a=0.1, c=0.0, f=0.9, eta=1.0, flap=False, dy=0.03, rows=np.eye(4))]
    for V, w in ((1.0, 0.0), (15.0, 8.0), (30.0, 120.0)):
        A = AE.Strips(st).matrices(V, w)
        for k, s in enumerate(st):
            assert np.allclose(A[k], AE.strip_matrix(s["b"], s["a"], s["c"], V, w, s["f"], s["eta"], s["flap"]), rtol=1e-12, atol=1e-12)


def test_rod_ends_stay_where_the_library_allows_them():
    sc = dict(S=455, S_END=455, s2=228, s3=228, winglet=0, two_sec=1, tip_cap=20)
    (lo, main), (lo2, rear) = SO.end_limits(sc)
    assert lo == lo2 == 243 and main <= 430 and rear <= 455
    sc = dict(S=1000, S_END=1030, s2=600, s3=800, winglet=1, two_sec=0, tip_cap=20)
    assert SO.end_limits(sc)[0][1] < 1029


@pytest.mark.parametrize("only,tools", [(None, ["spar_opt.py", "aeroelastic.py"]), ("rods", ["spar_opt.py"]), ("hinges", ["aeroelastic.py"])])
def test_optimize_structure_steps(monkeypatch, tmp_path, capsys, only, tools):
    """rods before hinges, --apply passed on only when asked for, the recommended lines printed"""
    import json
    import optimize_structure as OS
    ran = []

    def run(cmd, cwd):
        ran.append(cmd)
        return types.SimpleNamespace(returncode=0)
    monkeypatch.setattr(OS.subprocess, "run", run)
    (tmp_path / "spars.json").write_text(json.dumps(dict(best={"x": 1}, params={"main_spar_end": 243.0})))
    (tmp_path / "aeroelastic.json").write_text(json.dumps(dict(params={"hinge_stations": "[0.1, 0.9]"})))
    assert OS.structure("designs/x.scad", only=only, out=str(tmp_path)) == 0
    assert [c[2].rsplit("/", 1)[-1] for c in ran] == tools and not any("--apply" in c for c in ran)
    text = capsys.readouterr().out
    assert ("main_spar_end = 243;" in text) == (only != "hinges") and ("hinge_stations = [0.1, 0.9];" in text) == (only != "rods")
    ran.clear(); OS.structure("designs/x.scad", apply=True, only=only, out=str(tmp_path))
    assert all("--apply" in c for c in ran)


def test_optimize_structure_reports_a_failed_step(monkeypatch, tmp_path, capsys):
    import optimize_structure as OS
    monkeypatch.setattr(OS.subprocess, "run", lambda *a, **k: types.SimpleNamespace(returncode=1))
    assert OS.structure("designs/x.scad", out=str(tmp_path)) == 2 and "failed" in capsys.readouterr().out
