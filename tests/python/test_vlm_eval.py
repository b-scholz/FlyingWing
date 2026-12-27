# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/vlm_eval.py: the CL point list and the objectives (L/D, sink, endurance, range) on hand-made points; the
lateral-mode summary of tools/avl_check.py."""
import types

import numpy as np
import pytest

import avl_check as AC
import vlm_eval as VE


def test_cl_list():
    assert VE.cl_list("0.25,design,0.6", {"cl_design": 0.44}) == ([0.25, 0.44, 0.6], "points")
    cls, mode = VE.cl_list("best", {"cl_design": 0.44})
    assert mode == "best" and len(cls) > 1


PTS = [dict(w=1, LD=10.0, sink=0.8, V=9.0), dict(w=2, LD=13.0, sink=0.6, V=10.0), dict(w=1, LD=12.0, sink=0.7, V=12.0)]


def test_weighted_ld_and_sink():
    pts = [dict(p) for p in PTS]
    assert VE.objective_of(pts, "ld", None, None) == pytest.approx((10 + 26 + 12)/4)
    assert VE.objective_of(pts, "sink", None, None) == pytest.approx(-(0.8 + 1.2 + 0.7)/4)


def test_endurance_and_range(monkeypatch):
    """endurance = usable Ah / I, range = endurance x V; the current comes from the propulsion model (patched)"""
    monkeypatch.setattr(VE, "battery_current", lambda power, V, D, m: 0.1*D)     # A per N of drag
    m = types.SimpleNamespace(W=6.0)
    pw = {"usable_ah": 0.36}
    pts = [dict(p) for p in PTS]
    e = VE.objective_of(pts, "endurance", m, pw)
    for p in pts:
        I = 0.1*6.0/p["LD"]
        assert p["I"] == pytest.approx(I) and p["endurance"] == pytest.approx(0.36/I*60)
        assert p["range"] == pytest.approx(p["endurance"]/60*p["V"]*3.6)
    assert e == pytest.approx(sum(p["w"]*p["endurance"] for p in pts)/4)
    pts = [dict(p) for p in PTS]
    r = VE.objective_of(pts, "range", m, pw)
    assert r == pytest.approx(sum(p["w"]*p["range"] for p in pts)/4)


def test_untrimmed_point_scores_zero_endurance(monkeypatch):
    monkeypatch.setattr(VE, "battery_current", lambda *a: float("nan"))
    pts = [dict(w=1, V=10.0)]                                  # (no L/D: the point did not trim)
    assert VE.objective_of(pts, "endurance", types.SimpleNamespace(W=6.0), {"usable_ah": 0.36}) == 0.0


def test_lat_summary_dutch_roll_and_spiral():
    M = {"lat": [("Dutch roll", complex(-0.2, 2.0), 2.0, 0.1, 3.14), ("spiral", complex(0.05, 0), 0, 0, 0),
                 ("roll", complex(-20, 0), 0, 0, 0)]}
    S = AC.lat_summary(M)
    assert S["dr_zeta"] == 0.1 and S["dr_zwn"] == pytest.approx(0.2)
    assert S["spiral_t2"] == pytest.approx(np.log(2)/0.05) and S["spiral_th"] == float("inf")
    assert S["roll_tau"] == pytest.approx(0.05)
    S2 = AC.lat_summary({"lat": [("spiral", complex(-0.1, 0), 0, 0, 0)]})
    assert np.isnan(S2["dr_zeta"]) and S2["spiral_t2"] == float("inf") and S2["spiral_th"] == pytest.approx(np.log(2)/0.1)
