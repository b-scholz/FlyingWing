# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/optimize_wing.py: the candidate helpers (airfoil trials, labels, the reflex rule, the design text pieces)."""
import pytest

import airfoil_gen as AG
import optimize_wing as OW


def cand(*bases, **kw):
    return {"af": [{**AG.start(b), **kw} for b in bases]}


def test_afgen_trials_step_a_parameter_within_its_limits():
    c = cand("MH60", "MH62")
    tr = OW.afgen_trials(c, 0, "t")
    lo, hi = OW.AFGEN_LIM["t"]
    vals = sorted(t["af"][0]["t"] for t in tr)
    assert vals and all(lo <= v <= hi for v in vals)
    assert c["af"][0]["t"] not in vals                         # (the current value is no trial)
    assert all(t["af"][1] == c["af"][1] for t in tr)           # only station 0 changes
    assert c == cand("MH60", "MH62")                           # the candidate itself is untouched


def test_afgen_trials_clip_at_the_limit():
    c = cand("MH60"); c["af"][0]["m"] = OW.AFGEN_LIM["m"][1]
    assert all(t["af"][0]["m"] <= OW.AFGEN_LIM["m"][1] for t in OW.afgen_trials(c, 0, "m"))


def test_afgen_trials_turbulator_positions():
    c = cand("MH60")
    tr = OW.afgen_trials(c, 0, "x")
    xs = sorted(AG.xt_of(t["af"][0]) for t in tr)
    assert xs == sorted(v for v in OW.XT_CAND if v < 1)
    c2 = cand("MH60", xt=0.5)
    assert any("xt" not in t["af"][0] for t in OW.afgen_trials(c2, 0, "x"))   # back to none: the key is dropped


def test_af_name_and_label():
    assert OW.af_name("MH60") == "MH60" and OW.af_label("MH60") == "MH60"
    P = AG.start("MH60")
    assert OW.af_name(P) == AG.name_of(P)
    assert OW.af_label(P).startswith("[MH60 t") and "turb" not in OW.af_label(P)
    assert "turb 50%" in OW.af_label({**P, "xt": 0.5})


def test_reflex_rule():
    root, tip = AG.start("MH60"), AG.start("MH60")
    r = lambda P: AG.reflex_of(P)
    ok = {"af": [{**root, "r": -2.0}, {**tip, "r": 1.0}]}           # none at the root, more at the tip
    assert r(ok["af"][0]) <= OW.REFLEX_ROOT_MAX and r(ok["af"][1]) >= r(ok["af"][0]) + OW.REFLEX_TIP_GAIN
    assert OW.reflex_viol(ok) == 0
    bad = {"af": [{**root, "r": 1.0}, {**tip, "r": -2.0}]}          # reversed: root reflexed, tip not
    assert OW.reflex_viol(bad) > 0
    assert OW.reflex_viol({"af": ["MH60", "MH62"]}) == 0             # library airfoils: not judged


def test_station_tables_format():
    d = {"chord": {"0.5": 0.9, "1": 0.8}, "dsw": {"0.5": 0.05}, "dtw": {}, "extra": {"fin_h": 50, "fin_chord": "[40, 19]"}}
    t = OW.station_tables(d)
    assert "chord_stations = [[0.5, 0.9], [1, 0.8]];" in t
    assert "sweep_stations = [[0.5, 0.05*root_chord]];" in t
    assert "twist_stations" not in t
    assert "fin_h = 50;" in t and "fin_chord = [40, 19];" in t      # (a string extra is an OpenSCAD expression)


def test_load_line():
    assert OW.load_line({"ls": [-0.3, 0.01, 0]}) == "load_shape = [-0.3000, 0.0100, 0.0000];"
    assert OW.load_line({}) == ""
