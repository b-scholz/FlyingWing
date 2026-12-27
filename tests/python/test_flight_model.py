# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Flight-check helpers on the VLM model of designs/wing1000_fin_motor.scad (one model for the module, ~3 s): stall ratio
in level flight and in a turn, adverse yaw and aileron differential, the circling polar, the robustness metrics and
the AVL check's tip stall and grading. Physical trends, not stored numbers."""
import math

import numpy as np
import pytest

import avl_check as AC
import flight_checks as FC
import robustness as RB
import vlm_wing as VW
from conftest import needs_node


# ---------------------------------------------------------------- no model
def test_grading():
    assert AC.grade(0.1, "dr_zeta") == "OK" and AC.grade(0.05, "dr_zeta") == "WARN" and AC.grade(0.0, "dr_zeta") == "FAIL"
    assert AC.fmt_t(float("inf")) == "convergent" and AC.fmt_t(12.34) == "12.3 s"
    v = AC.verdict(dict(dr_zeta=0.09, dr_zwn=0.1, spiral_t2=float("inf")))
    assert [g for _, _, g, _ in v] == ["OK", "WARN", "OK"]
    assert v[2][1] == "convergent"


def test_lat_summary_picks_modes():
    dr = complex(-0.2, 2.0); wn = abs(dr); z = 0.2/wn
    M = dict(lat=[("roll", complex(-8.0, 0), 8.0, 1.0, float("nan")), ("Dutch roll", dr, wn, z, 2*math.pi/2.0),
                  ("spiral", complex(0.03, 0), 0.03, -1.0, float("nan"))])
    S = AC.lat_summary(M)
    assert S["dr_zeta"] == pytest.approx(z) and S["dr_zwn"] == pytest.approx(0.2)
    assert S["spiral_t2"] == pytest.approx(math.log(2)/0.03) and math.isinf(S["spiral_th"])
    assert S["roll_tau"] == pytest.approx(1/8)
    S = AC.lat_summary(dict(lat=[("spiral", complex(-0.05, 0), 0.05, 1.0, 0.0)]))
    assert math.isnan(S["dr_zeta"]) and math.isinf(S["spiral_t2"]) and math.isnan(S["roll_tau"])


# ---------------------------------------------------------------- on the model


@pytest.fixture(scope="module")
def model(tmp_path_factory):
    mp = pytest.MonkeyPatch()
    mp.setattr(VW, "TMP", str(tmp_path_factory.mktemp("vlm")))
    m = VW.Model("designs/wing1000_fin_motor.scad", 12, 40, loaded=False)
    yield m, m.sc["CG_TGT"]
    mp.undo()


@pytest.mark.slow
@needs_node
def test_stall_ratio_grows_with_cl(model):
    m, x = model
    r = [float(FC.stall_ratio(m, x, CL)[0].max()) for CL in (0.3, 0.5, 0.7)]
    assert r[0] < r[1] < r[2] and 0 < r[0] < 1
    k, y, P, da = FC.stall_ratio(m, x, 0.5, bank=45)
    assert da != 0 and P["V"] > m.V(0.5)                         # 1.41 g: faster at the same CL
    assert len(k) == len(y) and np.all(np.isfinite(k))


@pytest.mark.slow
@needs_node
def test_differential_reduces_adverse_yaw(model):
    m, x = model
    R = FC.roll_yaw(m, x, 0.45)
    rows = R["rows"]
    assert [q["k"] for q in rows][0] == 1.0 and rows[-1]["k"] == 0.0
    assert all(q["phat"] > 0 for q in rows)                       # right aileron up: roll right
    ph = [q["phat"] for q in rows]
    assert all(a > b for a, b in zip(ph, ph[1:]))                 # less down-going aileron, less roll
    assert rows[-1]["Cn_roll"] > rows[0]["Cn_roll"]               # and the yaw moves the proverse way
    assert R["D"]["CLP"] < 0                                      # roll damping


@pytest.mark.slow
@needs_node
def test_circling_polar(model):
    m, x = model
    C = FC.circling(m, x, 0.8)
    assert [c["bank"] for c in C] == [15, 25, 35, 45, 55]
    rmin = [min(p[0] for p in c["pts"]) for c in C]
    assert all(a > b for a, b in zip(rmin, rmin[1:]))             # steeper bank, tighter circle
    for c in C:
        for R, w, V, CL in c["pts"]:
            assert R > 0 and 0 < w < V


@pytest.mark.slow
@needs_node
def test_robustness_metrics_and_tip_stall(model):
    m, x = model
    r = RB.metrics(m, x, 6.0)
    assert r["LD"] > 5 and r["sm"] > 0 and 0 <= r["eta"] <= 1 and isinstance(r["flags"], list)
    assert ("trim" in RB.metrics(m, x, 0.1)["flags"]) == (abs(r["de"]) > 0.1)
    ts = AC.tip_stall(m, x)
    assert ts["reached"] and 0.3 < ts["CL_stall"] < 1.5
    assert math.isnan(ts["CL_tip"]) or ts["CL_tip"] >= ts["CL_stall"]
    assert ts["margin"] == pytest.approx(1 - ts["k_tip"])
