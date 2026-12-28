# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The structural and aeroelastic tools end to end on designs/wing1000_fin_motor.scad (--quick, in-process, output to a
temporary folder, never --apply): each must finish and write a report whose headline numbers are physical.

Minutes each: marked `integration`, run with  pytest -m integration  (or FW_TEST_INTEGRATION=1). The fem_wing spar
layout study is cut to the design's own layout (the study is 90 % of that tool's time)."""
import json
import math
import sys

import pytest

from conftest import needs_node

pytestmark = [pytest.mark.integration, pytest.mark.slow, needs_node]

DESIGN = "designs/wing1000_fin_motor.scad"


@pytest.fixture
def run_tool(tmp_path, monkeypatch):
    """tool main() with argv; scratch files under tmp_path; returns the output folder"""
    import aeroelastic as AE
    import fem_wing as F
    import vlm_wing as VW
    for mod, sub in ((F, "fem"), (AE, "aeroelastic"), (VW, "vlm")):
        d = tmp_path / ("tmp_" + sub); d.mkdir()
        monkeypatch.setattr(mod, "TMP", str(d))
    out = tmp_path / "out"

    def go(mod, *args):
        monkeypatch.setattr(sys, "argv", [mod.__name__, DESIGN, "--out", str(out), "--quick", *args])
        mod.main()
        return out
    return go


def load(out, name):
    return json.loads((out / name).read_text())


def test_fem_wing(run_tool, monkeypatch):
    import fem_wing as F
    real = F.layout_study

    def one_layout(D, a, env):
        sc = D.sc
        cases = F.cases_for(D, a, env)
        md = min(F.RODS_MAIN, key=lambda r: abs(r[1] - sc["main_d"]))
        rd = min(F.RODS_REAR, key=lambda r: abs(r[1] - sc["rear_d"]))
        row = F.layout_check(D, a, cases, md[1:], rd[1:], sc["main_end"], sc["rear_end"])
        return [dict(row, main=md[0], rear=rd[0])]
    assert real.__name__ == "layout_study"
    monkeypatch.setattr(F, "layout_study", one_layout)
    out = run_tool(F)
    js = load(out, "fem.json")
    assert 0 < js["n_neg"] < js["n_pos"] < 100                # ultimate load factors (wing1000_fin_motor: ~12 / ~3.6)
    assert 5 < js["va"] < 30 and js["tip_strike"] > 0
    md = (out / "fem.md").read_text()
    assert "wing1000_fin_motor" in md and (out / "fem_vn.png").exists()


def test_aeroelastic(run_tool):
    import aeroelastic as AE
    out = run_tool(AE, "--vmax", "40")
    js = load(out, "aeroelastic.json")
    assert js["design"] == "wing1000_fin_motor" and js["applied"] is False
    assert all(k.endswith("hinge_stations") for k in js["params"])      # (none: the design already has the best layout found)
    assert js["v_div"] > js["vd"]                              # a swept-back wing does not diverge
    assert 0 < js["roll_eff_vd"] <= 1.05
    assert "flutter" in (out / "aeroelastic.md").read_text().lower()


def test_flight_checks(run_tool):
    import flight_checks as FC
    out = run_tool(FC)
    js = load(out, "flight.json")
    assert js["design"] == "wing1000_fin_motor" and isinstance(js["fails"], list)
    assert 0.5 < js["rbm_ratio"] < 1.5
    assert (out / "flight_trim.png").exists()


def test_service_loads(run_tool):
    import service_loads as SL
    out = run_tool(SL)
    js = load(out, "service.json")
    assert js["design"] == "wing1000_fin_motor" and js["f_motor"] > 0 and js["sf"] == 1.5
    assert (out / "service.md").exists()


def test_fem_holes(run_tool):
    import fem_holes as FH
    out = run_tool(FH)
    js = load(out, "holes.json")
    assert js["design"] == "wing1000_fin_motor" and js["m_ribs"] > 0 and js["rows"]
    assert math.isfinite(js["m_ribs"])


def test_spar_opt(run_tool):
    import spar_opt as SO
    out = run_tool(SO, "--top", "1")
    js = load(out, "spars.json")
    assert js["design"] == "wing1000_fin_motor" and js["applied"] is False and js["current"]
    assert js["params"] and js["best"]                        # lighter rods exist for this wing (4x3 / 1.5 mm)
    assert (out / "spars.md").exists()
