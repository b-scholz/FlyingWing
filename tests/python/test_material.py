# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/material.py: the bending-shear test gives back the constants its readings were made from; the web page's
calculator (web/src/beam_eval.js) computes the same; the FEM takes the measured constants over."""
import json
import math
import subprocess

import pytest
from conftest import ROOT, needs_node

import material as M

GEO = dict(d=16, e=4, arm=100)
TRUE = dict(E=1100.0, G=400.0, st_z=7.0, tau=6.0)


def tube(L, F, give=1.0, t=0.45, **k):
    """the readings an ideal tube gives (give: the clamp's compliance, scaled)"""
    s = M.section(GEO["d"], t); f = F*M.G0; Le = L + GEO["e"]
    d = f*((Le**3 - GEO["e"]**3)/(3*TRUE["E"]*s["I"]) + L/(0.5*TRUE["G"]*s["A"]) + give*2e-6*Le**2)
    dy = 100*math.tan(f*100*(L/(TRUE["G"]*s["J"]) + give*2e-5))
    return dict(L=L, t=t, F_g=F, drop_l0=d, drop_r0=d, drop_l=d - dy, drop_r=d + dy, bar_g=30, **k)


def break_centre(L, t=0.45):
    s = M.section(16, t)
    return TRUE["st_z"]*s["I"]/8/(L + 4)/M.G0 - 30


def break_arm(L, t=0.45):
    s = M.section(16, t); lo, hi = 0.0, 5000.0
    for _ in range(60):
        F = (lo + hi)/2
        u = ((F + 30)*M.G0*(L + 4)*8/s["I"]/TRUE["st_z"])**2 + (F*M.G0*100/(2*s["Ae"]*t)/TRUE["tau"])**2
        lo, hi = (F, hi) if u < 1 else (lo, F)
    return lo


def full():
    return [tube(160, 150, break_g=break_centre(160), break_at="centre"), tube(60, 300, break_g=break_arm(60), break_at="arm")]


def test_recovers_the_constants_through_the_clamps_give():
    r = M.evaluate(full(), GEO)
    assert {k: r[k] for k in TRUE} == pytest.approx(TRUE, rel=1e-6) and not r["notes"]


def test_one_length_works_with_a_rigid_clamp_and_says_so():
    r = M.evaluate([tube(160, 150, give=0)], GEO)
    assert r["E"] == pytest.approx(1100, rel=1e-6) and r["G"] == pytest.approx(400, rel=1e-6) and len(r["notes"]) == 2


def test_shear_strength_needs_the_bending_strength():
    r = M.evaluate([tube(60, 300, break_g=700, break_at="arm")], GEO)
    assert "tau" not in r and any("st_z" in n for n in r["notes"])


def test_an_implausible_reading_is_not_used():
    r = M.evaluate([dict(tube(160, 150), drop_l0=0.001, drop_r0=0.001)], GEO)
    assert "E" not in r and r["notes"]


def test_load(tmp_path):
    f = tmp_path/"m.json"; mat = dict(E=1.0, G=2.0, st_in=14.0, st_z=3.0, tau=4.0, name="x")
    assert M.load(mat, str(tmp_path/"none.json")) == [] and mat["E"] == 1.0
    f.write_text(json.dumps(dict(lwpla=dict(E=900, tau=5))))
    assert M.load(mat, str(f)) == ["E", "tau"] and mat["E"] == 900 and mat["G"] == 2.0 and mat["st_in"] == 14.0
    f.write_text(json.dumps(dict(lwpla=dict(E=9e9))))
    with pytest.raises(ValueError):
        M.load(mat, str(f))


@needs_node
@pytest.mark.parametrize("rows", [full(), [tube(160, 150)], [tube(60, 300, break_g=700, break_at="arm")], [tube(60, 300, give=-3), tube(160, 150)]],
                         ids=["full", "one-length", "no-st_z", "negative-give"])
def test_the_web_calculator_agrees(rows):
    js = f"import {{evaluate}} from {json.dumps(str(ROOT) + '/web/src/beam_eval.js')}; console.log(JSON.stringify(evaluate({json.dumps(rows)}, {json.dumps(GEO)})))"
    o = json.loads(subprocess.run(["node", "--input-type=module", "-e", js], capture_output=True, text=True, check=True).stdout)
    p = M.evaluate(rows, GEO)
    assert o.pop("notes") == p.pop("notes") and o == pytest.approx(p, rel=1e-9)


def test_print_test_evaluate_writes_material_json(tmp_path):
    import csv
    import print_test as PT
    with open(tmp_path/"beam.csv", "w", newline="") as f:
        w = csv.DictWriter(f, PT.BEAM_FIELDS); w.writeheader()
        for i, r in enumerate(full()):
            w.writerow(dict(r, id=f"B{i}"))
    L = PT.beam(str(tmp_path), dict(beam_d=16, bar_t=8, beam_arm=100))
    m = json.load(open(tmp_path/"material.json"))["lwpla"]
    assert m == pytest.approx(TRUE, rel=2e-3) and any("st_z" in x for x in L)
