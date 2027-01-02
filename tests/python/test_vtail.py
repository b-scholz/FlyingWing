# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The V-tail (lib/vtail.scad, v_tail = true) of designs/wing1000_vtail_motor.scad: what it does to the lifting line of lib/estimate.scad and to the
vortex lattice (tools/vlm_wing.py), its parts, and the settings the library refuses."""
import os
import re
import shutil
import subprocess
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import design_io as D  # noqa: E402

DESIGN = "designs/wing1000_vtail_motor.scad"
VALS = {k: k for k in ("LL_NP", "LL_NPW", "LL_CLA", "LL_CLAW", "VEL_A", "VEL_0", "VEL_EPS", "ST_CMQ", "ST_CNB_F", "MAC", "AREA", "vt_inc", "VEE_Z", "VEE_L0", "VEE_L1", "VEE_M1", "VEE_MM", "CD_FIN", "FIN_Z0")}
openscad = pytest.mark.skipif(not (os.environ.get("OPENSCAD") or shutil.which("openscad")), reason="needs OpenSCAD")


def ev(path, exprs, ov):
    """the design with changed values"""
    f = path/"v.scad"; f.write_text(f"include <{ROOT}/{DESIGN}>\n" + "".join(f"{k} = {v};\n" for k, v in ov.items()))
    return D.evaluate(str(f), exprs)[0]


@pytest.fixture(scope="module")
def own():
    return D.evaluate(DESIGN, {**VALS, "skin": "vt_skin()", "tips": "[for (s = [1, -1]) vt_pt([0, 0, VEE_L2], s)]"})


@openscad
def test_lifting_line(own):
    v, echo = own
    assert v["LL_CLA"] == pytest.approx(v["LL_CLAW"] + v["VEL_A"]) and 0.05 < v["VEL_A"] < 0.4     # (some % of the wing's lift slope)
    assert 2 < v["LL_NP"] - v["LL_NPW"] < 12                                                          # the tail moves the neutral point aft
    assert 0.2 < v["VEL_EPS"] < 0.7 and v["VEL_0"] < 0                                               # in the wing's downwash, pushing down
    assert not [l for l in (echo.splitlines() if isinstance(echo, str) else echo) if re.search(r"UNSTABLE|TOO (LOOSE|SHALLOW|CLOSE)|TOUCHES THE FUS", l)]


@openscad
def test_geometry(own):
    v, _ = own
    a, b = v["tips"]
    assert a[0] == b[0] and a[1] == -b[1] > 50 and a[2] == b[2] > v["VEE_Z"] + 50
    assert 3 < v["skin"] < 5                                                                       # the sockets stand on a short stem
    assert 2 < v["VEE_M1"] < 15 and 3 < v["VEE_MM"] < 20 and v["VEE_L1"] > v["VEE_L0"] > 0


@openscad
def test_more_incidence_pushes_down_more_and_does_not_move_the_neutral_point(own, tmp_path):
    v, _ = own
    w = ev(tmp_path, VALS, {"vt_inc": str(v["vt_inc"] - 2)})
    assert w["VEL_0"] < v["VEL_0"] - 0.005 and w["LL_NP"] == pytest.approx(v["LL_NP"], abs=0.1)


@openscad
def test_without_a_tail_the_wing_is_the_wing(tmp_path):
    w = ev(tmp_path, {k: k for k in ("LL_NP", "LL_NPW", "LL_CLA", "LL_CLAW", "VEL_A", "VEL_0", "FIN_M", "CD_FIN")}, {"v_tail": "false"})
    assert w["LL_NP"] == w["LL_NPW"] and w["LL_CLA"] == w["LL_CLAW"] and w["VEL_A"] == w["VEL_0"] == w["FIN_M"] == w["CD_FIN"] == 0


@openscad
def test_refused_settings(tmp_path):
    for ov in ({"fin": "true"}, {"vt_dihedral": "80"}, {"vt_inc": "-12"}):
        with pytest.raises(Exception):
            ev(tmp_path, VALS, ov)


@openscad
def test_vortex_lattice_agrees_with_the_lifting_line(own):
    pytest.importorskip("aerosandbox")
    import vlm_wing as V
    v, _ = own
    m = V.Model(DESIGN, 8, 24); cg = m.sc["CG_TGT"]; np_tail = m.np_x(cg)[0]
    vt, fin = m.sc["VT"], m.sc["FIN_S"]
    assert len(vt) == 9 and fin == 0
    m.sc["VT"] = None; m.cache.clear(); m.lins.clear()
    assert np_tail - m.np_x(cg)[0] == pytest.approx(v["LL_NP"] - v["LL_NPW"], abs=2.5)
