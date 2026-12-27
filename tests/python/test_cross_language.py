# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Formulas that exist in both the OpenSCAD library and the Python tools must agree: the thin-airfoil flap terms
(lib/util.scad flap_tau / flap_dcm, used by the lifting line of lib/estimate.scad; tools/vlm_wing.py thin_dcl /
thin_dcm, used by the VLM), evaluated on the JS engine."""
import json
import os
import subprocess

import numpy as np
import pytest

import vlm_wing as VW
from conftest import ROOT, needs_node

H = [0.0, 0.1, 0.3, 0.5, 0.6, 0.7, 0.75, 0.8, 0.85, 0.9, 0.95, 1.0]


def scad_values(expr_of_h, tmp_path):
    f = tmp_path / "q.scad"
    f.write_text(f'include <{ROOT}/lib/util.scad>\necho(str("VALS ", [for (h = {json.dumps(H)}) {expr_of_h}]));\n')
    out = subprocess.run(["node", os.path.join(ROOT, "web", "cli.mjs"), str(f)], capture_output=True, text=True, check=True).stdout
    return np.array(json.loads(out.split("VALS ", 1)[1].split('"')[0]))


@needs_node
def test_flap_lift_effectiveness_agrees(tmp_path):
    np.testing.assert_allclose(2*np.pi*scad_values("flap_tau(h)", tmp_path), [VW.thin_dcl(h) for h in H], rtol=1e-5, atol=1e-9)   # (echo: 6 significant digits)


@needs_node
def test_flap_moment_agrees(tmp_path):
    np.testing.assert_allclose(scad_values("flap_dcm(h)", tmp_path), [VW.thin_dcm(h) for h in H], rtol=1e-5, atol=1e-9)   # (echo: 6 significant digits)


@needs_node
def test_flap_angle_agrees(tmp_path):
    np.testing.assert_allclose(np.radians(scad_values("flap_theta(h)", tmp_path)), [VW.flap_theta(h) for h in H], rtol=1e-5, atol=1e-9)   # (echo: 6 significant digits)
