# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The rods' tunnels through the fuselage's side wall (lib/body.scad, jt_shape): no layer, wherever the slicer puts it, may cut the
plate behind the root face. The print check looks at one layer every 0.2 mm; a tip that breaks through over 0.05 mm is a matter of luck there."""
import os
import subprocess

import numpy as np
import pytest

import check_parts as C
from conftest import ROOT, have_openscad

# the side wall round rod k with its tunnel, printed nose up like body_tail (print z = -X), from 1 mm ahead of the tunnel's tip
WALL = """
part = "none";
k = %d;
echo(TUNNEL = jt_on(k));
TY = rf_y1(k); TX = rc_pt(k, TY)[0] + sp_tip(k, jt_r(k))[0];
rotate([0, 90, 0]) difference() {
  translate([TX - 1, jt_y0(k), rc_pt(k, bw)[2] - 8]) cube([4, bw - jt_y0(k), 16]);
  jt_shape(k, jt_r(k));
}
"""


@pytest.mark.openscad
@pytest.mark.skipif(not have_openscad(), reason="no desktop OpenSCAD")
@pytest.mark.parametrize("design", ["wing1000_fin_freeflight", "wing580_fin_motor_bodyservo"])
@pytest.mark.parametrize("k", [0, 1])
def test_no_layer_cuts_the_plate_behind_the_root_face(design, k, tmp_path):
    f, stl = tmp_path/"t.scad", tmp_path/"t.stl"
    f.write_text(f"include <{ROOT}/designs/{design}.scad>\n" + WALL % k)
    r = subprocess.run([os.environ.get("OPENSCAD", "openscad"), "--backend=manifold", "-o", str(stl), str(f)], capture_output=True, text=True, timeout=600)
    assert r.returncode == 0 and "TUNNEL = true" in r.stderr, r.stderr[-500:]
    T = C.load_stl(str(stl))
    z = T[:, :, 2]
    bad = [round(float(h), 2) for h in np.arange(z.min() + 0.02, z.max() - 0.02, 0.01) if C.islands(T, h, 0.6)[0] != 1]
    assert not bad
