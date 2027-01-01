# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The bores through the fuselage's side wall (lib/body.scad). Their undersides in the print: no line of them starts in the air. The rods'
tunnels (jt_shape): no layer, wherever the slicer puts it, may cut the
plate behind the root face. The print check looks at one layer every 0.2 mm; a tip that breaks through over 0.05 mm is a matter of luck there."""
import json
import os
import re
import subprocess

import numpy as np
import pytest
from shapely.geometry import LineString, box

import check_parts as C
from conftest import ROOT, have_node, have_openscad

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


def layer(T, z):
    """the layer at z, and the line spiral mode prints for it: round its outline only, a closed slit gets none"""
    g = C.layer(T[(T[:, :, 2].max(1) >= z - 0.01) & (T[:, :, 2].min(1) <= z + 0.01)], z)
    return g, C.band(C.outline(g), 0.6)


ENDS = 'part = "none"; echo(str("HOLES ", [for (k = [0:RC_K]) let(R = rc_ramp(k)) [tail_x - R[len(R) - 1][0], tail_x - rc_xa(k) + 2*rc_at(k), rc_pt(k, bw)[2], R[len(R) - 1][1], tail_x - rc_pt(k, bw)[0] - rc_at(k) - rc_ca(k), bw]]));'


@pytest.mark.openscad
@pytest.mark.skipif(not have_openscad() or not have_node(), reason="no desktop OpenSCAD or Node.js")
@pytest.mark.parametrize("design", ["wing1000_fin_freeflight", "wing580_fin_motor_bodyservo"])
def test_the_undersides_of_the_holes_grow_slowly(design, tmp_path):
    f, e, stl = tmp_path/"e.scad", tmp_path/"e.echo", tmp_path/"t.stl"
    f.write_text(f"include <{ROOT}/designs/{design}.scad>\n{ENDS}\n")
    subprocess.run(["node", os.path.join(ROOT, "web", "cli.mjs"), str(f), "-o", str(e)], check=True, timeout=300)
    holes = json.loads(re.search(r"HOLES (\[.*\])", e.read_text()).group(1))
    subprocess.run([os.environ.get("OPENSCAD", "openscad"), "--backend=manifold", "-D", 'part="body_tail"', "-o", str(stl), f"{ROOT}/designs/{design}.scad"],
                   check=True, capture_output=True, timeout=900)
    T, bad = C.load_stl(str(stl)), []
    for z0, z1, zr, y0, zc, bw in holes:                               # from the ramp's start to the top of the hole, 4 mm above and below its axis
        below = None
        # two millimetres before the cap outside starts the slit has reached the plate behind the face (the skins are connected), and it
        # follows the cap's wall out as that grows
        for z in np.arange(zc - 2, zc + 1.2, 0.2):
            y = bw + max(0, z - zc) - 1.2
            if layer(T, z + 1e-4)[0].contains(LineString([(y, zr - 1), (y, zr + 1)])):
                bad.append(("skins apart", round(float(z), 1)))
        # behind the growing cap (1 mm wide at its start, 45 deg) the pocket is as wide as the cap inside its wall: its end line and the skin stay
        # fused over the whole width where the cap is cut off
        for z in np.arange(zc, zc + 1.4, 0.2):
            w = max(0.1, 0.5 + z - zc - 0.5)
            if layer(T, z + 1e-4)[0].intersects(LineString([(bw - 1.1, zr - w), (bw - 1.1, zr + w)])):
                bad.append(("pocket narrower than the cap", round(float(z), 1)))
        # the cap is two fused lines thick all round, nowhere hollow: nothing of it is more than 0.7 mm from its surface
        for z in np.arange(zc, z1, 0.2):
            cap = layer(T, z + 1e-4)[0].intersection(box(bw - 0.9, zr - 9, bw + 9, zr + 9)).buffer(-0.7)
            if not cap.is_empty and cap.bounds[2] > bw - 0.1:
                bad.append(("cap hollow", round(float(z), 1)))
        for z in np.arange(max(0.1, z0 - 1), z1, 0.2):
            g, line = layer(T, z + 1e-4)
            if below is not None:
                free = line.difference(below.buffer(0.3)).intersection(box(y0, zr - 4, 1e3, zr + 4)).buffer(-0.08).buffer(0.08)
                bad += [(round(float(z), 1), round(q.area, 2)) for q in getattr(free, "geoms", [free]) if q.area > 0.5]
            below = line
    assert not bad
