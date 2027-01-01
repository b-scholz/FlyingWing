# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The fuselage's rib grid (lib/bodyribs.scad): its slits open into the cavity and end short of the skin, so the outside prints smooth."""
import os
import subprocess

import numpy as np
import pytest
from shapely.geometry import Polygon

import check_parts as C
from conftest import ROOT, have_openscad


@pytest.mark.openscad
@pytest.mark.skipif(not have_openscad(), reason="no desktop OpenSCAD")
@pytest.mark.parametrize("part", ["body_tail", "body_nose", "body_end"])
def test_the_ribs_open_inwards_and_the_skin_is_smooth(part, tmp_path):
    stl = tmp_path/"t.stl"
    subprocess.run([os.environ.get("OPENSCAD", "openscad"), "--backend=manifold", "-D", f'part="{part}"', "-o", str(stl), f"{ROOT}/designs/wing1000_fin_freeflight.scad"],
                   check=True, capture_output=True, timeout=900)
    T = C.load_stl(str(stl))
    z, layers, ribs, bad = T[:, :, 2], 0, 0, []
    for h in np.arange(z.min() + 1.1, z.max() - 3, 1.0):
        g = C.layer(T[(z.max(1) >= h - 0.01) & (z.min(1) <= h + 0.01)], h + 1e-4)
        closed = g.buffer(0.06, join_style=2).buffer(-0.06, join_style=2).buffer(0)     # the slits filled in
        if closed.geom_type != "Polygon" or len(closed.interiors) != 1:            # (the hatch slot's layers: the cavity is open to the outside)
            continue
        layers += 1
        skin = Polygon(closed.exterior).exterior
        slits = closed.difference(g.buffer(0), grid_size=1e-4)
        for q in getattr(slits, "geoms", [slits]):
            if q.area < 0.02 or abs(q.centroid.x) < 1.2 and q.centroid.y > closed.bounds[1] + 0.35*(closed.bounds[3] - closed.bounds[1]):   # (the keel cut)
                continue
            ribs += 1
            if q.distance(skin) < 0.8:
                bad.append((round(float(h), 1), [round(v, 1) for v in q.bounds], round(q.distance(skin), 2)))
    assert layers >= 5 and ribs > 3*layers
    assert not bad
