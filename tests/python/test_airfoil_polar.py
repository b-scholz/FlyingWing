# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/airfoil_polar.py: reading slice files, resampling, the XFOIL-usable test and the polar file format
(no NeuralFoil / XFOIL run)."""
import re

import numpy as np
import pytest

import airfoil_polar as AP


def test_load_a_library_airfoil(root):
    name, coords, tc = AP.load(f"{root}/airfoils/mh60.scad")
    assert name == "MH60" and tc == pytest.approx(10.08, abs=0.05)
    assert len(coords) == 161
    assert coords[0][0] == pytest.approx(1) and coords[80][0] == pytest.approx(0) and coords[-1][0] == pytest.approx(1)


def test_coords_of_is_selig_order_and_measures_thickness():
    rows = [[0, 0, 0], [30, 6, -4], [100, 0, 0]]               # [x %, upper %, lower %]
    coords, tc = AP.coords_of(rows)
    up, lo = coords[:81][::-1], coords[80:]
    assert np.all(np.diff(up[:, 0]) > 0) and np.all(np.diff(lo[:, 0]) > 0)
    assert np.all(up[:, 1] >= lo[:, 1] - 1e-12)
    assert 9.7 < tc <= 10.0                                    # (measured on the 81 cosine stations: the sharp
                                                               #  peak at 30 % falls between two of them)
    assert AP.coords_of(rows[::-1])[1] == pytest.approx(tc)    # (row order does not matter)


def sweep(alpha, cl):
    return {"alpha": np.asarray(alpha, float), "CL": np.asarray(cl, float)}


def test_xfoil_ok_needs_the_whole_attached_branch():
    a = np.arange(-6, 12.01, 0.5)
    cl = 0.1*(a + 2) - 0.004*np.maximum(0, a - 8)**3           # crosses 0, peaks inside the sweep
    assert AP.xfoil_ok(sweep(a, np.minimum(cl, 1.0 - 0.01*(a - 10)**2)))
    assert not AP.xfoil_ok(sweep(a[:10], cl[:10]))                # too few points
    assert not AP.xfoil_ok(sweep(a, cl + 2))                      # never below zero lift
    assert not AP.xfoil_ok(sweep(a, 0.1*(a + 2)))                 # still rising at the end: no cl_max


def test_polar_text_is_valid_and_reads_back():
    nre, ncl = len(AP.RE), len(AP.CL)
    cds = [[0.01 + 0.001*i + 0.0001*j for j in range(ncl)] for i in range(nre)]
    t = AP.polar_text("TEST", 9.3, -0.012, -1.5, cds, [1.0]*nre, [0.9]*nre, 9.0, "unit test", xtr=0.6)
    assert t.startswith("// TEST polar table, NeuralFoil xlarge") and "turbulator at 60 %" in t
    body = re.search(r"function airfoil_TEST_polar \(\) = (\[.*\]);", t, re.S).group(1)
    v = eval(body)                                             # (OpenSCAD vector literal = Python list literal)
    assert v[:3] == [9.3, -0.012, -1.5] and len(v[3]) == nre and len(v[4]) == ncl
    assert np.allclose(v[5], cds, rtol=1e-4) and v[6] == [1.0]*nre


def test_polar_text_names_the_engines():
    nre = len(AP.RE); cds = [[0.01]*len(AP.CL)]*nre
    allx = AP.polar_text("A", 9, 0, 0, cds, [1]*nre, [1]*nre, 9, "x", engines=["xfoil"]*nre)
    assert "XFOIL 6.99, n_crit" in allx
    mix = AP.polar_text("A", 9, 0, 0, cds, [1]*nre, [1]*nre, 9, "x", engines=["xfoil"] + ["neuralfoil"]*(nre - 1))
    assert f"XFOIL 6.99 at Re {AP.RE[0]/1e3:g}k, NeuralFoil xlarge at the others" in mix
