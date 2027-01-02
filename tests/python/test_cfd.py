# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The CFD polars (tools/cfd*.py) without OpenFOAM and Gmsh: the surface grid, the boundary-layer cells, the polyMesh files, forces and trim."""
import os
import re
import subprocess
import sys

import numpy as np
import pytest

import cfd
import cfd_geom as CG
import cfd_mesh as CM
import openfoam as OF

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def corners(cells):
    return np.array([[c[(i + k) % len(c)] for k in (0, 1, 2)] for c in cells for i in range(len(c) if len(c) == 4 else 1)])


# one of each kind: fin on the fuselage and motor; fin on the cone, servo box and winglet; free flight; flaperons and a big fuselage; V-tail
@pytest.mark.parametrize("name, delta", [("wing1000_fin_motor", 0), ("wing1000_fin_winglet", -5), ("wing1000_fin_freeflight", 0), ("wing2500_winglet_motor_flaperon", -5), ("wing1000_vtail_motor", 0)])
def test_surface_is_closed_and_carries_a_boundary_layer(name, delta):
    s = CG.Shape(os.path.join(ROOT, "designs", name + ".scad"), "coarse"); V, T, S, info = s.grid(delta)
    wrong, rim = CG.check(V, T, S)
    assert wrong == 0 and len(rim) > 50 and (V[:, 1] >= -1e-9).all()
    b = V[:, 1].max()/(s.h["span"]/2); assert 0.97 < b < (1.15 if s.h["winglet"] else 1.01) and info["volume"] > 0      # (winglets lean outwards)
    assert set(s.parts) == {"body", "wing"} | ({"fin"} if s.f and not s.vee else set()) | ({"vtail"} if s.vee else set()) | ({"winglet"} if s.h["winglet"] else set())
    tc = corners(s.cells); Q = np.array([c for c in s.cells if len(c) == 4])
    E = np.unique(np.sort(np.concatenate([Q[:, [i, (i + 1) % 4]] for i in range(4)]), axis=1), axis=0)
    V, moved = CM.fair(V, tc, S); assert moved < 0.004*s.h["span"]
    L, bad = CM.march(V, tc, S, 0.02, 1.2, 28, edges=E, width=1.2*s.h["span"]/1000, test=tc, quads=Q, cells=s.cells)
    assert bad == 0 and len(L) == 29 and not len(CM.crossing(L[-1], CM.tops(L, s.cells)))
    assert np.median(np.linalg.norm(L[1] - L[0], axis=1)) == pytest.approx(0.02, rel=0.2)


def test_elevon_goes_down_with_a_positive_deflection():
    s = CG.Shape(os.path.join(ROOT, "designs", "wing1000_fin_motor.scad"), "coarse"); A, B = s.grid(0)[0], s.grid(10)[0]; d = B - A
    assert d[:, 2].min() < -3 and d[:, 2].max() < 0.5 and np.abs(d[A[:, 1] < s.h["bw"] - 1]).max() < 0.01


def test_stretching_hits_both_ends():
    for n, a, b in ((56, 0.002, 0.005), (40, 0.003, 0.03), (20, 0.05, 0.05)):
        x = CG.vinokur(n, a, b); assert x[0] == 0 and x[-1] == pytest.approx(1) and (np.diff(x) > 0).all()
        assert x[1] == pytest.approx(a, rel=0.25) and 1 - x[-2] == pytest.approx(b, rel=0.25)
    p = CG.spread(2, 10, 0.1, 0.3, 1.0); assert p[0] == 2 and p[-1] == 10 and np.diff(p).max() < 1.1 and p[1] - p[0] < 0.15


def test_crossing_finds_the_cut_triangles_only():
    F = np.array([[0, 0, 0], [4, 0, 0], [0, 4, 0], [1, 1, -1], [1, 1, 1], [1, 3, 1], [9, 9, 9], [10, 9, 9], [9, 10, 9.0]]); T = np.array([[0, 1, 2], [3, 4, 5], [6, 7, 8]])
    assert CM.crossing(F, T).tolist() == [0, 1, 2, 3, 4, 5] and not len(CM.crossing(F, T[[0, 2]]))


def test_split_takes_the_diagonal_that_keeps_the_top_outside():
    P = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0.0]]); Q = P + [0, 0, 1]; C = np.array([[0, 1, 2, 3]]); Q[0, 2] = Q[2, 2] = 0.2
    d, v = CM.split(P, Q, C); u, w = CM.split(P, P + [0, 0, 1], C)
    assert not d[0] and v[0] > 0.1 and w[0] == pytest.approx(1)      # (corners 1 and 3 stand higher: the ridge between them)
    assert CM._hex_ok(P, P + [0, 0, 1], C)[0] and not CM._hex_ok(P, P - [0, 0, 1], C)[0]


def blocks(d, name, dt):
    b = open(os.path.join(d, name), "rb").read(); i = b.index(b"}\n") + 2; out = []
    while m := re.compile(rb"\s*(\d+)\s*\(").match(b, i):
        w = int(m.group(1))*(24 if dt == "<f8" else 4); out.append(np.frombuffer(b[m.end():m.end() + w], dt)); i = m.end() + w + 1
    return out


def test_polymesh_of_half_a_shell(tmp_path):
    """two layers of cells on half a ball, no tetrahedra: patches, upper-triangular order, every cell closed, the volume"""
    nt, nf = 8, 9; th = np.linspace(0, np.pi, nt + 1)[1:-1]; ph = np.linspace(0, np.pi, nf)
    B = np.array([[0, 0, 1.0]] + [[np.sin(t)*np.cos(f), np.sin(t)*np.sin(f), np.cos(t)] for t in th for f in ph] + [[0, 0, -1.0]]); n = lambda i, k: 1 + i*nf + k
    B[np.abs(B[:, 1]) < 1e-12, 1] = 0; end = len(B) - 1
    cells = [(0, n(0, k), n(0, k + 1)) for k in range(nf - 1)] + [(end, n(nt - 2, k + 1), n(nt - 2, k)) for k in range(nf - 1)]
    cells += [(n(i, k), n(i + 1, k), n(i + 1, k + 1), n(i, k + 1)) for i in range(nt - 2) for k in range(nf - 1)]
    L = [B, 1.2*B, 1.5*B]; T = CM.tops(L, cells); N = len(B); d = str(tmp_path / "polyMesh")
    r = CM.write_foam(d, np.concatenate(L), 2, cells, np.array(["wing"]*len(cells)), T, np.zeros((0, 4), int), np.zeros((0, 3), int), T + 2*N, scale=1)
    assert r["cells"] == 2*len(cells) and r["patches"] == ["wing"]
    X = blocks(d, "points", "<f8")[0].reshape(-1, 3); of, fl = blocks(d, "faces", "<i4"); own, nb = blocks(d, "owner", "<i4")[0], blocks(d, "neighbour", "<i4")[0]
    assert (own[:len(nb)] < nb).all() and (np.diff(own[:len(nb)].astype(int)*10**6 + nb) > 0).all()
    A = np.zeros((r["cells"], 3)); vol = np.zeros(r["cells"])
    for f in range(len(own)):
        p = X[fl[of[f]:of[f + 1]]]; c = p.mean(0)
        for a, b in zip(p, np.roll(p, -1, axis=0)):
            s = np.cross(a - c, b - c)/2; v = s @ ((a + b + c)/3)/3
            for q, sg in ((own[f], 1),) + (((nb[f], -1),) if f < len(nb) else ()): A[q] += sg*s; vol[q] += sg*v
    assert np.abs(A).max() < 1e-12 and vol.min() > 0
    ball = 2*np.pi/3*(1.5**3 - 1); assert 0.85*ball < vol.sum() < ball
    z = np.array(open(os.path.join(d, "faceZones")).read().split("(\n")[2].split(")")[0].split(), int)      # (the faces decomposePar must not cut)
    assert len(z) == len(cells) and (nb[z] - own[z] == len(cells)).all()
    b = open(os.path.join(d, "boundary")).read(); k = [int(x) for x in re.findall(r"nFaces (\d+)", b)]
    assert re.findall(r"^    (\w+)$", b, re.M) == ["wing", "symmetry", "far"] and k == [len(cells), 2*2*nt, len(T)] and sum(k) + len(nb) == len(own)


def test_whole_mesh_with_gmsh(tmp_path):
    """in a process of its own with a time limit: Gmsh 4.15 waited for itself for ever in the first size field"""
    if not OF.gmsh_found(): pytest.skip("no Gmsh")
    d = tmp_path / "polyMesh"; code = ("import sys; sys.path.insert(0, 'tools'); import cfd_geom as G, cfd_mesh as M; s = G.Shape('designs/wing1000_fin_motor.scad', 'coarse'); "
                                       f"print('cells', M.build(s, s.grid(0.0)[:3], {str(d)!r}, 0.02, 1.2, 28)['cells'])")
    r = subprocess.run([sys.executable, "-W", "ignore", "-c", code], cwd=ROOT, capture_output=True, text=True, timeout=240); assert r.returncode == 0, r.stderr[-800:]
    assert 250e3 < int(r.stdout.split("cells")[-1]) < 400e3 and (d / "faceZones").exists()


def test_forces_become_coefficients():
    """1 N up and 0.1 N back (wind axes) on half the aircraft, nose-up moment +"""
    a = np.radians(5); D, L = 0.1, 1.0; F = [D*np.cos(a) - L*np.sin(a), 0, D*np.sin(a) + L*np.cos(a)]
    row = np.r_[7, F, np.array(F)*0.75, np.array(F)*0.25, [0, 0.2, 0], [0]*6][None]; c = cfd.coeffs(row, 5.0, 2.0, 0.5)[0]
    assert c == pytest.approx([2*L, 2*D, 2*0.2/0.5, 2*D*0.75, 2*D*0.25])
    m, sd, dr = cfd.settle(np.c_[np.arange(10), np.arange(10), np.ones(10)], 5); assert m.tolist() == [7.5, 1] and dr.tolist() == [2, 0]


def linear(de):
    return [dict(de=de, alpha=a, CL=0.08*a + 0.01*de, CD=0.02 + 0.05*(0.08*a + 0.01*de)**2, Cm=0.02 - 0.1*(0.08*a) - 0.008*de) for a in (1.0, 3.0, 5.0, 7.0)]


def test_trim_lies_where_the_moment_vanishes():
    q = cfd.trimmed(linear(0.0), linear(-4.0), 10.0, 0.2)
    assert len(q) > 10
    for r in q:
        assert 0.02 - 0.1*0.08*r["alpha"] - 0.008*r["de"] == pytest.approx(0, abs=2e-4)
        assert r["V"]**2*0.5*cfd.RHO*0.2*r["CL"] == pytest.approx(10) and r["sink"] == pytest.approx(r["V"]/r["LD"])
    cla, k = cfd.slope(linear(0.0)); assert cla == pytest.approx(0.08) and k == pytest.approx(-0.1)


def test_restart_turns_the_wind(tmp_path):
    for p in ("processor0", "processor1"):
        (tmp_path / p / "700").mkdir(parents=True); (tmp_path / p / "0").mkdir(); (tmp_path / p / "700" / "U").write_bytes(b"\xff\x00 freestreamValue uniform (1 0 0); \xfe")
    cfd.turn(str(tmp_path), 90.0); b = (tmp_path / "processor1" / "700" / "U").read_bytes()
    assert b.startswith(b"\xff\x00") and b.endswith(b"\xfe") and re.search(rb"uniform \(\S+ 0 1\);", b)


def test_without_openfoam_it_is_skipped(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("FW_EXTERNAL", "0"); assert OF.found() is None
    monkeypatch.setattr("sys.argv", ["cfd.py", os.path.join(ROOT, "designs", "wing1000_fin_motor.scad"), "--out", str(tmp_path)]); cfd.main()
    assert "install_openfoam.py" in (tmp_path / "cfd.md").read_text() and "OpenFOAM" in capsys.readouterr().err
