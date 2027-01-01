# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/check_parts.py: mesh slicing and the vase-print support model on hand-built meshes (no OpenSCAD)."""
import numpy as np
import pytest
from shapely.geometry import Polygon, box

import check_parts as CP


def box_mesh(x0, y0, z0, x1, y1, z1):
    """closed, outward-oriented triangle mesh (12 x 3 x 3) of an axis-aligned box"""
    v = np.array([[x, y, z] for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)], float)
    # vertex index: x + 2 y + 4 z (0/1 each)
    quads = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    tris = [t for a, b, c, d in quads for t in ((a, b, c), (a, c, d))]
    return v[np.array(tris)]


def tube_mesh(outer, inner, z0, z1):
    """a square tube: the outer box with the inner one (reversed faces) inside"""
    o = box_mesh(-outer, -outer, z0, outer, outer, z1)
    i = box_mesh(-inner, -inner, z0 - 1, inner, inner, z1 + 1)[:, ::-1]
    return np.concatenate([o, i])


def test_box_mesh_is_closed_and_outward():
    T = box_mesh(0, 0, 0, 1, 2, 3)
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    c = T.mean(1) - np.array([0.5, 1, 1.5])
    assert (np.einsum("ij,ij->i", n, c) > 0).all()          # every normal points away from the centre
    vol = np.einsum("ij,ij->i", T[:, 0], np.cross(T[:, 1], T[:, 2])).sum()/6
    assert vol == pytest.approx(6.0)


def test_slice_loops_of_a_box_is_its_rectangle():
    loops = CP.slice_loops(box_mesh(0, 0, 0, 4, 2, 5), 2.5)
    assert len(loops) == 1
    p = Polygon(loops[0])
    assert p.area == pytest.approx(8.0) and p.length == pytest.approx(12.0)


@pytest.mark.parametrize("z", [0.0, 5.0])
def test_slice_on_a_vertex_plane(z):
    """vertices exactly on the plane count as above it: at the bottom face every vertex is "above" (no cut), at the
    top face the walls still cross the plane (one loop, the full rectangle) - no double or broken loops either way"""
    loops = CP.slice_loops(box_mesh(0, 0, 0, 4, 2, 5), z)
    assert len(loops) == (0 if z == 0 else 1)
    if loops:
        assert Polygon(loops[0]).area == pytest.approx(8.0)


def test_slice_outside_the_mesh_is_empty():
    assert CP.slice_loops(box_mesh(0, 0, 0, 1, 1, 1), 3) == []


def test_section_fills_even_odd_and_shrinks_by_half_a_line():
    T = tube_mesh(10, 8, 0, 20)
    g, isl = CP.section(T, 10, 0.4)
    assert g.area == pytest.approx(20*20 - 16*16)            # the hole stays a hole
    assert len(isl) == 1
    assert isl[0].area == pytest.approx((19.6**2 - 16.4**2), rel=1e-3)   # bevelled shrink by lw / 2 on both walls


def test_islands_counts_separate_parts():
    T = np.concatenate([box_mesh(0, 0, 0, 2, 2, 4), box_mesh(5, 0, 0, 7, 2, 4)])
    n, area = CP.islands(T, 2, 0.4)
    assert n == 2 and area == pytest.approx(8.0)


def test_band_is_one_line_wide():
    g = box(0, 0, 10, 10)
    b = CP.band(g, 0.5)
    assert b.area == pytest.approx(100 - 9*9)
    assert CP.band(None, 0.5) is None


LW, STEP = 0.45, 0.2


def ring(outer, inner=None):
    """a vase layer: a square outline (centred), optionally with a hole"""
    g = box(-outer, -outer, outer, outer)
    return g.difference(box(-inner, -inner, inner, inner)) if inner else g


def test_support_straight_wall_has_no_overhang():
    area, lone, bridges, show = CP.support(ring(10), ring(10), LW, STEP)
    assert (area, lone, bridges, show) == (0.0, 0, [], None)


def test_support_within_the_overhang_allowance_is_held():
    """a wall stepping out by less than step tan45 + lw/2 still rests on the line below"""
    allow = STEP*np.tan(np.radians(CP.OVERHANG_DEG)) + LW/2
    area, *_ = CP.support(ring(10 + 0.9*allow), ring(10), LW, STEP)
    assert area == 0.0


def test_support_large_step_out_overhangs():
    area, lone, bridges, show = CP.support(ring(12), ring(10), LW, STEP)
    assert area > 0 and show is not None
    assert area == pytest.approx(ring(12).difference(ring(12).buffer(-LW, join_style="bevel")).area, rel=0.05)


def test_support_unsupported_island_is_counted():
    g = ring(10).union(box(30, 30, 33, 33))                  # a new island far from the layer below
    area, lone, bridges, show = CP.support(g, ring(10), LW, STEP)
    assert lone == 1


def test_support_short_bridge_between_two_walls():
    """a line spanning a gap of a few mm, anchored on both sides, is a bridge and no overhang"""
    below = box(0, 0, 2, 10).union(box(6, 0, 8, 10))          # two pillars 4 mm apart
    above = box(0, 0, 8, 10)                                  # the layer closes over the gap
    area, lone, bridges, show = CP.support(above, below, LW, STEP)
    assert area == 0.0
    assert bridges and max(bridges) <= CP.BRIDGE_MAX


def test_support_without_layers():
    assert CP.support(None, ring(5), LW, STEP) == (0.0, 0, [], None)
    assert CP.support(ring(5), None, LW, STEP) == (0.0, 0, [], None)


def write_stl(path, T):
    a = np.zeros(len(T), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    a["v"] = T
    path.write_bytes(b"\0"*80 + np.uint32(len(T)).tobytes() + a.tobytes())
    return str(path)


BED = [250, 250, 250]


def test_geometry_cancels_a_flap_without_volume(tmp_path):
    T = box_mesh(0, 0, 0, 4, 2, 5)
    flap = T[:1]                                           # the same triangle facing both ways: bounds nothing
    r = CP.geometry("p", write_stl(tmp_path/"a.stl", np.concatenate([T, flap, flap[:, ::-1]])), BED)
    assert r["ok"], r["msg"]


@pytest.mark.parametrize("bad", ["hole", "doubled", "flipped"])
def test_geometry_still_fails_a_broken_mesh(tmp_path, bad):
    T = box_mesh(0, 0, 0, 4, 2, 5)
    B = {"hole": T[1:], "doubled": np.concatenate([T, T[:1]]), "flipped": np.concatenate([T[:1, ::-1], T[1:]])}[bad]
    r = CP.geometry("p", write_stl(tmp_path/"b.stl", B), BED)
    assert not r["ok"] and "not closed" in r["msg"]


def test_support_ignores_an_enclosed_speck_but_not_a_real_hole():
    plain = box(-10, -10, 10, 10)
    speck = plain.difference(box(-0.035, -0.25, 0.035, 0.25))   # 0.07 x 0.5 mm: smaller than one line both ways
    assert CP.support(speck, plain, 0.6, 0.2)[0] == 0
    hole = plain.difference(box(-2, -2, 2, 2))                  # its wall starts in the air
    assert CP.support(hole, plain, 0.6, 0.2)[0] > 10
    hair = plain.difference(box(-2, 0, 2, 0.004))               # 4 mm long, 0.004 mm wide: two faces that should be one
    assert CP.support(hair, plain, 0.6, 0.2)[0] == 0
    end = plain.difference(box(-0.9, 0, 0.9, 0.08))             # a rib slit's end, closed in on all sides
    assert CP.support(end, plain, 0.6, 0.2, amin=0.1)[0] == 0
    slit = plain.difference(box(-4, 0, 4, 0.05))                # an enclosed slit has two walls
    assert CP.support(slit, plain, 0.6, 0.2, amin=0.1)[0] > 0


def outline_mesh(P, z0, z1):
    """the side walls of a prism on the outline P (all a slice needs)"""
    q = np.roll(P, -1, axis=0); up = lambda p, z: np.c_[p, np.full(len(p), z)]
    return np.concatenate([np.stack([up(P, z0), up(q, z0), up(q, z1)], 1), np.stack([up(P, z0), up(q, z1), up(P, z1)], 1)])


def test_section_line_runs_through_a_waist_a_little_under_its_width():
    dumbbell = lambda w: np.array([(0, -2), (5, -2), (5, -w/2), (8, -w/2), (8, -2), (13, -2), (13, 2), (8, 2), (8, w/2), (5, w/2), (5, 2), (0, 2)], float)
    assert len(CP.section(outline_mesh(dumbbell(0.3995), 0, 4), 2, 0.4)[1]) == 1  # a line but for the rounding: one loop
    assert len(CP.section(outline_mesh(dumbbell(0.392), 0, 4), 2, 0.4)[1]) == 2   # 0.98: the slicers drop the smaller piece
    thin = np.concatenate([box_mesh(0, 0, 0, 5, 5, 4), box_mesh(8, 0, 0, 8.45, 5, 4)])
    assert len(CP.section(thin, 2, 0.4)[1]) == 2                                  # a thin piece of its own still counts


def write_stl(path, T):
    with open(path, "wb") as f:
        f.write(b"\0"*80 + np.uint32(len(T)).tobytes())
        a = np.zeros(len(T), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]); a["v"] = T; f.write(a.tobytes())
    return str(path)


def test_shrink_mitres_corners_as_the_slicers_do():
    # a notch with a sharp corner (60 deg) beside a wall 0.42 mm away: bevelled the line passes, mitred it is pinched
    P = np.array([(0, 0), (10, 0), (10, 4), (5.35, 4), (5, 0.62), (4.65, 4), (0, 4)], float)
    from shapely.geometry import Polygon as Pg
    g = Pg(P); n = lambda s: len(getattr(s, "geoms", [s]))
    assert n(g.buffer(-0.225, join_style="bevel")) == 1
    assert n(CP.shrink(g, 0.225)) == 1                                            # (sharper than the limit: cut square, 0.62 is enough)
    Q = P.copy(); Q[3], Q[5] = (7, 4), (3, 4); Q[4] = (5, 0.46)
    assert n(CP.shrink(Pg(Q), 0.225)) == 2 and n(Pg(Q).buffer(-0.225, join_style="bevel")) == 1
    square = Pg([(0, 0), (4, 0), (4, 4), (0, 4)])
    assert CP.shrink(square, 0.5).area == pytest.approx(9.0)                      # corners pointing out: as any offset


def test_vase_fails_on_a_void_without_a_wall(tmp_path):
    v = CP.vase("root", write_stl(tmp_path / "tube.stl", tube_mesh(10, 8, 0, 12)), 0.4, 0.2)
    assert v["void"] and not v["ok"] and not v["bad"]
    v = CP.vase("root", write_stl(tmp_path / "box.stl", box_mesh(-10, -10, 0, 10, 10, 12)), 0.4, 0.2)
    assert v["ok"]


def test_geometry_fails_on_a_piece_in_the_air(tmp_path):
    T = np.concatenate([box_mesh(0, 0, 0, 10, 10, 2), box_mesh(0, 0, 2.6, 10, 10, 4)])
    r = CP.geometry("servo_cover_left", write_stl(tmp_path / "loose.stl", T), [250, 250, 250])
    assert not r["ok"] and "in the air" in r["msg"]


def test_broken_lets_a_speck_pass_in_one_layer_but_not_in_a_row():
    row = lambda *n: [(0.2*i, k, 9.0) for i, k in enumerate(n)]
    assert CP.broken(row(1, 2, 1, 2, 2, 1), [0, 0.5, 0, 0.5, 0.5, 0]) == []
    assert len(CP.broken(row(1, 2, 1), [0, 5.0, 0])) == 1
    assert len(CP.broken(row(1, 2, 2, 2), [0, 0.5, 0.5, 0.5])) == 3


def test_shrink_passes_over_lines_between_outlines():
    from shapely.geometry import GeometryCollection, LineString
    g = GeometryCollection([box(0, 0, 10, 10), LineString([(12, 0), (15, 0)])])
    assert abs(CP.shrink(g, 0.3).area - 9.4**2) < 1e-6
