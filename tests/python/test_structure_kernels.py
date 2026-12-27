# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Analytic checks of the structural and unsteady-aero kernels: thin-walled and solid section properties
(fem_wing, joiner_fem), Glauert's flapped plate, Theodorsen's function and strip matrices (aeroelastic), the
Hermite beam stiffness, Kussner's gust build-up (flight_dyn) and the plane-stress Q4 element (fem_holes)."""
import math

import numpy as np
import pytest
from shapely.geometry import Point, Polygon, box

import aeroelastic as AE
import fem_holes as FH
import fem_wing as F
import flight_dyn as FD
import joiner_fem as JF


def rect_ring(b, h, x0=0.0, y0=0.0):
    return [(x0, y0), (x0 + b, y0), (x0 + b, y0 + h), (x0, y0 + h)]


def circle_ring(r, n=720):
    t = np.linspace(0, 2*math.pi, n, endpoint=False)
    return np.c_[r*np.cos(t), r*np.sin(t)]


# ---------------------------------------------------------------- thin-walled sections
class TestThinWall:
    def test_rectangle_box(self):
        b, h, t = 40.0, 10.0, 0.5
        s = F.thin_wall(rect_ring(b, h, 3.0, -2.0), t)
        assert s["A"] == pytest.approx(2*(b + h)*t)
        assert s["per"] == pytest.approx(2*(b + h))
        assert (s["xc"], s["yc"]) == pytest.approx((3 + b/2, -2 + h/2))
        # two flanges b at +-h/2 plus two webs h: I = t h^2 b/2 + t h^3/6
        assert s["Iz"] == pytest.approx(t*h*h*b/2 + t*h**3/6)
        assert s["Iy"] == pytest.approx(t*b*b*h/2 + t*b**3/6)
        assert s["Ae"] == pytest.approx(b*h)
        assert s["J"] == pytest.approx(4*(b*h)**2*t/(2*(b + h)))
        assert (s["cy"], s["cx"]) == pytest.approx((h/2, b/2))

    def test_circular_tube(self):
        r, t = 10.0, 0.4
        s = F.thin_wall(circle_ring(r), t)
        assert s["Iz"] == pytest.approx(math.pi*r**3*t, rel=1e-4)
        assert s["Iy"] == pytest.approx(s["Iz"], rel=1e-9)
        assert s["J"] == pytest.approx(2*math.pi*r**3*t, rel=1e-4)    # Bredt = polar for a thin circle
        assert s["Ae"] == pytest.approx(math.pi*r*r, rel=1e-4)

    def test_orientation_independent(self):
        ring = rect_ring(30, 8)
        a, b = F.thin_wall(ring, 0.45), F.thin_wall(ring[::-1], 0.45)
        for k in ("A", "Iz", "Iy", "J", "Ae"):
            assert a[k] == pytest.approx(b[k])

    def test_rod_section(self):
        s = F.rod_sec(4.0, 2.0)
        assert s["A"] == pytest.approx(math.pi/4*(16 - 4))
        assert s["I"] == pytest.approx(math.pi/64*(256 - 16))
        assert s["J"] == pytest.approx(2*s["I"]) and s["ro"] == 2.0
        assert F.rod_sec(3.0, 0.0)["I"] == pytest.approx(math.pi*81/64)

    def test_thickness_at(self):
        ring = rect_ring(50, 12)
        assert F.thickness_at(ring, 25) == pytest.approx(12)
        assert F.thickness_at(ring, 80) == 0
        tri = [(0, 0), (10, 5), (10, -5)]          # a wedge opening aft: depth grows linearly
        assert F.thickness_at(tri, 5) == pytest.approx(5)

    def test_polygon_I(self):
        P = box(0, -3, 20, 3)
        assert F.polygon_I(P, 0.0) == pytest.approx(20*6**3/12)
        hollow = box(0, -3, 20, 3).difference(box(2, -1, 18, 1))
        assert F.polygon_I(hollow, 0.0) == pytest.approx(20*216/12 - 16*8/12)
        # parallel axis
        assert F.polygon_I(P, 1.0) == pytest.approx(20*216/12 + 120*1.0)


class TestJoinerSections:
    def test_poly_props_rectangle(self):
        p = JF.poly_props(box(1, 2, 11, 6))          # 10 wide, 4 high
        assert p["A"] == pytest.approx(40) and (p["u"], p["v"]) == pytest.approx((6, 4))
        assert p["Iz"] == pytest.approx(10*4**3/12) and p["Iy"] == pytest.approx(4*10**3/12)
        assert p["J"] == pytest.approx(0.5*(p["Iz"] + p["Iy"]))
        assert (p["cz"], p["cy"]) == pytest.approx((2, 5))

    def test_poly_props_disc_and_empty(self):
        p = JF.poly_props(Point(0, 0).buffer(5, quad_segs=256))
        assert p["Iz"] == pytest.approx(math.pi*5**4/4, rel=1e-3)
        assert JF.poly_props(Polygon()) is None

    def test_line_props_matches_thin_wall(self):
        ring = rect_ring(40, 10)
        segs = list(zip(ring, ring[1:] + ring[:1]))
        a, b = JF.line_props(segs, 0.5), F.thin_wall(ring, 0.5)
        for k in ("A", "xc", "yc", "Iz", "Iy"):
            assert a[k] == pytest.approx(b[k])
        assert a["J"] == pytest.approx(2*50*0.5**3/3)      # open-section St Venant


# ---------------------------------------------------------------- Glauert flapped plate
class TestFlapLoad:
    def test_alpha_only_flat_plate(self):
        # whole plate (E -> 1) at alpha: normal force 2 pi alpha (per q c), centre of pressure at c/4
        E = 1 - 1e-7
        N, xcp = F.flap_load(E, 0.05, 0.0)
        assert N == pytest.approx(2*math.pi*0.05, rel=2e-3)
        assert (1 - E) + xcp*E == pytest.approx(0.25, abs=2e-3)

    def test_linear_in_inputs(self):
        N1, _ = F.flap_load(0.25, 0.0, 0.05)
        N2, _ = F.flap_load(0.25, 0.0, 0.10)
        assert N2 == pytest.approx(2*N1, rel=1e-9)

    def test_flap_load_inside_flap(self):
        for E in (0.15, 0.25, 0.4):
            N, xcp = F.flap_load(E, 0.03, 0.08)
            assert N > 0 and 0 < xcp < 0.6


# ---------------------------------------------------------------- Theodorsen
class TestTheodorsen:
    def test_limits(self):
        assert AE.theo_C(0.0) == 1
        assert abs(AE.theo_C(1e3) - 0.5) < 1e-3

    @pytest.mark.parametrize("k, F_, G_", [(0.1, 0.832, -0.172), (0.5, 0.598, -0.151), (1.0, 0.539, -0.100)])
    def test_tabulated(self, k, F_, G_):
        C = AE.theo_C(k)
        assert C.real == pytest.approx(F_, abs=2e-3) and C.imag == pytest.approx(G_, abs=2e-3)

    def test_tfun_no_flap_at_te(self):
        # hinge at the trailing edge (c = 1): the flap has no chord, its T-functions vanish
        T = AE.tfun(0.0, 1.0)
        for k in (1, 3, 4, 5, 7, 8, 10, 11):
            assert T[k] == pytest.approx(0.0, abs=1e-12)

    def test_self_test(self):
        AE.self_test()

    def test_steady_lift_slope(self):
        b, V = 0.1, 15.0
        A = AE.strip_matrix3(b, -0.5, 0.5, V, 0.0)      # elastic axis at the quarter chord
        q = 0.5*AE.RHO*V*V
        assert -A[0, 1] == pytest.approx(2*math.pi*q*2*b)   # lift per alpha = 2 pi q c
        assert A[1, 1] == pytest.approx(0.0, abs=1e-9)      # no moment about c/4
        A1 = AE.strip_matrix3(b, -0.5, 0.5, V, 0.0, f=0.8)
        assert A1[0, 1] == pytest.approx(0.8*A[0, 1])

    def test_strip_matrix_shapes(self):
        assert AE.strip_matrix(0.1, 0.0, 0.5, 12, 5.0).shape == (4, 4)
        assert np.all(AE.strip_matrix(0.1, 0.0, 0.5, 12, 5.0, flap=False)[:, 2:] == 0)


class TestBeamK:
    def test_cantilever_tip(self):
        n, L, EI, GJ, P, Tq = 6, 300.0, 2e6, 1e6, 1.5, 20.0
        nodes = np.linspace(0, L, n)
        K = AE.beam_K(nodes, np.full(n - 1, EI), np.full(n - 1, GJ), 1.0)
        assert np.allclose(K, K.T)
        f = np.zeros(3*n); f[-3] = P; f[-1] = Tq
        u = np.zeros(3*n); u[3:] = np.linalg.solve(K[3:, 3:], f[3:])
        assert u[-3] == pytest.approx(P*L**3/(3*EI))
        assert u[-2] == pytest.approx(P*L**2/(2*EI))
        assert u[-1] == pytest.approx(Tq*L/GJ)

    def test_sweep_lengthens(self):
        nodes = np.linspace(0, 100, 3); c = math.cos(math.radians(30))
        K0 = AE.beam_K(nodes, [1e5]*2, [1e5]*2, 1.0); K1 = AE.beam_K(nodes, [1e5]*2, [1e5]*2, c)
        assert K1[2, 2] == pytest.approx(K0[2, 2]*c)


# ---------------------------------------------------------------- gusts
class TestKussner:
    def test_step(self):
        b, V = 0.1, 12.0
        t = np.linspace(0, 0.5, 5001); u = np.ones_like(t)
        y = FD.kussner(u, t, b, V)
        s = V*t/b
        exact = 1 - 0.5*np.exp(-0.13*s) - 0.5*np.exp(-s)
        assert np.max(np.abs(y[50:] - exact[50:])) < 0.01
        assert y[-1] == pytest.approx(1.0, abs=0.01)

    def test_linear(self):
        t = np.linspace(0, 0.2, 400); u = np.sin(30*t)
        assert np.allclose(FD.kussner(2*u, t, 0.1, 10), 2*FD.kussner(u, t, 0.1, 10))

    def test_qs_strip_restores_theodorsen(self):
        st = dict(b=0.1, a=-0.3, c=0.5, f=0.9, eta=0.8, flap=True)
        orig = AE.theo_C
        A0, A1, A2 = FD.qs_strip(st, 12.0)
        assert AE.theo_C is orig
        # quasi-steady at w = 0 is the steady matrix
        assert np.allclose(A0, AE.strip_matrix(0.1, -0.3, 0.5, 12.0, 0.0, 0.9, 0.8).real)
        n0, n1, n2, c, q0, q1 = FD.circ_split(st, 12.0)
        assert np.allclose(np.outer(c, q0), A0 - n0, atol=1e-9*np.abs(A0).max())


# ---------------------------------------------------------------- rib web Q4
class TestQ4:
    def test_rigid_modes_and_symmetry(self):
        K, S = FH.q4(2.0, 1.0, 3000.0, 0.35, 0.45)
        assert np.allclose(K, K.T)
        ev = np.linalg.eigvalsh(K)
        assert np.sum(ev < 1e-9*ev.max()) == 3             # two translations, one rotation
        tx = np.tile([1.0, 0.0], 4)
        assert np.allclose(K @ tx, 0) and np.allclose(S @ tx, 0)

    def test_patch_uniform_strain(self):
        dx, dy, E, nu = 2.0, 1.0, 3000.0, 0.3
        K, S = FH.q4(dx, dy, E, nu, 1.0)
        xy = np.array([[-dx/2, -dy/2], [dx/2, -dy/2], [dx/2, dy/2], [-dx/2, dy/2]])
        eps = 1e-3
        u = np.zeros(8); u[0::2] = eps*xy[:, 0]            # uniaxial strain in x
        sx, sy, txy = S @ u
        assert sx == pytest.approx(E/(1 - nu*nu)*eps) and sy == pytest.approx(nu*sx) and txy == pytest.approx(0)
        # nodal forces of a uniform stress are its edge resultants
        f = K @ u
        assert f[2] == pytest.approx(sx*dy/2) and f[0] == pytest.approx(-sx*dy/2)

    def test_hole_area(self):
        assert FH.hole_area(5, 2) == 4*5*2 - 2*4
        assert FH.hole_area(3, 3) == pytest.approx(18)      # a diamond: 2 a^2

    def test_web_fe_hole_softens(self):
        kw = dict(L=40.0, t=10.0, tw=0.45, E=3000.0, h=1.0)
        full = FH.web_fe(a=0.0, b=0.0, **kw)
        holed = FH.web_fe(a=12.0, b=3.5, **kw)
        assert holed["k"] < full["k"]
        assert holed["shear"]["s1i"].max() > full["shear"]["s1i"].max()
        nx, ny, dx, dy, act = holed["mesh"]
        assert act.sum() < nx*ny and full["mesh"][4].all()
        # pure shear of the full web: tau ~ q / tw in the middle
        assert np.median(full["shear"]["tau"]) == pytest.approx(1/0.45, rel=0.15)

    def test_interp(self):
        tab = [dict(t=5, k=1.0), dict(t=10, k=3.0)]
        assert FH.interp(tab, "k", 7.5) == 2.0 and FH.interp(tab, "k", 20) == 3.0
