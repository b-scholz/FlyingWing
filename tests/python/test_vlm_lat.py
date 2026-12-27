# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/vlm_lat.py: the vortex kernels against Biot-Savart closed forms, the lattice on simple wings (symmetry, the
sign of the dihedral effect of sweep) and AVL 3.40 reference values (recorded from AVL on the same wings: the
lattice ports AVL's model, so it must reproduce them without AVL being installed)."""
import numpy as np
import pytest
import aerosandbox as asb

import vlm_lat as VL


# ---------------------------------------------------------------- kernels
def test_long_segment_is_an_infinite_line():
    """unit vortex along +y, point at distance r: v = (e_y x e_r) / (2 pi r) (right-hand rule)"""
    A, B = np.array([[0, -1e4, 0.0]]), np.array([[0, 1e4, 0.0]])
    X = np.array([[0.0, 0, 0.5], [2.0, 3, 0]])
    v = VL._seg_vel(X, A, B)[:, 0]
    np.testing.assert_allclose(v[0], [1/(2*np.pi*0.5), 0, 0], rtol=1e-6, atol=1e-12)   # e_y x e_z = +e_x
    np.testing.assert_allclose(np.linalg.norm(v[1]), 1/(2*np.pi*2.0), rtol=1e-6)


def test_segment_closed_form_at_the_perpendicular_bisector():
    """finite segment of half length a, point at distance h on its bisector: |v| = a / (2 pi h sqrt(a^2 + h^2))"""
    a, h = 0.3, 0.2
    v = VL._seg_vel(np.array([[0, 0, h]]), np.array([[0, -a, 0.0]]), np.array([[0, a, 0.0]]))[0, 0]
    assert np.linalg.norm(v) == pytest.approx(a/(2*np.pi*h*np.hypot(a, h)))


def test_segment_on_its_own_line_induces_nothing():
    A, B = np.array([[0, 0, 0.0]]), np.array([[1, 0, 0.0]])
    X = np.array([[0.5, 0, 0], [3.0, 0, 0], [-2.0, 0, 0]])
    np.testing.assert_array_equal(VL._seg_vel(X, A, B), 0)


def test_semi_infinite_is_half_an_infinite_line_at_its_start():
    """at the plane through its start, a semi-infinite vortex induces half of the infinite line's velocity"""
    v = VL._semi_vel(np.array([[0.0, 0, 0.4]]), np.array([[0.0, 0, 0]]), np.array([1.0, 0, 0]))[0, 0]
    assert np.linalg.norm(v) == pytest.approx(0.5/(2*np.pi*0.4))


def test_semi_infinite_matches_a_long_segment():
    X = np.array([[0.3, 0.2, -0.1], [-1.0, 0.5, 0.2]])
    s = VL._semi_vel(X, np.array([[0.0, 0, 0]]), np.array([1.0, 0, 0]))[:, 0]
    f = VL._seg_vel(X, np.array([[0.0, 0, 0]]), np.array([[1e6, 0, 0]]))[:, 0]
    np.testing.assert_allclose(s, f, rtol=1e-5, atol=1e-12)


def test_cspace_matches_avl_cosine_spacing():
    xv, xc = VL._cspace(4)
    assert np.all(np.diff(xv) > 0) and np.all(np.diff(xc) > 0)
    assert np.all((xv > 0) & (xv < 1)) and np.all((xc > 0) & (xc < 1))
    assert np.all(xv < xc)                                    # each bound vortex ahead of its control point
    d = np.pi/18; th = (4*np.arange(1, 5) - 3)*d               # sgutil.f CSPACER, NVC 4, CSPACE 1
    np.testing.assert_allclose(xv, 0.5*(1 - np.cos(th + d)))
    np.testing.assert_allclose(xc, 0.5*(1 - np.cos(th + 3*d)))


# ---------------------------------------------------------------- lattice on simple wings
def wing(af="naca0012", sweep=0.0, ns=12):
    xs = [asb.WingXSec(xyz_le=[abs(y)*np.tan(np.radians(sweep)), y, 0], chord=0.25 - 0.1*abs(y)/0.5, airfoil=asb.Airfoil(af))
          for y in np.linspace(-0.5, 0.5, 2*ns + 1)]
    w = asb.Wing(xsecs=xs, symmetric=False)
    return asb.Airplane(wings=[w], s_ref=w.area(), c_ref=w.mean_aerodynamic_chord(), b_ref=1.0)


def coeffs(ap, lt, alpha, beta=0.0, p=0.0, r=0.0):
    op = asb.OperatingPoint(velocity=10, alpha=alpha, beta=beta, p=p, r=r)
    G, F, M = lt.solve(op)
    Fb = op.convert_axes(*F, from_axes="geometry", to_axes="body")
    Fw = op.convert_axes(*Fb, from_axes="body", to_axes="wind")
    Mb = op.convert_axes(*M, from_axes="geometry", to_axes="body")
    q = 0.5*VL.RHO*100*ap.s_ref
    return dict(CL=-Fw[2]/q, CY=Fb[1]/q, Cl=Mb[0]/q/ap.b_ref, Cn=Mb[2]/q/ap.b_ref, G=G)


def stab(c0, c1, alpha, db):
    """stability-axis Cl_beta, Cn_beta per rad from two runs db deg apart"""
    ca, sa = np.cos(np.radians(alpha)), np.sin(np.radians(alpha))
    dl, dn = (c1["Cl"] - c0["Cl"])/np.radians(db), (c1["Cn"] - c0["Cn"])/np.radians(db)
    return dl*ca + dn*sa, -dl*sa + dn*ca


@pytest.fixture(scope="module", params=["avl", "surface"])
def flat(request):
    ap = wing(sweep=20.0)
    return ap, VL.Lattice(ap, 6, request.param)


def test_symmetric_flight_has_no_lateral_moments(flat):
    ap, lt = flat
    c = coeffs(ap, lt, 4.0)
    assert abs(c["Cl"]) < 1e-10 and abs(c["Cn"]) < 1e-10 and abs(c["CY"]) < 1e-10
    G = c["G"].reshape(lt.ns, lt.nc)
    np.testing.assert_allclose(G, G[::-1], rtol=1e-8, atol=1e-12)    # the span load is symmetric


def test_lift_grows_linearly_with_alpha_and_is_zero_at_zero(flat):
    ap, lt = flat
    cl = [coeffs(ap, lt, a)["CL"] for a in (0.0, 2.0, 4.0)]
    assert abs(cl[0]) < 1e-10
    assert cl[2] == pytest.approx(2*cl[1], rel=2e-3)
    cla = cl[1]/np.radians(2)
    assert 3.0 < cla < 2*np.pi                                 # a finite wing: below the 2D slope


def test_sweep_gives_a_stable_dihedral_effect():
    """Cl_beta < 0 grows with sweep and with CL; Cn_beta > 0 (both from the chordwise legs, which the bound-leg-only
    model misses)"""
    def clb(sweep, alpha):
        ap = wing(sweep=sweep); lt = VL.Lattice(ap, 6)
        return stab(coeffs(ap, lt, alpha), coeffs(ap, lt, alpha, beta=1.0), alpha, 1.0)
    l0, n0 = clb(0.0, 4.0); l20, n20 = clb(20.0, 4.0); l20b, _ = clb(20.0, 8.0)
    assert l20 < l0 < 0 and l20b < l20
    assert n20 > 0


def test_roll_damping_is_negative(flat):
    ap, lt = flat
    c0, cp = coeffs(ap, lt, 4.0), coeffs(ap, lt, 4.0, p=0.5)
    clp = (cp["Cl"] - c0["Cl"])/(0.5*ap.b_ref/(2*10))
    assert -0.7 < clp < -0.3


# reference: AVL 3.40 on these wings (nc 8, 24 strips per side, CLAF 1), recorded with tools/vlm_lat.py's comparison
AVL_REF = [  # airfoil, sweep, CL, Cl_beta, Cn_beta (stability axes, per rad) at alpha 4
    ("naca0012", 0.0, 0.2853, -0.0327, 0.00229),
    ("naca0012", 20.0, 0.2811, -0.0539, 0.00377),
    ("naca4412", 0.0, 0.5974, -0.0381, 0.00226),
    ("naca4412", 20.0, 0.5910, -0.1030, 0.00756),
]


@pytest.mark.slow
@pytest.mark.parametrize("af,sweep,CL,clb,cnb", AVL_REF, ids=[f"{a}-sweep{s:g}" for a, s, *_ in AVL_REF])
def test_reproduces_avl(af, sweep, CL, clb, cnb):
    ap = wing(af, sweep, ns=24); lt = VL.Lattice(ap, 8, "avl")
    c0, c1 = coeffs(ap, lt, 4.0), coeffs(ap, lt, 4.0, beta=1.0)
    l, n = stab(c0, c1, 4.0, 1.0)
    assert c0["CL"] == pytest.approx(CL, abs=0.001)
    assert l == pytest.approx(clb, abs=0.0003)
    assert n == pytest.approx(cnb, abs=0.00005)
