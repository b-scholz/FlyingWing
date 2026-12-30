# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/vlm_wing.py: thin-airfoil helpers (flap effectiveness, moments, camber-line cm) against closed forms, the
elevon deflection of section coordinates, the polar lookups."""
import numpy as np
import pytest

import vlm_wing as VW


def test_flap_theta_ends():
    assert VW.flap_theta(0.0) == pytest.approx(0.0)
    assert VW.flap_theta(1.0) == pytest.approx(np.pi)
    assert VW.flap_theta(0.5) == pytest.approx(np.pi/2)


def test_full_chord_flap_is_an_incidence_change():
    """hinge at the LE (h = 0): the whole section turns, dcl/ddelta = 2 pi, no cm_c/4 change"""
    assert VW.thin_dcl(0.0) == pytest.approx(2*np.pi)
    assert VW.thin_dcm(0.0) == pytest.approx(0.0, abs=1e-12)


def test_no_flap_does_nothing():
    assert VW.thin_dcl(1.0) == pytest.approx(0.0, abs=1e-12)
    assert VW.thin_dcm(1.0) == pytest.approx(0.0, abs=1e-12)


@pytest.mark.parametrize("cf", [0.1, 0.2, 0.25, 0.3, 0.5])
def test_flap_effectiveness_closed_form(cf):
    """Glauert (x = (1 - cos theta)/2): the hinge at x = h = 1 - cf has cos theta_h = 1 - 2 h;
    tau = 1 - (theta_h - sin theta_h)/pi, dcm_c/4 = -sin(theta_h)(1 - cos theta_h)/2"""
    h = 1 - cf; th = np.arccos(1 - 2*h)
    assert VW.thin_dcl(h) == pytest.approx(2*np.pi*(1 - (th - np.sin(th))/np.pi))
    assert VW.thin_dcm(h) == pytest.approx(-0.5*np.sin(th)*(1 - np.cos(th)))
    assert 0 < VW.thin_dcl(h) < 2*np.pi and VW.thin_dcm(h) < 0          # TE down: more lift, nose-down moment


def test_flap_effectiveness_grows_with_flap_chord():
    tau = [VW.thin_dcl(1 - cf) for cf in (0.1, 0.2, 0.3, 0.4)]
    assert np.all(np.diff(tau) > 0)


def test_cm_thin_of_a_flat_plate_is_zero():
    assert VW.cm_thin(np.zeros_like(VW.XS)) == pytest.approx(0.0, abs=1e-9)


def test_cm_thin_of_a_parabolic_camber_line():
    """z = 4 m x (1 - x): cm_c/4 = -pi m (thin-airfoil theory)"""
    m = 0.02
    assert VW.cm_thin(4*m*VW.XS*(1 - VW.XS)) == pytest.approx(-np.pi*m, rel=0.01)


def test_cm_thin_reflex_is_nose_up():
    """an S-shaped (reflexed) camber line - up ahead, down aft, the TE curling back up - has a positive cm_c/4"""
    x = VW.XS
    assert VW.cm_thin(0.02*np.sin(2*np.pi*x)) > 0
    assert VW.cm_thin(-0.02*np.sin(2*np.pi*x)) == pytest.approx(-VW.cm_thin(0.02*np.sin(2*np.pi*x)))   # linear in z


def symmetric_section(t=0.1):
    x = VW.XS; yt = 5*t*(0.2969*np.sqrt(x) - 0.126*x - 0.3516*x**2 + 0.2843*x**3 - 0.1036*x**4)
    return yt, -yt


def test_deflect_zero_returns_the_section():
    yu, yl = symmetric_section()
    c = VW.deflect(yu, yl, 0.75, 0.0)
    np.testing.assert_allclose(c[:len(VW.XS)][::-1], np.stack([VW.XS, yu], 1), atol=1e-12)


def test_deflect_moves_only_the_aft_part_and_keeps_lengths():
    yu, yl = symmetric_section(); h = 0.75
    c0, c = VW.deflect(yu, yl, h, 0.0), VW.deflect(yu, yl, h, 10.0)
    ahead = c0[:, 0] <= h
    np.testing.assert_allclose(c[ahead], c0[ahead], atol=1e-12)
    te = c[0]                                                  # (Selig order: starts at the upper TE)
    assert te[1] < 0                                           # + TE down
    pivot = np.array([h, 0.0])
    assert np.linalg.norm(c[0] - pivot) == pytest.approx(np.linalg.norm(c0[0] - pivot))
    assert np.degrees(np.arctan2(-(te - pivot)[1], (te - pivot)[0])) == pytest.approx(10.0 + np.degrees(np.arctan2(-(c0[0] - pivot)[1], (c0[0] - pivot)[0])))


def polar():
    """a polar entry as in the exported tables: [tc, cm, a0, Re list, cl list, cd[Re][cl], cl_max per Re]"""
    return [10, 0, -1, [50e3, 100e3, 200e3], [0.0, 0.5, 1.0],
            [[0.02, 0.03, 0.05], [0.015, 0.02, 0.04], [0.01, 0.015, 0.03]], [0.9, 1.0, 1.1]]


def test_pol_cd_at_the_table_points():
    P = polar()
    assert VW.pol_cd(P, 100e3, 0.5) == pytest.approx(0.02)
    assert VW.pol_cd(P, 50e3, 1.0) == pytest.approx(0.05)


def test_pol_cd_interpolates_in_log_re_and_clamps():
    P = polar()
    assert VW.pol_cd(P, np.sqrt(50e3*100e3), 0.0) == pytest.approx(0.0175)   # halfway in log Re
    assert VW.pol_cd(P, 1e3, 0.0) == pytest.approx(0.02)                     # below the table: the lowest Re
    assert VW.pol_cd(P, 1e7, 0.0) == pytest.approx(0.01)


def test_pol_clmax_and_sec_blend():
    P = polar()
    assert VW.pol_clmax(P, 150e3) == pytest.approx(1.05)
    Q = polar(); Q[6] = [1.3, 1.4, 1.5]
    assert VW.sec([P, Q], 0, 0.25, VW.pol_clmax, 100e3) == pytest.approx(0.75*1.0 + 0.25*1.4)
    assert VW.sec([P, Q], 1, 0.7, VW.pol_clmax, 100e3) == pytest.approx(1.4)   # (the last station: no next one)


def test_highest_cl_stops_at_the_first_limit():
    """beyond the first limit the linear trim diverges and may look sound again: a bisection from the top would miss the stall"""
    check = lambda CL: "stall" if 0.63 <= CL < 1.3 else ""
    CL, gov = VW.highest_cl(check)
    assert gov == "stall" and 0.62 < CL < 0.63
    assert VW.highest_cl(lambda CL: "")[1] == ""
    assert VW.highest_cl(lambda CL: "elevon") == (0.1, "elevon")
    assert VW.highest_cl(lambda CL: "" if CL < 0.3 else "elevon" if CL < 0.32 else "stall")[1] == "elevon"


def test_flies_rejects_a_trim_that_does_not_exist():
    P = dict(CL=0.5, de=-6.0, alpha=8.0, stall=0.8)
    assert VW.flies(P, 0.5, 20) == ""
    assert VW.flies(dict(P, stall=1.01), 0.5, 20) == "stall"
    assert VW.flies(dict(P, de=-1084.0), 0.5, 20) == "elevon"
    assert VW.flies(dict(P, CL=0.7), 0.5, 20) == "elevon"
    assert VW.flies(dict(P, de=float("nan")), 0.5, 20) == "elevon"
    assert VW.el_limit(dict(throw=30)) == 20 and VW.el_limit(dict(throw=15)) == 15
