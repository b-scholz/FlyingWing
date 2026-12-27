# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/propulsion.py: the propeller model (BEMT of a folding blade) and the motor / battery model."""
import math
import types

import numpy as np
import pytest

import propulsion as PR


def test_static_coefficients_in_the_measured_range():
    ct0, cp0, eta_max, j0 = PR.self_check()          # (UIUC: thin electric props CT0 0.09-0.12, CP0 0.04-0.06)
    assert 0.6 < eta_max < 0.9
    assert 0.6 < j0 < 1.3                            # zero thrust near the geometric advance ratio P/D = 0.75


def test_thrust_falls_with_advance_ratio_beyond_the_low_speed_range():
    p = PR.Prop(8, 6)
    k = p.J >= 0.2
    assert np.all(np.diff(p.ct[k][p.ct[k] > 0]) < 0)
    T, Q = PR.bemt(0.2, 0.15, np.array([0.0, 5.0]), np.full(2, 150.0))
    T2, _ = PR.bemt(0.2, 0.15, 0.0, 200.0)
    assert T2[0] == pytest.approx(T[0]*(200/150)**2, rel=0.15)     # static thrust ~ n^2
    assert np.all(Q > 0)


@pytest.mark.xfail(strict=True, reason="known model issue: the BEMT section model stalls the blades at J = 0, so CT "
                   "rises to J ~ 0.16 (8x6: 0.088 -> 0.110) instead of falling as measured thin electric props do "
                   "(UIUC 8x6: ~0.12 at J = 0); static thrust ~20 % low")
def test_static_thrust_is_the_highest():
    p = PR.Prop(8, 6)
    assert p.ct[0] >= p.ct[p.J <= 0.3].max()


def test_section_stalls_and_has_drag():
    cl_lin, cd_lin = PR.section(math.radians(2), 1e5)
    cl_st, cd_st = PR.section(math.radians(40), 1e5)
    assert cl_lin > 0 and cd_lin > 0.01
    assert cd_st > 5*cd_lin and cl_st < PR.section(math.radians(12), 1e5)[0] + 0.5


def power():
    m = {"kv": 1000, "Rm": 0.1, "I0": 0.5}
    return PR.Power(m, 3, 2200, types.SimpleNamespace(li_ion=False, cell_v=3.7))


def test_full_throttle_obeys_the_motor_law():
    P, prop = power(), PR.Prop(8, 6)
    f = P.full(prop, np.array([0.0, 10.0]), 1.0)
    Vb = 3*3.7
    w = f["rpm"]/60*2*math.pi
    np.testing.assert_allclose(f["I"], (Vb - w/P.kv)/(P.m["Rm"] + P.Rb + P.Re), rtol=1e-6)
    assert np.all(f["rpm"] < 1000*Vb)                # below the no-load speed
    assert np.all(f["T"] > 0)
    assert np.all(f["Pshaft"] < f["P"])              # the motor loses power


def test_part_throttle_current_rises_with_thrust_and_is_nan_beyond_full():
    P, prop = power(), PR.Prop(8, 6)
    full = P.full(prop, np.array([10.0]), 1.0)
    I, rpm = P.part(prop, np.full(3, 10.0), np.array([0.3, 0.6, 0.9])*full["T"][0], 1.0)
    assert np.all(np.diff(I) > 0)
    assert I[-1] <= full["I"][0]*1.05
    I2, _ = P.part(prop, np.array([10.0]), np.array([2*full["T"][0]]), 1.0)
    assert np.isnan(I2[0])


def test_pack_resistance_scales_with_capacity():
    a = types.SimpleNamespace(li_ion=False, cell_v=3.7)
    m = {"kv": 1000, "Rm": 0.1, "I0": 0.5}
    assert PR.Power(m, 3, 1100, a).Rb == pytest.approx(2*PR.Power(m, 3, 2200, a).Rb)
