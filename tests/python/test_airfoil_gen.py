# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/airfoil_gen.py: the designed-airfoil shape generator (no NeuralFoil: gen() is not called)."""
import numpy as np
import pytest

import airfoil_gen as AG


def test_base_rows_are_cosine_spaced_and_closed():
    x, yc, yt = AG.base_rows("MH60")
    assert x[0] == pytest.approx(0) and x[-1] == pytest.approx(1)
    assert np.all(np.diff(x) > 0)
    assert np.all(yt >= -1e-9)
    assert AG.base_t("MH60") == pytest.approx(10.08, abs=0.05)      # MH60: 10.08 % thick


@pytest.mark.parametrize("m,p", [(2.0, 0.3), (1.0, 0.45), (-1.0, 0.2)])
def test_mean_line_peaks_at_p_with_m_percent(m, p):
    x = np.linspace(0, 1, 2001)
    y = AG.mean_line(x, m, p)
    assert y[0] == pytest.approx(0) and y[-1] == pytest.approx(0, abs=1e-12)
    k = np.argmax(np.abs(y))
    assert x[k] == pytest.approx(p, abs=1e-3) and 100*y[k] == pytest.approx(m)
    dy = np.gradient(y, x)
    assert abs(dy[k]) < 1e-2                                  # C1, flat at the peak


def test_reflex_shape_is_one_at_its_peak_and_zero_outside():
    x = np.linspace(0, 1, 3001); r = AG.reflex_shape(x)
    assert np.all(r[x <= AG.REFLEX_X] == 0) and r[-1] == pytest.approx(0)
    assert r.max() == pytest.approx(1, abs=1e-3)               # 27/4 u^2 (1 - u): max 1 at u = 2/3


def test_start_reproduces_the_base_airfoil():
    """the same camber line; the thickness only as close as start() rounds t (0.01 %)"""
    P = AG.start("MH62")
    x, yu, yl = AG.shape(P)
    x0, yc, yt = AG.base_rows("MH62")
    np.testing.assert_allclose((yu + yl)/2, yc, atol=1e-12)
    np.testing.assert_allclose((yu - yl)/2, yt, rtol=0.005/P["t"] + 1e-12)


def test_shape_sets_the_thickness():
    P = {**AG.start("MH60"), "t": 8.0}
    x, yu, yl = AG.shape(P)
    assert 100*np.max(yu - yl) == pytest.approx(8.0, abs=1e-6)


def test_added_camber_raises_the_mean_line():
    P0 = AG.start("MH60"); P1 = {**P0, "m": 1.0}
    x, u0, l0 = AG.shape(P0); _, u1, l1 = AG.shape(P1)
    np.testing.assert_allclose((u1 + l1)/2 - (u0 + l0)/2, AG.mean_line(x, 1.0, P0["p"]), atol=1e-12)
    np.testing.assert_allclose(u1 - l1, u0 - l0, atol=1e-12)    # thickness unchanged


def test_reflex_parameter_increases_the_reflex():
    P = AG.start("MH60")
    assert AG.reflex_of({**P, "r": 0.5}) > AG.reflex_of(P)
    assert AG.camber_reflex(np.linspace(0, 1, 50), np.zeros(50)) == 0.0     # a flat line has none


def test_params_keeps_the_turbulator_only_when_there_is_one():
    P = {**AG.start("MH60"), "xt": 1.0}
    assert "xt" not in AG.params(P)
    assert AG.params({**P, "xt": 0.6})["xt"] == 0.6
    assert AG.xt_of(P) == 1.0 and AG.xt_of("MH60") == 1.0


def test_name_of_is_stable_and_distinguishes_parameters():
    P = AG.start("MH60")
    n = AG.name_of(P)
    assert n == AG.name_of(dict(P)) and n.startswith("G") and len(n) == 9
    assert AG.name_of({**P, "t": P["t"] + 0.1}) != n
    assert AG.name_of({**P, "xt": 0.6}) != n
    assert AG.name_of({**P, "xt": 1.0}) == n                    # no turbulator: the name of the plain airfoil
    assert AG.name_of(P, ncrit=5) != n


def test_describe_mentions_the_base_and_the_turbulator():
    P = {**AG.start("MH60"), "xt": 0.55}
    d = AG.describe(P)
    assert d.startswith("MH60 reshaped") and "turbulator at 55 %" in d
