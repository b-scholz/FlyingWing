# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The spar joiner's outer feet over a deep cavity (joiner_fem.py)."""
import pytest

import joiner_fem as JF


def joiner(pad):
    """a 12 mm rod's sleeve 85 mm long over a cavity floor that falls inboard, its underside at Z -8.75"""
    G = object.__new__(JF.Joiner)
    G.a, G.d, G.T, G.zb, G.jb_w, G.clear, G.pad = 85.0, [12, 3], 7.25, -8.75, 46.0, 0.3, pad
    return G


def row(Y):
    return [Y, [[[50, Y, -0.8], -9.0 - 0.5*(85 - Y), 20.0, 94.0]]*2]


@pytest.mark.parametrize("Y,foot", [(84.0, True), (70.0, True), (50.0, False)])
def test_foot_reaches_the_floor(Y, foot):
    with_, without = joiner([60, 60]).sleeve(0, row(Y)), joiner([999, 999]).sleeve(0, row(Y))
    assert without["contact"] == 0
    assert with_["contact"] == int(foot)
