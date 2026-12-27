# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/xfoil.py: the keystroke script and the polar parser (no XFOIL needed); one real run when XFOIL is built."""
import numpy as np
import pytest

import xfoil as XF

# a saved polar as XFOIL 6.99 writes it (PACC): header, alpha 0 twice (up and down sweep), one diverged row missing
POLAR = """
       XFOIL         Version 6.99

 Calculated polar for: af

 1 1 Reynolds number fixed          Mach number fixed

 xtrf =   1.000 (top)        1.000 (bottom)
 Mach =   0.000     Re =     0.100 e 6     Ncrit =   9.000

   alpha    CL        CD       CDp       CM     Top_Xtr  Bot_Xtr
  ------ -------- --------- --------- -------- -------- --------
   0.000   0.2470   0.01212   0.00456  -0.0532   0.6815   1.0000
   1.000   0.3632   0.01229   0.00478  -0.0545   0.6320   1.0000
   2.000   0.4766   0.01271   0.00523  -0.0556   0.5808   1.0000
   0.000   0.2471   0.01212   0.00456  -0.0532   0.6815   1.0000
  -1.000   0.1300   0.01248   0.00485  -0.0519   0.7290   0.9468
"""


def test_parse_polar_sorts_and_drops_the_repeated_alpha():
    p = XF.parse_polar(POLAR)
    np.testing.assert_array_equal(p["alpha"], [-1, 0, 1, 2])
    np.testing.assert_allclose(p["CL"], [0.13, 0.247, 0.3632, 0.4766])
    np.testing.assert_allclose(p["CD"], [0.01248, 0.01212, 0.01229, 0.01271])
    np.testing.assert_allclose(p["CM"], [-0.0519, -0.0532, -0.0545, -0.0556])
    np.testing.assert_allclose(p["xtr_top"], [0.729, 0.6815, 0.632, 0.5808])


def test_parse_polar_of_nothing():
    p = XF.parse_polar("")
    assert set(p) == set(XF.EMPTY) and all(len(v) == 0 for v in p.values())
    assert len(XF.parse_polar(POLAR.split("------ --------")[0])["alpha"]) == 0      # header only


def test_commands_sweep_up_then_down_from_zero():
    c = XF.commands(1.5e5, [-2, -1, 0, 1, 2], ncrit=7, xtr=(0.4, 1))
    assert "VISC 150000" in c and "N 7" in c and "XTR 0.4 1" in c
    alfa = [x for x in c if x.startswith("ALFA") or x == "INIT"]
    assert alfa == ["ALFA 0", "ALFA 1", "ALFA 2", "INIT", "ALFA 0", "ALFA -1", "ALFA -2"]
    assert c[:2] == ["PLOP", "G F"]                                          # (no graphics window)
    assert c[-1] == "QUIT" and c.count("PACC") == 2                           # polar accumulation on, then off


def test_dat_text():
    t = XF.dat_text([(1.0, 0.0), (0.5, 0.06), (0.0, 0.0)], "x")
    assert t == "x\n1.000000 0.000000\n0.500000 0.060000\n0.000000 0.000000\n"


@pytest.mark.slow
@pytest.mark.xfoil
@pytest.mark.skipif(not XF.available(), reason="no XFOIL (tools/build_xfoil.sh)")
def test_naca0012_is_symmetric():
    import aerosandbox as asb
    c = asb.Airfoil("naca0012").repanel(160).coordinates
    p = XF.polar(c, 2e5, [-4, -2, 0, 2, 4])
    assert len(p["alpha"]) == 5
    np.testing.assert_allclose(p["CL"], -p["CL"][::-1], atol=0.01)
    assert abs(p["CL"][2]) < 0.005 and 0.2 < p["CL"][3] < 0.35      # (low Re: above the thin-airfoil 0.22)
