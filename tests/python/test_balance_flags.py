# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/make_report.py, balance_flags: a neutral point that belongs to another wing, an elevon at its end before the stall"""
import make_report as MR

SC = dict(MAC=131.0, SM_BUILT=9.3, target_sm=9.3, np_shift=11.2)
TXT = """=== designs/x.scad
neutral point X (mm)                                            47.7                        {np}
(lifting line at its own NP: SM 0.8 %)

flight envelope, as built (SM 17.6 %), CG X 46.7: trimmed stall CL 0.56 -> 9.7 m/s{el}
   V m/s    CL  alpha   trim    L/D   sink  2g pull  ail pb/2V .07  max |d|  roll@10
     9.7  0.56   14.6  -20.0    7.1   1.37   elevon            7.9     27.9      166
"""
EL = " (elevon limited: the up-elevon ends at 20 deg before the wing stalls)"


def test_a_foreign_neutral_point_is_flagged():
    f = dict(MR.balance_flags(SC, TXT.format(np=69.7, el="")))
    assert list(f) == ["neutral point"] and "17.5 %" in f["neutral point"] and "22.0" in f["neutral point"]


def test_the_wings_own_neutral_point_is_not():
    assert MR.balance_flags(SC, TXT.format(np=59.5, el="")) == []
    assert MR.balance_flags(SC, "") == []


def test_an_elevon_at_its_end_is_flagged():
    f = MR.balance_flags(SC, TXT.format(np=59.5, el=EL))
    assert [t for t, _ in f] == ["slow flight"] and "9.7 m/s" in f[0][1]
    assert MR.parse_vlm(TXT.format(np=59.5, el=EL))["env"]["built"]["rows"][0]["trim"] == -20.0
