# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Every verdict the design report can give (ok(..., "MESSAGE") in lib/) is known to the tools that look for failures."""
import glob
import os
import re

import pytest

import check_parts as CP
import optimize_vlm as OV
import optimize_wing as OW

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
ADVISORY = {"TIGHT", "THIN"}                  # remarks, not failures


def verdicts():
    txt = "\n".join(open(f).read() for f in glob.glob(os.path.join(ROOT, "lib", "*.scad")))
    return {m for m in re.findall(r', *"([A-Z][A-Z ]+[^"]*)"\)', "\n".join(re.findall(r"\bok\([^;]*", txt)))}


def test_the_report_has_verdicts():
    assert {"TOO THIN", "TOUCHES"} <= verdicts()


@pytest.mark.parametrize("pat", [CP.REPORT_FAIL, OV.REPORT_FAIL], ids=["check_parts", "optimize_vlm"])
def test_every_verdict_is_a_failure(pat):
    assert not [v for v in verdicts() - ADVISORY if not pat.search(v)]


@pytest.mark.parametrize("msg", ["TOO CLOSE (move servo_chord_pos)", "TOUCHES", "TOO THIN"])
def test_optimize_wing_sees_the_fit_failures(msg):
    assert OW.REPORT_FAIL.search(msg)


@pytest.mark.parametrize("pat", [CP.REPORT_FAIL, OV.REPORT_FAIL, OW.REPORT_FAIL])
def test_ok_lines_pass(pat):
    assert not pat.search("servo bay opening: material to the hinge face 1.7 mm -> OK")
