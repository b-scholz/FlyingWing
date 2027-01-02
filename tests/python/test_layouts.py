# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Wing in 1, 2, 3 and more sections, the third fuselage section: the parts the Makefile builds are the parts the library has
(PARTS, lib/report.scad), and every section fits the printer."""
import os
import re
import shutil
import subprocess

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
BASE1, BASE3 = "wing580_fin_motor_bodyservo.scad", "wing1500_fin_motor.scad"
CASES = {
    "one": (BASE1, {}, {"wing", "elevon"}, {"root", "outer", "tip", "elevon_tip"}),
    "one_wingservo": (BASE1, {"servo_place": '"wing"'}, {"wing", "elevon", "servo_box"}, {"servo_cradle", "root"}),
    "two_mid": ("wing1000_fin_motor.scad", {"wing_sections": "2", "nose_ext": "60", "body_mid_len": "70"}, {"root", "outer", "body_mid"}, {"mid", "tip"}),
    "three": (BASE3, {}, {"root", "flap", "tip", "elevon_tip"}, {"mid", "outer", "body_mid"}),
    "three_flaperon": (BASE3, {"flaperon": "true", "servo_place": '"fuselage"'}, {"flaperon", "servo_cradle", "servo_box"}, {"mid", "flaperon2"}),
    "three_root": (BASE3, {"elevon_root": "true"}, {"elevon", "elevon2", "elevon_tip"}, {"mid", "elevon3"}),
    "free_one": (BASE1, {"servo_place": '"none"', "elevon_root": "false"}, {"wing", "joiner", "hatch_nose"}, {"elevon", "hinges", "servo_cradle", "servo_box"}),
    "free_two": ("wing1000_fin_freeflight.scad", {}, {"root", "outer", "joiner", "hatch_tail"}, {"elevon", "elevon_tip", "hinges", "servo_box", "servo_cradle", "motor_mount"}),
    "free_three": (BASE3, {"servo_place": '"none"'}, {"root", "flap", "tip", "motor_mount"}, {"elevon", "elevon_tip", "hinges", "servo_horn"}),
    "free_four": ("wing1860_fin_motor.scad", {"servo_place": '"none"'}, {"mid", "flap", "tip"}, {"elevon", "elevon_tip", "hinges", "servo_cover"}),
    "vtail": ("wing1000_vtail_motor.scad", {}, {"vtail", "vtail_mount", "motor_mount"}, {"fin"}),
    "vtail_winglet": ("wing1000_fin_winglet.scad", {"fin": "false", "v_tail": "true"}, {"vtail", "vtail_mount", "winglet"}, {"fin", "motor_mount"}),
    "five": ("wing2500_winglet_motor_flaperon.scad", {}, {"mid", "mid2", "flaperon2"}, {"mid3", "outer"}),
}


@pytest.mark.skipif(not shutil.which("node") or not shutil.which("make"), reason="needs node and make")
@pytest.mark.parametrize("case", CASES)
def test_parts(case, tmp_path):
    base, ov, there, absent = CASES[case]
    design = tmp_path/f"{case}.scad"
    design.write_text(f"include <{ROOT}/designs/{base}>\n" + "".join(f"{k} = {v};\n" for k, v in ov.items()
                      ) + "".join(l + "\n" for l in open(f"{ROOT}/designs/{base}") .read().splitlines()
                                  if (m := re.match(r"(wing_sections|elevon_root|servo_place|mid_count|flaperon|flaperon_sections|winglet|motor|fin|v_tail|body_mid_len|body_width|drop_bay)\s*=", l)) and m[1] not in ov))
    echo = tmp_path/"echo.txt"
    subprocess.run(["node", "web/cli.mjs", str(design), "-o", str(echo), "-D", 'part="none"'], cwd=ROOT, check=True, timeout=120)
    text = echo.read_text()
    assert "ERROR" not in text
    lib = set(re.findall(r'\["(\w+)", (?:true|false)\]', next(l for l in text.splitlines() if "PARTS [" in l)))
    db = subprocess.run(["make", "-pn", f"DESIGN={design}"], cwd=ROOT, capture_output=True, text=True).stdout
    mk = set(" ".join(re.findall(r"^(?:SIDED|SINGLE) :?= *(.*)$", db, re.M)).split())
    assert mk == lib
    assert there <= lib and not absent & lib
    assert not [l for l in text.splitlines() if "print height" in l and "TOO TALL" in l]
