# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/design_io.py: writing values and generated blocks into design text, the title, the tool-option merge
(the text functions; the file wrappers on a temporary file). evaluate() needs an engine: marked slow."""
import pytest

import design_io as D

DESIGN = """// =====================================================================
//  Design "demo": a small test wing
//  with a second title line
// =====================================================================
span = 1000;   // mm
sweep = 15;
airfoils = [[0, a(), b()],
            [1, c(), d()]];
/* sweep = 99; (in a block comment: not an assignment) */
note = "a; b";
include <../lib/flyingwing.scad>
"""


def test_set_values_replaces_in_place_and_keeps_the_comment():
    s = D.set_values_text(DESIGN, {"span": "1200"})
    assert "span = 1200;   // mm" in s and "span = 1000" not in s
    assert s.count("span =") == 1


def test_set_values_appends_unknown_names_with_the_tag():
    s = D.set_values_text(DESIGN, {"washout": "9"}, tag="tools/x.py")
    assert s.rstrip().endswith("washout = 9;   // tools/x.py")


def test_set_values_handles_multiline_values_and_strings():
    s = D.set_values_text(DESIGN, {"airfoils": "[[0, e(), f()]]", "note": '"x; y"'})
    assert "airfoils = [[0, e(), f()]];\n/*" in s and "c(), d()" not in s
    assert 'note = "x; y";' in s


def test_set_values_skips_block_comments():
    s = D.set_values_text(DESIGN, {"sweep": "18"})
    assert "sweep = 18;" in s and "/* sweep = 99;" in s


def test_set_values_is_idempotent():
    once = D.set_values_text(DESIGN, {"span": "1200", "dih": "2"})
    assert D.set_values_text(once, {"span": "1200", "dih": "2"}) == once


def test_set_block_adds_then_replaces():
    s1 = D.set_block_text(DESIGN, "designed airfoils", "function g() = 1;\n")
    assert "// ==== generated: designed airfoils ====\nfunction g() = 1;\n// ==== end: designed airfoils ====" in s1
    s2 = D.set_block_text(s1, "designed airfoils", "function g() = 2;")
    assert "g() = 2" in s2 and "g() = 1" not in s2 and s2.count("==== generated: designed airfoils") == 1
    s3 = D.set_block_text(s2, "airfoil includes", "include <x.scad>")
    assert s3.count("==== generated:") == 2


def test_remove_includes():
    s = "include <../airfoils/g1.scad>\ninclude <../airfoils/g1_polar.scad>\ninclude <../lib/x.scad>\n"
    assert D.remove_includes_text(s, r"\.\./airfoils/g1(_polar)?\.scad") == "include <../lib/x.scad>\n"


def test_title_with_continuation():
    assert D.title_of(DESIGN) == "a small test wing with a second title line"
    assert D.title_of("x = 1;\n") == ""


def test_design_of_finds_the_design_on_the_command_line():
    assert D.design_of(["--design", "designs/a.scad", "--rounds", "2"]) == "designs/a.scad"
    assert D.design_of(["--design=designs/b.scad"]) == "designs/b.scad"
    assert D.design_of(["designs/c.scad", "--x"], positional=True) == "designs/c.scad"
    assert D.design_of(["--rounds", "2"]) is None


def test_with_design_args_puts_the_design_options_first():
    look = lambda design, key: ["--rounds", "5", "--sm", "8"] if key == "optimize_args" else []
    argv = ["--design", "designs/a.scad", "--rounds", "2"]
    assert D.with_design_args("optimize_args", argv, lookup=look) == ["--rounds", "5", "--sm", "8"] + argv   # (the CLI wins)
    assert D.with_design_args("optimize_args", ["designs/a.scad", "-v"], positional=True, lookup=look) == \
        ["designs/a.scad", "--rounds", "5", "--sm", "8", "-v"]
    assert D.with_design_args("optimize_args", argv + ["--no-design-args"], lookup=look) == argv
    assert D.with_design_args("optimize_args", ["--x"], lookup=look) == ["--x"]


def test_file_wrappers(tmp_path):
    p = tmp_path / "d.scad"; p.write_text(DESIGN)
    D.set_values(str(p), {"span": "900"})
    D.set_block(str(p), "b", "function q() = 1;")
    assert "span = 900;" in p.read_text() and "generated: b" in p.read_text()
    assert D.design_title(str(p)) == "a small test wing with a second title line"


@pytest.mark.slow
def test_evaluate_reads_values_from_a_design(root):
    v, echo = D.evaluate("designs/wing1000_fin_motor.scad", {"span": "span", "bw": "bw", "s": "S"})
    assert v["span"] == 1000 and v["s"] == pytest.approx(v["span"]/2 - v["bw"])
