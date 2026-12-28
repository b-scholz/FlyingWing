# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The report builder's parsers and formatters: design-file parameters, the VLM text (envelope tables, dynamic
modes), the mode verdicts, markdown tables and the performance curves."""
import numpy as np
import pytest

import make_report as MR

VLM = """header line
flight envelope, as built, CG X 61.5: trimmed stall CL 0.82 -> 7.1 m/s
   V     CL   a  trim   L/D  sink
  8.0  0.66  5.1  -1.2  14.1  0.57
 10.0  0.42  2.9  -0.4  15.0  0.67

flaperon study ...
  9.0  1.0  1 1 1 1
flight envelope, target SM 10 %, CG X 60.0: trimmed stall CL 0.80 -> 7.2 m/s
   V     CL   a  trim   L/D  sink
  9.0  0.52  4.0  -0.8  14.8  0.61

=== lifting line vs VLM
CL 0.4  0.41
(lifting line at its own NP ...)
dynamic modes, SM 10 %, CL 0.44 (9.7 m/s): mass 263 g, battery X -56
  phugoid                  -0.070  +1.326i  wn   1.33 rad/s  zeta +0.053  period   4.74 s  t_half   9.92 s
  short period             -8.339 +15.284i  wn  17.41 rad/s  zeta +0.479  period   0.41 s  t_half   0.08 s
  Dutch roll               -0.153  +1.992i  wn   2.00 rad/s  zeta +0.077  period   3.15 s  t_half   4.52 s
  roll                    -16.104             time to half   0.04 s
  spiral                   +0.033             time to double  21.31 s
  level flight (powered): spiral time to double 24.2 s
"""


def test_table_and_nav():
    t = MR.table(["a", "b", "c"], [(1, 2, 3)], ["l", "c", "r"]).splitlines()
    assert t == ["| a | b | c |", "| --- | :---: | ---: |", "| 1 | 2 | 3 |"]
    assert MR.table(["x", "y"], []).splitlines()[1] == "| --- | ---: |"
    n = MR.nav("weights.md")
    assert "**Weights**" in n and "[Overview](README.md)" in n


def test_img_and_read(tmp_path):
    (tmp_path / "a.png").write_bytes(b"x")
    assert MR.img("a.png", "plot", str(tmp_path)) == "![plot](a.png)"
    assert "not generated" in MR.img("b.png", "plot", str(tmp_path))
    assert MR.read(str(tmp_path / "none")) is None


def test_parse_scad(tmp_path):
    p = tmp_path / "d.scad"
    p.write_text("""// title
/* [Wing] */
span = 1000;      // full span (mm)
chords = [200,
          150];   // root, tip
  indented = 3;
/* [Other] */
name = "w; x";
f = max(1, 2); // a call
include <x.scad>
""")
    got = MR.parse_scad(str(p))
    assert got[0] == ("Wing", "span", "1000", "full span (mm)")
    assert got[1] == ("Wing", "chords", "[200, 150]", "root, tip")
    assert [g[1] for g in got] == ["span", "chords", "name", "f"]
    assert got[2][0] == "Other" and got[3][3] == "a call"


def test_includes(tmp_path):
    p = tmp_path / "d.scad"
    p.write_text("include <base.scad>\ninclude <../lib/flyingwing.scad>\n")
    assert MR.includes(str(p)) == [str(tmp_path / "base.scad")]


def test_parse_vlm():
    v = MR.parse_vlm(VLM)
    b, t = v["env"]["built"], v["env"]["target"]
    assert (b["cg"], b["cl_stall"], b["v_stall"]) == (61.5, 0.82, 7.1)
    assert [r["V"] for r in b["rows"]] == [8.0, 10.0]          # stops at the blank line
    assert b["rows"][1] == dict(V=10.0, CL=0.42, trim=-0.4, LD=15.0, sink=0.67)
    assert t["label"].startswith("target") and len(t["rows"]) == 1
    assert v["compare"].startswith("=== lifting line vs VLM")
    assert v["modes"].startswith("dynamic modes")
    assert MR.parse_vlm("") == {}


def test_parse_vlm_touching_columns():
    """a trim angle of four digits (just above the stall) runs into the column before it"""
    v = MR.parse_vlm("flight envelope, as built (SM 17.7 %), CG X 46.9: trimmed stall CL 1.13 -> 6.8 m/s\n"
                     "   V m/s    CL  alpha   trim    L/D   sink  2g pull  ail pb/2V .07  max |d|  roll@10\n"
                     "     6.8  1.12  367.0-1093.7   -9.2  -0.74    stall            7.0   1100.7      134\n")
    r = v["env"]["built"]["rows"][0]
    assert (r["trim"], r["LD"], r["sink"]) == (-1093.7, -9.2, -0.74)


def test_parse_modes_and_verdicts():
    (blk,) = MR.parse_modes(VLM)
    assert blk["label"] == "SM 10 %, CL 0.44 (9.7 m/s)"
    m = {x["name"]: x for x in blk["modes"]}
    assert set(m) == {"phugoid", "short period", "Dutch roll", "roll", "spiral"}
    assert m["Dutch roll"]["zeta"] == pytest.approx(0.077) and m["Dutch roll"]["wn"] == 2.0
    assert m["roll"]["td"] == "half" and "τ" in m["roll"]["text"]
    assert m["spiral"]["td"] == "double" and m["spiral"]["t"] == 21.31
    assert MR.verdict(m["short period"]) == "✓"
    assert MR.verdict(m["phugoid"]) == "✓"
    assert MR.verdict(m["Dutch roll"]) == "✗"                    # zeta below 0.08
    assert MR.verdict(m["roll"]) == "✓"
    assert MR.verdict(m["spiral"]) == "✓"                        # doubling, but slower than 12 s
    assert MR.verdict(dict(m["spiral"], t=5.0)) == "✗ (fast)"
    assert MR.verdict(dict(m["phugoid"], zeta=0.01)).startswith("≈")
    assert MR.verdict(dict(m["phugoid"], zeta=-0.01)).startswith("✗")
    assert MR.verdict(dict(name="other", zeta=None)) == ""


def test_config_sections():
    md = MR.config_sections([("A", "x", "1", "c|d"), ("A", "y", "v"*100, ""), ("", "z", "2", "")], {"y"})
    txt = "\n".join(md)
    assert "### A" in txt and "### General" in txt
    assert "`y` *(overridden)*" in txt and "…" in txt and "c\\|d" in txt


def perf_data(motor=1):
    V = np.linspace(6, 20, 15)
    CL = 2*9.81*0.3/(1.225*0.2*V**2)
    LD = 15 - 0.08*(V - 10)**2
    cols = ["V", "CL", "LD_built", "cl_clmax"]
    P = np.c_[V, CL, LD, np.where(V < 7, 1.1, 0.8)]
    sc = dict(AUW=300, motor=motor, motor_kv=2200, battery_cells=2, prop_pitch=4, static_thrust=250, V_STALL=7, V=10)
    return dict(sc=sc, polar_cols=cols, polar=P.tolist())


def test_performance():
    p = MR.performance(perf_data())
    assert p["v_bestld"] == pytest.approx(10, abs=0.05) and p["bestld"] == pytest.approx(15, abs=1e-3)
    assert p["v_minsink"] < p["v_bestld"]                         # min sink flies slower than best glide
    assert p["V"].min() >= 7                                     # stalled points dropped
    assert p["climb_max"] > 0 and 0 < p["vmax"] <= 20
    g = MR.performance(perf_data(motor=0))
    assert not g["motor"] and np.all(g["T"] == 0) and np.isnan(g["vmax"])
