# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The films of the turbulent flow (tools/cfd_flow.py), the table of the three methods (tools/polars.py), finding and unpacking OpenFOAM: all without OpenFOAM."""
import json
import os

import numpy as np
import pytest

import cfd_flow as F
import install_openfoam as IO
import openfoam as OF
import polars as PO

VTK = """# vtk DataFile Version 2.0
sampleSurface
ASCII
DATASET POLYDATA
POINTS 5 float
0 0 0 1 0 0 1 1 0
0 1 0 2 0 0

POLYGONS 2 9
4 0 1 2 3
3 1 4 2

POINT_DATA 5
FIELD attributes 2
U 3 5 float
1 0 0 1 0 0 1 0 0 1 0 0 -0.5 0 0
Q 1 5 float
1 2 3 4 5
"""


def skin():
    """a plate as the aircraft: points (mm), triangles"""
    x, y = np.meshgrid(np.linspace(0, 200, 9), np.linspace(0, 500, 11)); P = np.c_[x.ravel(), y.ravel(), np.sin(x.ravel()/60)*10]
    T = [t for j in range(10) for i in range(8) for k in [j*9 + i] for t in ((k, k + 1, k + 10), (k, k + 10, k + 9))]; return P, np.array(T)


def test_read_vtk_cuts_polygons_into_triangles(tmp_path):
    f = tmp_path / "a.vtk"; f.write_text(VTK); P, T, D = F.read_vtk(f)
    assert P.shape == (5, 3) and T.tolist() == [[0, 1, 2], [0, 2, 3], [1, 4, 2]]
    assert D["U"].shape == (5, 3) and D["U"][4, 0] == -0.5 and D["Q"][:, 0].tolist() == [1, 2, 3, 4, 5]
    f.write_text("# vtk DataFile Version 2.0\nx\nASCII\nDATASET POLYDATA\nPOINTS 0 float\n\nPOLYGONS 0 0\n"); P, T, D = F.read_vtk(f)
    assert len(P) == len(T) == 0 and D == {}


def test_film_is_an_animation_of_every_sample(tmp_path, monkeypatch):
    from PIL import Image
    monkeypatch.setattr(F, "FRAMES", 3); monkeypatch.setattr(OF, "cores", lambda: 1); d = tmp_path / "case" / "postProcessing"
    for n, t in enumerate(("0.1", "0.2", "0.3")):
        for s in ("iso", "cut"): (d / s / t).mkdir(parents=True)
        (d / "iso" / t / "eddies.vtk").write_text(VTK.replace("2 0 0\n\nPOLY", f"{0.3 + 0.1*n} 0.2 0.1\n\nPOLY").replace("0 0 0 1 0 0 1 1 0", "0.1 0.1 0.02 0.2 0.1 0.02 0.2 0.2 0.02"))
        for i in range(2): (d / "cut" / t / f"y{i}.vtk").write_text(VTK.replace("1 1 0\n0 1 0", "0.3 0 0.2\n0 0 0.2"))
    out = str(tmp_path / "flow_12deg.gif"); F.film(str(tmp_path / "case"), out, 12.0, 8.0, dict(span=1000.0), skin(), [0.125, 0.25], 0.2, (0.8, 0.1), (0, 1000, 600, 50, 300))
    im = Image.open(out); assert im.format == "GIF" and im.n_frames == 3 and im.info.get("loop") == 0 and os.path.exists(out[:-4] + ".png")
    assert np.asarray(im.convert("RGB")).std() > 5


def test_controls_sample_only_the_film(tmp_path):
    a = (str(tmp_path), 1.5, 0.002, 0, [0.1, 0, 0], ["wing", "body"], [0.1, 0.2], 800); F.controls(*a); f = tmp_path / "system" / "controlDict"
    assert "cuttingPlane" not in f.read_text() and "f_wing" in f.read_text() and "writeInterval 800;" in f.read_text()
    F.controls(*a[:3], 8, *a[4:]); t = f.read_text(); assert t.count("cuttingPlane") == 2 and "QISO" in t and "writeInterval 8;" in t and t.count("{") == t.count("}")


# ---------------------------------------------------------------- the three methods
def report(tmp_path, cfd=True, flow=False):
    cols = ["CL", "V", "LD_built", "trim_built", "cl_clmax"]
    (tmp_path / "data.json").write_text(json.dumps(dict(polar_cols=cols, polar=[[0.2, 14, 9, 1, 0.3], [0.4, 10, 12, 0, 0.5], [0.6, 8, 11, -1, 0.9], [0.8, 7, 30, -2, 1.2]],
                                                        sc=dict(CG_BUILT=60.0, NP=58.0, CLA=3.7, MAC=150.0, cl_design=0.4))))
    (tmp_path / "vlm.txt").write_text("flight envelope, as built, CG X 60.0: trimmed stall CL 0.82 -> 7.1 m/s\n   V     CL   a  trim   L/D  sink\n  8.0  0.66  5.1  -1.2  12.0  0.57\n"
                                      " 10.0  0.42  2.9  -0.4  13.0  0.67\n\n=== lifting line vs VLM\nneutral point X (mm)      58.0      75.0\nlift slope CL_alpha (/rad)      3.700      4.000\n")
    if cfd:
        p = lambda a, de: dict(alpha=a, de=de, V=10.0, CL=0.08*a + 0.01*de, CD=0.02 + 0.002*a, Cm=0.03 - 0.008*a - 0.004*de)
        (tmp_path / "cfd.json").write_text(json.dumps(dict(p0=[p(a, 0.0) for a in (2, 4, 6, 8)], p1=[p(a, -4.0) for a in (2, 4, 6, 8)], W=4.0, S=0.15, cg=60.0, mac=150.0, np=75.0, cla=0.08, level="coarse", cells=3e5, cl_design=0.4)))
    if flow:
        (tmp_path / "flow_12deg.gif").write_bytes(b"GIF89a"); (tmp_path / "flow.json").write_text(json.dumps(dict(runs=[dict(alpha=12.0, V=8.0, CL=0.8, CD=0.1, sdCL=0.01, ms=90, gif=g) for g in ("flow_12deg.gif", "gone.gif")])))
    return str(tmp_path)


def test_polars_side_by_side(tmp_path):
    md = "\n".join(PO.section(report(tmp_path, flow=True))); S = {s["key"]: s for s in json.load(open(tmp_path / "polars.json"))["methods"]}
    assert list(S) == ["line", "vlm", "cfd"] and os.path.exists(tmp_path / "polars.png")
    assert S["line"]["ld"] == 12 and S["vlm"]["ld"] == 13 and S["vlm"]["sm"] == pytest.approx(10) and S["cfd"]["sm"] == pytest.approx(10)      # (the stalled row, L/D 30, does not count)
    assert "OpenFOAM's best L/D is" in md and "17 mm apart" in md and md.count("](flow_12deg.gif)") == 1 and "gone.gif" not in md


def test_polars_without_openfoam_tell_how_to_get_them(tmp_path):
    md = "\n".join(PO.section(report(tmp_path, cfd=False))); assert "not computed in this run" in md and "| Lifting line | Vortex lattice (VLM) |" in md
    os.remove(tmp_path / "vlm.txt"); assert PO.section(str(tmp_path)) == []                                            # (one method: nothing to compare)


# ---------------------------------------------------------------- finding and installing it
def test_finds_the_unpacked_folders(tmp_path, monkeypatch):
    for k in ("OPENFOAM", "WM_PROJECT_DIR", "FW_EXTERNAL", "FW_CFD"): monkeypatch.delenv(k, raising=False)
    monkeypatch.setattr(OF, "ROOT", str(tmp_path)); monkeypatch.setattr(OF.glob, "glob", lambda p, g=OF.glob.glob: g(p) if p.startswith(str(tmp_path)) else []); monkeypatch.setattr(OF.shutil, "which", lambda *a: None)
    assert OF.found() is None
    w = tmp_path / ".tools" / "OpenFOAM-v2606" / "platforms" / OF.WINDIR / "bin"; w.mkdir(parents=True); (w / "simpleFoam.exe").write_text("")
    pre, env, d = OF.found(); assert pre == [] and d == str(w) and env["PATH"].startswith(str(w))
    monkeypatch.setenv("FW_EXTERNAL", "0"); assert OF.found() is None
    monkeypatch.setenv("FW_CFD", "1"); assert OF.found()[2] == str(w)


def test_a_space_in_the_path_moves_the_case(tmp_path):
    assert OF.folder(str(tmp_path)) == str(tmp_path) and " " not in OF.folder(str(tmp_path / "my wing")) and OF.folder(str(tmp_path / "my wing")) != OF.folder(str(tmp_path / "my other wing"))


def test_windows_archive_is_cut_out_of_the_installer(tmp_path):
    body = b"x"*50 + b"head"; seven = b"7z\xbc\xaf\x27\x1c\x00\x04" + b"crc_" + (50).to_bytes(8, "little") + (4).to_bytes(8, "little") + b"crc2" + body
    (tmp_path / "i.exe").write_bytes(b"MZ installer" + seven + b"trailer"); IO.payload(str(tmp_path / "i.exe"), str(tmp_path / "o.7z")); assert (tmp_path / "o.7z").read_bytes() == seven
    (tmp_path / "i.exe").write_bytes(b"MZ other")
    with pytest.raises(RuntimeError): IO.payload(str(tmp_path / "i.exe"), str(tmp_path / "o.7z"))


def test_a_wrong_download_is_refused(tmp_path):
    f = tmp_path / "src"; f.write_bytes(b"abc")
    with pytest.raises(RuntimeError, match="checksum"): IO.fetch((f.as_uri(), "0"*64), str(tmp_path / "to"))
