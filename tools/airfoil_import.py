#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Import an airfoil coordinate file (.dat / .txt, Selig or Lednicer format) as airfoils/<name>.scad.

Writes the library's slice format: rows [x %, upper y %, lower y %] at the union of the x stations of both
surfaces (each surface interpolated linearly at the other's stations), LE at x = 0, chord 100 %. A trailing
edge that does not close at y = 0 is kept as it is (the design's te_thickness opens it further). The header
gives the name, thickness, camber and the source. Then make the polar table:

    .venv/bin/python tools/airfoil_import.py coords.dat --name TL54 --title "TL 54" --source https://...
    .venv/bin/python tools/airfoil_polar.py airfoils/tl54.scad

usage: tools/airfoil_import.py FILE --name NAME [--title TEXT] [--source URL] [--note TEXT] [--out airfoils/x.scad]
"""
import argparse, os, re
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def read_coords(path):
    pts = []
    for line in open(path, encoding="latin-1"):
        v = line.replace(",", " ").split()
        if len(v) >= 2:
            try:
                pts.append((float(v[0]), float(v[1])))
            except ValueError:
                pass
    pts = np.array(pts)
    if len(pts) and pts[0, 0] > 1.5 and pts[0, 1] > 1.5:     # Lednicer: first row = point counts per surface
        nu, nl = int(pts[0, 0]), int(pts[0, 1])
        up, lo = pts[1:1 + nu], pts[1 + nu:1 + nu + nl]
    else:                                                    # Selig: upper TE -> LE -> lower TE
        i = int(np.argmin(pts[:, 0]))
        up, lo = pts[:i + 1][::-1], pts[i:]
    return up[np.argsort(up[:, 0], kind="stable")], lo[np.argsort(lo[:, 0], kind="stable")]


def resample(up, lo, n=81):
    """sparse coordinates: a parametric cubic spline through the closed contour (arc length), resampled at n
    cosine-spaced x stations per surface (keeps the leading-edge radius instead of a faceted nose)"""
    from scipy.interpolate import CubicSpline
    pts = np.concatenate([up[::-1], lo[1:]])                  # upper TE -> LE -> lower TE
    t = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])
    sx, sy = CubicSpline(t, pts[:, 0]), CubicSpline(t, pts[:, 1])
    tt = np.linspace(0, t[-1], 4000)
    xx, yy = sx(tt), sy(tt)
    i = int(np.argmin(xx))
    xs = (1 - np.cos(np.linspace(0, np.pi, n)))/2*(xx.max() - xx[i]) + xx[i]
    u = np.interp(xs, xx[:i + 1][::-1], yy[:i + 1][::-1])
    l = np.interp(xs, xx[i:], yy[i:])
    return np.stack([xs, u], 1), np.stack([xs, l], 1)


def to_rows(up, lo):
    # normalise: LE at (0, 0), chord 1
    x0 = min(up[0, 0], lo[0, 0]); y0 = up[0, 1] if up[0, 0] <= lo[0, 0] else lo[0, 1]
    c = max(up[-1, 0], lo[-1, 0]) - x0
    up = (up - [x0, y0])/c; lo = (lo - [x0, y0])/c
    up = up[np.unique(up[:, 0], return_index=True)[1]]; lo = lo[np.unique(lo[:, 0], return_index=True)[1]]
    xs = np.unique(np.round(np.concatenate([up[:, 0], lo[:, 0]]), 7))
    yu = np.interp(xs, up[:, 0], up[:, 1]); yl = np.interp(xs, lo[:, 0], lo[:, 1])
    return np.stack([xs*100, yu*100, yl*100], 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file")
    ap.add_argument("--name", required=True, help="function name part: airfoil_<NAME>_slice()")
    ap.add_argument("--title", default=None)
    ap.add_argument("--source", default="")
    ap.add_argument("--note", default="")
    ap.add_argument("--out", default=None)
    ap.add_argument("--resample", type=int, default=None,
                    help="spline-resample to N stations per surface (default: 81 when a surface has < 30 points)")
    a = ap.parse_args()
    name = re.sub(r"\W", "", a.name).upper()
    up, lo = read_coords(a.file)
    n = a.resample or (81 if min(len(up), len(lo)) < 30 else 0)
    if n:
        up, lo = resample(up, lo, n)
    rows = to_rows(up, lo)
    t = rows[:, 1] - rows[:, 2]; cam = (rows[:, 1] + rows[:, 2])/2
    tc, xt = t.max(), rows[t.argmax(), 0]
    cmax, xc = cam.max(), rows[cam.argmax(), 0]
    title = a.title or name
    out = a.out or os.path.join(ROOT, "airfoils", name.lower() + ".scad")
    with open(out, "w") as f:
        f.write(f"// {title} (t/c {tc:.2f} % at {xt:.0f} %, camber {cmax:.2f} % at {xc:.0f} %)."
                + (f" {a.note}" if a.note else "") + "\n")
        f.write(f"// Source: {a.source or os.path.basename(a.file)}; imported by tools/airfoil_import.py"
                + (f" (spline-resampled to {n} stations)" if n else "") + ". Rows: [x%, upper y%, lower y%]\n")
        f.write(f"function airfoil_{name}_slice () = [\n")
        f.write(",\n".join(f"    [ {x:.4f}, {u:.4f}, {l:.4f} ]" for x, u, l in rows) + "\n];\n")
    print(f"-> {os.path.relpath(out, ROOT)}: {len(rows)} rows, t/c {tc:.2f} % at {xt:.0f} %, camber {cmax:.2f} %")


if __name__ == "__main__":
    main()
