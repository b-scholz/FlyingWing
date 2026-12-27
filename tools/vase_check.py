#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Vase-mode sanity check.

For each part and print height z: cut the part, shrink the section by half an
extrusion width (roughly what the slicer does for the perimeter), and count
islands. Vase mode needs exactly ONE island per layer; more means the single
perimeter would have to jump between islands, i.e. the part can't be printed in
spiral mode.

usage: tools/vase_check.py part z1 z2 ... [--design designs/x.scad] [--lw 0.45] [-D name=value ...]
"""
import os, re, subprocess, sys, tempfile
from fwrun import run          # subprocess.run that reports failed commands

HERE = os.path.dirname(os.path.abspath(__file__))
DESIGN = os.path.join(HERE, "..", "designs", "wing1860_fin_motor.scad")

def loops(svg):
    out = []
    for d in re.findall(r'd="([^"]+)"', svg):
        for sub in re.split(r"(?=M)", d):
            pts = [tuple(map(float, p)) for p in re.findall(r"(-?[\d.eE+-]+),(-?[\d.eE+-]+)", sub)]
            if len(pts) >= 3:
                out.append(pts)
    return out

def area(p):
    return sum(p[i][0]*p[(i+1) % len(p)][1] - p[(i+1) % len(p)][0]*p[i][1] for i in range(len(p))) / 2

def inside(pt, poly):
    x, y = pt; c = False
    for i in range(len(poly)):
        x1, y1 = poly[i]; x2, y2 = poly[(i+1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < (x2-x1)*(y-y1)/(y2-y1) + x1:
            c = not c
    return c

def islands(part, z, lw, defs=(), design=DESIGN):
    with tempfile.TemporaryDirectory() as td:
        scad = os.path.join(td, "c.scad"); svg = os.path.join(td, "c.svg")
        open(scad, "w").write(f'include <{os.path.abspath(design)}>\n'
            f'offset(delta=-{lw/2}, chamfer=true) projection(cut=true) translate([0,0,-{z}]) print_part("{part}");\n')
        r = run(["openscad", "--backend=Manifold", "-D", 'part="none"', *[a for d in defs for a in ("-D", d)], "-o", svg, scad],
                           capture_output=True, text=True)
        if not os.path.exists(svg):
            return None, r.stderr[-300:]
        L = loops(open(svg).read())
    depth = [sum(inside(l[0], m) for m in L if m is not l) for l in L]
    outers = [l for l, d in zip(L, depth) if d % 2 == 0]
    return len(outers), [round(abs(area(o)), 1) for o in outers]

if __name__ == "__main__":
    args = sys.argv[1:]; lw = 0.45; design = DESIGN
    if "--design" in args:
        i = args.index("--design"); design = args[i+1]; del args[i:i+2]
    if "--lw" in args:
        i = args.index("--lw"); lw = float(args[i+1]); del args[i:i+2]
    defs = []
    while "-D" in args:
        i = args.index("-D"); defs.append(args[i+1]); del args[i:i+2]
    part, zs = args[0], [float(z) for z in args[1:]]
    bad = 0
    for z in zs:
        n, info = islands(part, z, lw, defs, design)
        ok = n == 1
        bad += not ok
        print(f"{part:12s} z={z:7.2f}  islands={n}  {'OK' if ok else 'FAIL'}  {info if not ok else ''}")
    sys.exit(1 if bad else 0)
