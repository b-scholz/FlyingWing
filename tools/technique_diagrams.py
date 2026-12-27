#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Diagrams of the vase-mode techniques for the README (docs/images/tech_*.svg).

The layers shown are cut from a real wing part (as the slicer sees them: the line runs inside the outline and
inside the walls of every slit); the slits of the folding diagram, the side view of the rib seam and the sleeve
joint are drawn from the design parameters.

usage: tools/technique_diagrams.py [--stl output/wing1m_glider/stl/root_left.stl] [--z 70.1] [--out docs/images]
"""
import argparse, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import PathPatch, Rectangle
from matplotlib.path import Path
from shapely.affinity import translate
from shapely.geometry import LineString, Polygon, box
from shapely.ops import unary_union

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_parts import load_stl, section

SKIN, RIB, TUBE, NOSE, SOLID, INK, MUTE = "#4a6580", "#e07b28", "#2f9e6e", "#c9354a", "#d5dde5", "#1d2731", "#6b7884"
LW, SLIT, BRIDGE, LAYER = 0.45, 0.05, 0.9, 0.2      # line_width, slit_w, bridge_h, layer height (mm)
JOINT, GAP = 10.0, 0.15                             # joint_len, joint_gap
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11, "svg.hashsalt": "flyingwing", "text.color": INK})


def fill(ax, g, color, **kw):
    for p in getattr(g, "geoms", [g]):
        if p.geom_type != "Polygon" or p.is_empty:
            continue
        rings = [p.exterior, *p.interiors]
        v = np.concatenate([np.asarray(r.coords) for r in rings])
        c = np.concatenate([[Path.MOVETO] + [Path.LINETO]*(len(r.coords) - 2) + [Path.CLOSEPOLY] for r in rings])
        ax.add_patch(PathPatch(Path(v, c), facecolor=color, **{"edgecolor": "none", "lw": 0, **kw}))


def line(g):
    """the printed line of a layer: one line width inside the outline, round corners like a nozzle's"""
    return g.difference(g.buffer(-LW)).simplify(0.005)


def outline(g):
    """the layer without its slits"""
    return Polygon(max(getattr(g.buffer(0.1), "geoms", [g.buffer(0.1)]), key=lambda p: p.area).exterior).buffer(-0.1)


def classes(g):
    """the printed line by function: {skin, nose, tube, rib}"""
    b, o = line(g), outline(g)
    inner = o.buffer(-LW - 0.03)
    parts = [p for p in getattr(b.intersection(inner), "geoms", [b.intersection(inner)]) if p.area > 0.05]
    width = lambda p: p.bounds[2] - p.bounds[0]
    spoke = min((p for p in parts if width(p) > 4), key=lambda p: p.bounds[0])
    out = {"skin": [b.difference(inner)], "nose": [], "tube": [], "rib": []}
    for p in parts:
        k = "nose" if p is spoke or p.centroid.x < spoke.bounds[2] + 1.6 else "tube" if width(p) > 1.7 else "rib"
        out[k].append(p)
    return {k: unary_union(v) for k, v in out.items()}


def bridge(g, x, r=0.6):
    """height of the middle of the bridge between a rib's two slits (the slit's x is searched around x)"""
    best = min((g.intersection(LineString([(u, -99), (u, 99)])) for u in np.arange(x - r, x + r, SLIT/3)), key=lambda q: q.length)
    b = max(getattr(best, "geoms", [best]), key=lambda q: q.length).bounds
    return (b[1] + b[3])/2


def draw_layer(ax, g):
    for k, p in classes(g).items():
        fill(ax, p, {"skin": SKIN, "nose": NOSE, "tube": TUBE, "rib": RIB}[k])


def note(ax, text, xy, at, color=INK, ha="center", **kw):
    ax.annotate(text, xy, at, ha=ha, va="center", color=color, fontsize=kw.pop("fontsize", 11),
                arrowprops=dict(arrowstyle="-", color=color, lw=1, shrinkA=2, shrinkB=0), **kw)


def clean(ax, x, y, title=None):
    ax.set_xlim(x); ax.set_ylim(y); ax.set_aspect("equal"); ax.axis("off")
    if title:
        ax.set_title(title, fontsize=12.5, fontweight="bold", color=INK, loc="left")


def save(f, out, name):
    p = os.path.join(out, name)
    f.savefig(p, facecolor="white", bbox_inches="tight", pad_inches=0.15, metadata={"Date": None})
    plt.close(f); print(p, os.path.getsize(p)//1024, "kB")


def folding(out, g):
    f = plt.figure(figsize=(13, 8.2))
    gs = f.add_gridspec(2, 3, height_ratios=[1, 0.85], hspace=0.22, wspace=0.08)
    w, h, s = 9.0, 6.0, 0.35                          # schematic: slit drawn much wider than it is
    solid = box(0, 0, w, h)
    slits = lambda s: unary_union([box(w/2 - s/2, h/2 + BRIDGE/2, w/2 + s/2, h + 1), box(w/2 - s/2, -1, w/2 + s/2, h/2 - BRIDGE/2)])
    ax = f.add_subplot(gs[0, 0]); clean(ax, (-1.6, w + 1.6), (-2.6, h + 2.6), "1  CAD: a solid with slits")
    fill(ax, solid.difference(slits(s)), SOLID, edgecolor=MUTE, lw=1.2)
    note(ax, f"slit, only {SLIT} mm wide (drawn wider)", (w/2, h - .1), (w/2, h + 1.1))
    note(ax, "bridge: the slits\nstop short of\neach other", (w/2 - .1, h/2), (2.1, h/2), fontsize=10)
    ax.text(w/2, -1.4, "Still one body:\none outline per layer.", ha="center", color=MUTE)
    ax = f.add_subplot(gs[0, 1]); clean(ax, (-1.6, w + 1.6), (-2.6, h + 2.6), "2  Slicer: one closed path")
    path = solid.difference(slits(s)).buffer(-LW/2 - 0.02)
    xy = np.asarray(path.exterior.coords); ax.plot(*xy.T, color=RIB, lw=2.2)
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
    for t in np.arange(0.04, 1, 0.115)*d[-1]:
        a, b = (np.array([np.interp(t + e, d, xy[:, i]) for i in (0, 1)]) for e in (0, 0.25))
        ax.annotate("", b, a, arrowprops=dict(arrowstyle="-|>", color=INK, lw=1.2, mutation_scale=13))
    ax.text(w/2, -1.4, "The single perimeter folds\ninto and out of each slit.", ha="center", color=MUTE)
    ax = f.add_subplot(gs[0, 2]); clean(ax, (-1.6, w + 1.6), (-2.6, h + 2.6), "3  Print: walls fused into a rib")
    b = line(solid.difference(slits(SLIT))); inner = solid.buffer(-LW - 0.02, join_style="mitre")
    fill(ax, b, SKIN); fill(ax, b.intersection(inner), RIB)
    note(ax, "double-wall rib: the two lines fuse", (w/2 + .1, h - 1), (w/2, h + 1.1))
    note(ax, "skin:\none line", (LW, 2), (2.2, 3))
    ax.text(w/2, -1.4, "No infill, no retraction,\nno stringing.", ha="center", color=MUTE)
    ax = f.add_subplot(gs[1, :]); x0, y0, x1, y1 = g.bounds
    clean(ax, (x0 - 1, x1 + 1), (y0 - 4.2, y1 + 4.2), "One real layer of a wing section, printed as one continuous line")
    draw_layer(ax, g); c = classes(g)
    tubes = sorted(getattr(c["tube"], "geoms", [c["tube"]]), key=lambda p: p.bounds[0])
    ribs = sorted(getattr(c["rib"], "geoms", [c["rib"]]), key=lambda p: p.bounds[0])
    nb = c["nose"].bounds; yt, yb = y1 + 2.3, y0 - 2.6
    note(ax, "D-box nose", (nb[0] + 6, 1.0), (nb[0] + 4, yb), NOSE)
    note(ax, "main spar tube", ((tubes[0].bounds[0] + tubes[0].bounds[2])/2, y0 + .9), (tubes[0].bounds[2] + 1, yb), TUBE)
    note(ax, "rear spar tube", ((tubes[-1].bounds[0] + tubes[-1].bounds[2])/2, y0 + 1.6), (tubes[-1].bounds[0], yb), TUBE)
    note(ax, "ribs (they wander along the chord from layer to layer:\na diagonal grid)", (ribs[0].centroid.x, 5.6), (ribs[0].bounds[0] + 14, yt + .3), RIB)
    note(ax, "skin", (x0 + 8, y1 - 2.1), (x0 + 4, yt - 1), SKIN)
    note(ax, "concave hinge face", (x1 - 1, 2), (x1 - 8, yt), SKIN)
    save(f, out, "tech_vase_folding.svg")


def dbox(out, g):
    c = classes(g); nb = c["nose"].bounds; x0, y0, _, y1 = g.bounds; wall = nb[2] - 0.7
    win = box(x0 - 2, y0 - 2, wall + 6, y1 + 2); xl, yl = (x0 - 4.5, wall + 6), (y0 - 4.2, y1 + 3.6)
    f, axs = plt.subplots(1, 2, figsize=(13, 5.4), gridspec_kw={"wspace": 0.06})
    clean(axs[0], xl, yl, "Plain vase-mode nose: skin only")
    fill(axs[0], line(outline(g)).intersection(win), SKIN)
    t = np.linspace(0, 1, 50)
    note(axs[0], "a single line of foamed PLA\ntakes the whole impact", (x0 + 5, y0 + .6), (x0 + 8, y0 - 2.2), SKIN)
    clean(axs[1], xl, yl, "D-box nose: skin + star of folded spokes")
    for k, col in (("skin", SKIN), ("nose", NOSE)):
        fill(axs[1], c[k].intersection(win), col)
    for ax in axs:
        ax.annotate("", (x0 - 0.2, y0 + 2.4), (x0 - 4.2, y0 + 2.4), arrowprops=dict(arrowstyle="-|>", color=INK, lw=2.5, mutation_scale=22))
        ax.text(x0 - 4.3, y0 + 3.4, "impact", fontsize=11)
    ym = (y0 + y1)/2
    note(axs[1], "forward spoke, along the camber line:\npasses the impact back and buckles", (x0 + 7, 1.2), (x0 + 4.5, y0 - 2.2), NOSE)
    note(axs[1], "aft wall: closes the D;\nup and down spokes", (wall + .5, y1 - 3.4), (wall - 4.5, y1 + 2.0), NOSE)
    note(axs[1], "hub: the spoke ends\nmeet and fuse", (wall + .3, 0.55), (wall + 2.8, y0 - 2.2), NOSE)
    axs[1].text(x0 + 9.2, 2.7, "closed cell", color=MUTE, ha="center", fontsize=10); axs[1].text(x0 + 9.2, -.9, "closed cell", color=MUTE, ha="center", fontsize=10)
    save(f, out, "tech_dbox.svg")


def stagger(out, g, g2):
    ribs = lambda g: sorted(getattr(classes(g)["rib"], "geoms", []), key=lambda p: p.bounds[0])
    xr = ribs(g)[0].centroid.x; y0, y1 = g.intersection(box(xr - 1, -99, xr + 1, 99)).bounds[1::2]
    f = plt.figure(figsize=(13, 5.6)); gs = f.add_gridspec(1, 4, width_ratios=[1, 1, 1.35, 1.35], wspace=0.2)
    seams = []
    for i, (lay, t) in enumerate(((g, "Layer n"), (g2, "Layer n + 1"))):
        ax = f.add_subplot(gs[0, i]); clean(ax, (xr - 2.6, xr + 2.6), (y0 - 1.6, y1 + 0.6), t)
        win = box(xr - 2.6, y0 - 1, xr + 2.6, y1 + 1); c = classes(lay)
        fill(ax, c["skin"].intersection(win), SKIN); r = c["rib"].intersection(win); fill(ax, r, RIB)
        s = bridge(lay, xr); seams.append(s)
        note(ax, "joint", (xr + .45, s), (xr + 1.8, s))
        ax.axhline((y0 + y1)/2, color=MUTE, lw=1, ls=":")
    f.text(0.29, 0.06, "The joint between the upper and the lower web jumps\nto the other side of the middle (dotted) on every layer.",
           ha="center", color=MUTE, fontsize=10.5)
    amp = abs(seams[0] - seams[1])/2; n = 9; H = 0.72    # side view: layers drawn thicker than they are
    for i, (d, t, txt) in enumerate(((0, "Side view: joints stacked", "One straight butt seam:\nthe rib unzips along it."),
                                     (amp, "Side view: joints staggered", "Laid like bricks: solid web above\nand below every joint."))):
        ax = f.add_subplot(gs[0, 2 + i]); clean(ax, (-0.3, y1 - y0 + 0.3), (-1.9, n*H + .5), t)
        for k in range(n):
            s = (y1 - y0)/2 + (d if k % 2 else -d)
            for a, b, col in ((0, s - .06, "#efa468"), (s + .06, y1 - y0, RIB)):
                ax.add_patch(Rectangle((a, k*H + .03), b - a, H - .06, facecolor=col, lw=0))
            ax.plot([s, s], [k*H, (k + 1)*H], color=INK, lw=2.2)
        ax.text(.1, -.35, "lower skin", fontsize=9, color=MUTE); ax.text(y1 - y0 - .1, -.35, "upper skin", fontsize=9, color=MUTE, ha="right")
        ax.text((y1 - y0)/2, -1.25, txt, ha="center", va="center", color=MUTE, fontsize=10.5)
    save(f, out, "tech_rib_stagger.svg")


def sleeve(out):
    W, D, T = 2*LW, 2*LW + GAP, 11.0                 # sleeve wall, neck inset, section thickness at the cut
    f, axs = plt.subplots(1, 3, figsize=(13, 7.6), gridspec_kw={"wspace": 0.05, "width_ratios": [1, 1, 1.15]})
    def lower(ax, dy=0.0):
        for s in (0, 1):
            m = lambda x: T - x if s else x
            pts = [(m(0), -9 + dy), (m(LW), -9 + dy), (m(LW), -W + LW + dy), (m(W), dy), (m(W), JOINT + dy), (m(LW), JOINT + LW + dy), (m(0), JOINT + LW + dy)]
            fill(ax, Polygon(pts), SKIN)
        fill(ax, box(LW, -9 + dy, T - LW, dy), "#e4ebf1")
    def upper(ax, dy=0.0):
        for s in (0, 1):
            m = lambda x: T - x if s else x
            pts = [(m(D), dy), (m(D + LW), dy), (m(D + LW), JOINT + dy), (m(LW), JOINT + D + dy), (m(LW), 20 + dy), (m(0), 20 + dy), (m(0), JOINT + D + dy), (m(D), JOINT + dy)]
            fill(ax, Polygon(pts), RIB)
        fill(ax, Polygon([(D + LW, dy), (T - D - LW, dy), (T - D - LW, JOINT + dy), (T - LW, JOINT + D + dy), (T - LW, 20 + dy), (LW, 20 + dy), (LW, JOINT + D + dy), (D + LW, JOINT + dy)]), "#fbe9d8")
    ax = axs[0]; clean(ax, (-8.5, T + 8.5), (-10.5, 34), "Before gluing"); lower(ax); upper(ax, 13)
    ax.annotate("", (T/2, 7), (T/2, 12.2), arrowprops=dict(arrowstyle="-|>", color=INK, lw=2, mutation_scale=20))
    note(ax, "neck: set in by\nsleeve + glue gap", (T - D, 18), (T + 4.9, 13.6), RIB, fontsize=9.5)
    note(ax, "sleeve: the skin\nruns on, 2 lines", (W/2, 7), (-5.2, 12.2), SKIN, fontsize=9.5)
    ax = axs[1]; clean(ax, (-8.5, T + 8.5), (-10.5, 34), "Joined"); lower(ax); upper(ax)
    for x in (W, T - W - GAP):
        fill(ax, box(x, 0, x + GAP, JOINT), "#f2c200")
    ax.plot([LW, T - LW], [0, 0], color=INK, lw=1.5)
    note(ax, "flush\noutside", (0, 14), (-4, 16.5), INK, fontsize=9.5)
    note(ax, "ribs and tubes\nbutt here", (T - LW, 0), (T + 4.6, -3), INK, fontsize=9.5)
    ax.annotate("", (-1.3, 0), (-1.3, JOINT), arrowprops=dict(arrowstyle="<->", color=MUTE, lw=1.2)); ax.text(-1.9, JOINT/2, f"{JOINT:.0f} mm\noverlap", ha="right", va="center", color=MUTE, fontsize=9.5)
    ax.add_patch(Rectangle((-.5, 7.6), 2.8, 5.6, fill=False, ec=INK, lw=1, ls="--"))
    ax = axs[2]; clean(ax, (-.55, 2.6), (7.5, 13.3), "Detail"); lower(ax); upper(ax); fill(ax, box(W, 0, W + GAP, JOINT), "#f2c200")
    fill(ax, Polygon([(W, JOINT), (D, JOINT), (LW + GAP*1.4, JOINT + D - LW - GAP*1.4), (LW, JOINT + LW)]), "#f2c200")
    ax.set_xlim(-.55, 2.95)
    ax.text(W/2, 8.8, f"sleeve\n{W:.1f} mm", ha="center", va="center", color="white", fontsize=10)
    ax.text(D + LW/2, 8.8, "neck", ha="center", va="center", color="white", fontsize=10, rotation=90)
    note(ax, f"epoxy, {GAP} mm", (W + GAP/2, 9.5), (2.35, 10.2), fontsize=10.5)
    note(ax, "45° flare:\nprints without\nsupport", (1.0, 11.0-.1), (2.3, 11.8), fontsize=10.5)
    f.text(0.5, 0.07, "Section through both skins; the span runs upwards. The skins and the glue gap are to scale.", ha="center", color=MUTE)
    save(f, out, "tech_sleeve_joint.svg")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stl", default=os.path.join(ROOT, "output/wing1m_glider/stl/root_left.stl"))
    ap.add_argument("--z", type=float, default=70.1, help="print height of the layer shown (a mid-layer height)")
    ap.add_argument("--out", default=os.path.join(ROOT, "docs/images"))
    a = ap.parse_args()
    T = load_stl(a.stl)
    g, g2 = (section(T, z, LW)[0] for z in (a.z, a.z + LAYER))
    folding(a.out, g); dbox(a.out, g); stagger(a.out, g, g2); sleeve(a.out)


if __name__ == "__main__":
    main()
