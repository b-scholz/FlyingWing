#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Figures for docs/print-test.md: renders of the test pieces, the annotated test section, the workflow, the tower
with its bands and measurements, bead shapes (flow / foaming), and the foaming concept chart.

usage: .venv/bin/python tools/print_test_figures.py [--dir printtest] [--out docs/images]
       (make printtest first: the STLs are read from <dir>/stl, the parameters from <dir>/plan.json)
"""
import argparse, os, subprocess, sys, tempfile
from fwrun import run          # subprocess.run that reports failed commands
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle, Circle, Polygon as MPoly
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import check_parts as C

# reference palette (dataviz skill, light mode), as tools/plot_analysis.py
C1, C2, C3 = "#2a78d6", "#eb6834", "#1baf7a"
INK, INK2, MUTED, GRID, SURF = "#0b0b0b", "#52514e", "#8c8b86", "#e4e3df", "#fcfcfb"
plt.rcParams.update({"figure.facecolor": SURF, "axes.facecolor": SURF, "savefig.facecolor": SURF, "font.size": 9,
                     "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
                     "axes.titlesize": 11, "axes.titleweight": "bold", "axes.titlelocation": "left",
                     "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False})


def render(stl, png, cam="0,0,0,60,0,30,0"):
    """OpenSCAD render of an STL (perspective, Tomorrow scheme), cropped"""
    with tempfile.TemporaryDirectory() as t:
        scad = os.path.join(t, "v.scad")
        open(scad, "w").write(f'color("#9cc3ea") import("{os.path.abspath(stl)}");\n')
        run(["openscad", "-q", "--render", "--imgsize=1000,900", f"--camera={cam}", "--viewall", "--autocenter",
                        "--projection=p", "--colorscheme=Tomorrow", "-o", png, scad], capture_output=True)
    run([sys.executable, os.path.join(HERE, "autocrop.py"), png, "--margin", "20"])


def fig_pieces(stl_dir, out):
    pieces = [("test_tower", "test_tower", "temperature tower\n7 bands, 270 → 210 °C"),
              ("test_coupon_lw045", "test_coupon_lw*", "line-width coupons\n0.40 … 0.60 mm"),
              ("test_fit_d4", "test_fit_d*", "rod-fit combs, one per rod\nclearance 0.1 … 0.5 mm"),
              ("test_slits", "test_slits", "slit test\n0.02 … 0.2 mm"),
              ("test_overhang", "test_overhang", "overhang test\n30 / 40 / 45 / 50°")]
    with tempfile.TemporaryDirectory() as t:
        ims = []
        for f, title, sub in pieces:
            png = os.path.join(t, f + ".png"); render(os.path.join(stl_dir, f + ".stl"), png); ims.append((Image.open(png), title, sub))
        fig, ax = plt.subplots(1, len(ims), figsize=(14, 4.6))
        for a, (im, title, sub) in zip(ax, ims):
            a.imshow(im); a.set_axis_off()
            a.set_title(title, fontsize=10, loc="center"); a.text(0.5, -0.04, sub, transform=a.transAxes, ha="center", va="top", color=INK2, fontsize=8.5)
        fig.suptitle("The test pieces (all print in spiral vase mode, 0 bottom layers)", x=0.01, ha="left", fontweight="bold", color=INK)
        fig.tight_layout(rect=(0, 0.06, 1, 0.97)); fig.savefig(os.path.join(out, "printtest_pieces.png"), dpi=130); plt.close(fig)


def fig_section(stl_dir, out):
    """the test section from the STL (mid height), annotated, + a zoom of a slit: two lines that must fuse"""
    T = C.load_stl(os.path.join(stl_dir, "test_coupon_lw045.stl"))
    loops = C.slice_loops(T, 12.5137)
    fig = plt.figure(figsize=(12, 5.2))
    a = fig.add_axes([0.03, 0.08, 0.62, 0.8])
    for l in loops:
        p = np.array(l + [l[0]]); a.fill(p[:, 0], p[:, 1], color="#dceaf7", lw=0); a.plot(p[:, 0], p[:, 1], color=C1, lw=1.1)
    a.axhspan(-0.45, 0.45, color=C3, alpha=0.25, lw=0)
    a.set_aspect("equal"); a.set_axis_off()
    xs = [p[0] for l in loops for p in l]; x0, x1 = min(xs), max(xs)
    def lab(txt, xy, xyt, c=INK):                        # text stays in the text ink; the marks carry the colour
        a.annotate(txt, xy, xytext=xyt, color=INK, fontsize=9, ha="center",
                   arrowprops=dict(arrowstyle="-", color=MUTED, lw=0.8, shrinkA=2, shrinkB=2))
    lab("single skin (1 line)\n→ calipers: skin_mm", (x0 + 30, 9), (x0 + 24, 12.5))
    lab("4 mm rod tube\n(bore = rod + clearance)", (x0 + 11, 0), (x0 + 6, -16), C1)
    lab("2 mm rod tube", (x1 - 13, 0), (x1 - 8, -15), C1)
    lab("rib webs: slits from both skins\n(the line folds in: two lines that must fuse)", ((x0 + x1)/2 + 3, 4), ((x0 + x1)/2 + 2, -16), C1)
    lab("mid band (bridge_h, green): the slits stop here,\nso every layer stays one loop", (x0 + 40, 0.3), (x0 + 47, 12.5), C3)
    a.set_ylim(-19, 16)
    a.set_title("The test section (a small wing section, 56 × 18 mm): what the vase line traces", pad=6)
    # zoom: two beads side by side across a 0.05 mm slit, fused / not fused
    b = fig.add_axes([0.68, 0.12, 0.3, 0.72]); b.set_xlim(-1.5, 1.5); b.set_ylim(-0.2, 2.2); b.set_aspect("equal"); b.set_axis_off()
    for k, (gap, ok) in enumerate(((0.0, True), (0.18, False))):
        y = 1.25 - k*1.15
        for sx in (-1, 1):
            cx = sx*(0.225 + gap/2)
            b.add_patch(FancyBboxPatch((cx - 0.22, y - 0.1), 0.44, 0.2, boxstyle="round,pad=0,rounding_size=0.09",
                                       fc="#9cc3ea" if ok else "#f4c3aa", ec=C1 if ok else C2, lw=1))
        b.text(0, y + 0.22, "fused: one 2-line wall ✓" if ok else "not fused: two loose lines ✗", ha="center", fontsize=9,
               color=INK)
    b.text(0, -0.15, "two vase lines either side of a slit (section, 0.2 mm layers)", ha="center", color=INK2, fontsize=8)
    b.set_title("Touching lines", loc="left")
    fig.savefig(os.path.join(out, "printtest_section.png"), dpi=130); plt.close(fig)


def fig_workflow(out):
    steps = [("0  Slicer baseline", "spiral vase, 0 bottom / top layers\ngap closing radius ≤ 0.02 mm\nlayer 0.2 mm"),
             ("1  Temperature tower", "flow 0.5, design width\nM104 per band (7 bands)\nskin, ribs, crush, crack"),
             ("2  Coupons", "chosen temperature, flow 1/E\nwidth 0.40 … 0.60 mm\nthen layer height, flow ± 0.03"),
             ("3  Fit · slits · overhang", "at the chosen settings\nrod fit, slit kept + fused,\nhow far a wall leans"),
             ("4  Evaluate", "make printtest-eval\n→ results.md: print settings\n+ design parameters")]
    fig, ax = plt.subplots(figsize=(13, 2.6)); ax.set_xlim(0, len(steps)*3); ax.set_ylim(0, 2.4); ax.set_axis_off()
    for i, (t, d) in enumerate(steps):
        x = i*3 + 0.15
        ax.add_patch(FancyBboxPatch((x, 0.2), 2.5, 1.9, boxstyle="round,pad=0.02,rounding_size=0.12",
                                    fc="#eaf2fb" if i not in (0, 4) else "#eef7f2", ec=C1 if i not in (0, 4) else C3, lw=1.2))
        ax.text(x + 0.15, 1.85, t, fontweight="bold", fontsize=10, va="top", color=INK)
        ax.text(x + 0.15, 1.38, d, fontsize=8.5, va="top", color=INK2, linespacing=1.45)
        if i < len(steps) - 1:
            ax.add_patch(FancyArrowPatch((x + 2.55, 1.15), (x + 3.1, 1.15), arrowstyle="-|>", mutation_scale=12, color=MUTED, lw=1.2))
    ax.set_title("Workflow", loc="left")
    fig.tight_layout(); fig.savefig(os.path.join(out, "printtest_workflow.png"), dpi=130); plt.close(fig)


def fig_tower(stl_dir, out, temps, band_h, layer=0.2):
    with tempfile.TemporaryDirectory() as t:
        png = os.path.join(t, "tower.png"); render(os.path.join(stl_dir, "test_tower.stl"), png, cam="0,0,0,75,0,20,0")
        im = Image.open(png)
    fig = plt.figure(figsize=(13, 6))
    a = fig.add_axes([0.0, 0.03, 0.27, 0.88]); a.imshow(im); a.set_axis_off()
    a.set_title("test_tower", loc="left")
    # band schematic with temperatures and the G-code layers
    b = fig.add_axes([0.29, 0.06, 0.2, 0.84]); n = len(temps)
    b.set_xlim(0, 10); b.set_ylim(-1, n*band_h + 2); b.set_axis_off()
    for k, T in enumerate(temps):
        z = k*band_h
        u = 0.25 + 0.6*(T - min(temps))/max(1, max(temps) - min(temps))
        b.add_patch(Rectangle((0.5, z + 0.15), 3, band_h - 0.3, fc=plt.cm.Oranges(u), ec="none"))
        b.text(2.0, z + band_h/2, f"{T} °C", ha="center", va="center", fontsize=9, color="white" if u > 0.6 else INK, fontweight="bold")
        b.text(4.0, z + band_h/2, "start" if k == 0 else f"layer {int(round(z/layer)) + 1}: M104 S{T}", va="center", fontsize=8.5, color=INK2)
    b.text(0.5, n*band_h + 0.8, "bands (bottom up) and the G-code to insert", fontsize=9, color=INK)
    # measurements
    c = fig.add_axes([0.52, 0.06, 0.47, 0.84]); c.set_xlim(0, 24); c.set_ylim(0, 14); c.set_axis_off()
    c.set_title("Measure per band", loc="left")
    # 1 calipers on the skin
    c.add_patch(Rectangle((0.5, 9.5), 5, 0.35, fc="#9cc3ea", ec=C1)); c.add_patch(Rectangle((0.5, 11.5), 5, 0.35, fc="#9cc3ea", ec=C1))
    for y in (9.2, 12.15):
        c.add_patch(Rectangle((2.6, y if y < 10 else y), 0.8, 0.3, fc=MUTED, ec="none"))
    c.annotate("", (3.0, 9.5), (3.0, 9.0), arrowprops=dict(arrowstyle="-|>", color=INK2))
    c.text(0.5, 8.3, "① skin_mm: calipers on\n   the flat side (both\n   sides, average)\n   → foaming", fontsize=8.5, color=INK, va="top")
    # 2 crush on a kitchen scale
    c.add_patch(Rectangle((8, 9.0), 5, 0.4, fc=GRID, ec=MUTED)); c.text(10.5, 8.6, "kitchen scale", ha="center", fontsize=7.5, color=INK2)
    c.add_patch(FancyBboxPatch((8.6, 9.45), 3.8, 1.6, boxstyle="round,pad=0,rounding_size=0.7", fc="#dceaf7", ec=C1))
    c.add_patch(Rectangle((10.3, 11.1), 0.4, 1.8, fc=INK2, ec="none"))
    c.annotate("", (10.5, 11.1), (10.5, 12.9), arrowprops=dict(arrowstyle="-|>", color=C2, lw=1.5))
    c.text(8.0, 8.0, "② crush_g: tower on its\n   flat side, press the band's\n   middle with a 5 mm rod until\n   the skin cracks: peak reading",
           fontsize=8.5, color=INK, va="top")
    # 3 crack direction
    for i, (txt, ok) in enumerate((("across ✓", True), ("along ✗", False))):
        x0 = 16 + i*3.4
        for k in range(8):
            c.plot([x0, x0 + 2], [9.3 + k*0.35]*2, color=GRID, lw=2.2)
        if ok:
            c.plot([x0 + 1.0, x0 + 1.2, x0 + 0.9, x0 + 1.1], [9.2, 10.2, 11.0, 12.0], color=C2, lw=1.6)
        else:
            c.plot([x0, x0 + 2], [10.85, 10.85], color=C2, lw=1.8)
        c.text(x0 + 1, 8.75, txt, ha="center", fontsize=7.5, color=INK2)
    c.text(15.7, 8.0, "③ crack: how the skin\n   broke (along a layer =\n   weak layer adhesion)", fontsize=8.5, color=INK, va="top")
    # 4 ribs fused, 5 surface
    c.text(0.5, 4.6, "④ rib_fused: cut the band open; can the two lines of a rib web or tube wall be parted with a needle?\n"
           "   y = one wall (the touching lines fused), n = two loose lines", fontsize=8.5, color=INK, va="top")
    c.text(0.5, 2.6, "⑤ surface: 1 (rough, blobs, gaps) … 5 (smooth); stringing and zits in notes", fontsize=8.5, color=INK, va="top")
    fig.savefig(os.path.join(out, "printtest_tower.png"), dpi=130); plt.close(fig)


def fig_beads(out):
    """bead cross-sections: under / right / over-extruded, the foaming bead"""
    fig, ax = plt.subplots(1, 3, figsize=(12, 3.2))
    cases = [("too little flow (or too cold)", 0.30, "gaps: the slit's lines do not touch,\nthin skin, weak layers", C2),
             ("flow = 1 / expansion ✓", 0.50, "the bead reaches its nominal width: the\nlines close the slit and fuse; skin = line_width", C3),
             ("too much flow (or too hot)", 0.62, "thick, rough skin; the slit closes,\nheavy, bores too tight", C2)]
    for a, (t, w, d, col) in zip(ax, cases):
        a.set_xlim(-1.1, 1.1); a.set_ylim(-0.15, 1.15); a.set_aspect("equal"); a.set_axis_off()
        for k in range(4):
            y = 0.1 + k*0.22
            for sx in (-1, 1):
                cx = sx*(0.225 + 0.025)
                a.add_patch(FancyBboxPatch((cx - w/2, y - 0.1), w, 0.2, boxstyle="round,pad=0,rounding_size=0.09", fc="#9cc3ea", ec=C1, lw=0.8))
        a.axvline(0, ymin=0.05, ymax=0.85, color=MUTED, lw=0.6, ls=":")
        a.text(0, 1.06, t, ha="center", fontsize=9.5, fontweight="bold", color=INK)
        a.text(0, -0.12, d, ha="center", va="top", fontsize=8.5, color=INK2)
    fig.suptitle("Two vase lines either side of a 0.05 mm slit (nominal 0.45 mm wide, 0.2 mm layers): what flow and foaming do",
                 x=0.01, ha="left", fontweight="bold", color=INK)
    fig.tight_layout(); fig.savefig(os.path.join(out, "printtest_beads.png"), dpi=130); plt.close(fig)


def fig_foam(out, temps):
    """concept: expansion rises with temperature at a fixed flow; the flow for the nominal width is 1 / E; the
    density falls. Illustrative curve (eSUN-like LW-PLA), not data."""
    T = np.linspace(min(temps), max(temps), 200)
    E = 1.05 + 1.45/(1 + np.exp(-(T - 238)/9))                # illustrative: little foam < 220 C, ~2.5 x at 270 C
    fig, ax = plt.subplots(1, 3, figsize=(12, 3.4))
    ax[0].plot(T, E, color=C1, lw=2); ax[0].set(xlabel="nozzle temperature (°C)", ylabel="expansion E = bead / (flow × width)", title="Foaming")
    ax[1].plot(T, 1/E, color=C1, lw=2); ax[1].set(xlabel="nozzle temperature (°C)", ylabel="flow for the nominal width = 1 / E", title="Flow to print with")
    ax[2].plot(T, 1.24/E, color=C1, lw=2); ax[2].set(xlabel="nozzle temperature (°C)", ylabel="printed density ρ_PLA / E (g/cm³)", title="Density (rho_wing)")
    for a in ax:
        a.grid(True, color=GRID, lw=0.6); a.set_axisbelow(True)
    fig.text(0.01, 0.01, "Illustrative shape, not measurements: the temperature tower measures E per band (skin thickness / (flow × width)).",
             color=MUTED, fontsize=8)
    fig.tight_layout(rect=(0, 0.05, 1, 1)); fig.savefig(os.path.join(out, "printtest_foam.png"), dpi=130); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default=os.path.join(ROOT, "printtest"))
    ap.add_argument("--out", default=os.path.join(ROOT, "docs", "images"))
    a = ap.parse_args()
    stl = os.path.join(a.dir, "stl")
    os.makedirs(a.out, exist_ok=True)
    import json
    P = json.load(open(os.path.join(a.dir, "plan.json")))["P"]
    fig_pieces(stl, a.out); fig_section(stl, a.out); fig_workflow(a.out)
    fig_tower(stl, a.out, P["pt_temps"], P["pt_band_h"]); fig_beads(a.out); fig_foam(a.out, P["pt_temps"])
    print(f"figures -> {a.out}/printtest_*.png")


if __name__ == "__main__":
    main()
