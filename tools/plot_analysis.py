#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Diagrams of the lifting-line analysis of lib/estimate.scad (the numbers of the design report).

One OpenSCAD pass exports the geometry, the spanwise lifting-line solution, a CL sweep (drag
breakdown, L/D untrimmed and trimmed, elevon trim, stall margin), the mass items and the stability
contributions; matplotlib draws them as PNG sheets:
  planform.png   top view: wing + fuselage + tail cone, hinge line, MAC, NP, CGs, battery bay
  spanwise.png   chord, washout, section cl vs cl_max, span loading vs bell / elliptic, Reynolds number
  polar.png      L/D over CL, drag breakdown, speed polar (sink), elevon trim + stall margin
  mass.png       mass items and their position along X against NP and CG
  stability.png  contributions to Cl_beta / Cn_beta and the main derivatives
usage: python tools/plot_analysis.py [designs/wing1_8_default.scad] [--out analysis]
"""
import argparse, json, os, re, subprocess, tempfile
from fwrun import run          # subprocess.run that reports failed commands

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

EXPORT = """
include <{design}>
part = "none";
NW = 120;
CLS = [for (c = [0.08:0.02:1.001]) c];
WING = [for (i = [0:NW]) let(u = i/NW, s = S*(0.5*u + 0.5*sin(90*u))) [bw + s, xle(s), xte(s), hinge_x_mm(s), on_el(bw + s) ? 1 : 0]];
BODY = [for (j = [0:16]) let(y = j*bw/16) [y, b_xle(y), b_xle(y) + b_c(y)]];
CONE = [for (k = [0:16]) let(X = tail_x + cone_len*k/16) [X, max([for (p = cone_ring(X)) abs(p[0])])]];
SPAN = [for (q = LL_G) let(re = V_CRUISE*q[2]/1000/NU_AIR)
         [q[0], q[2], ll_tw(q[0]), ll_a0(q[0]), q[4], ll_cl(q, cl_design), sec_clmax(max(0, q[0] - bw), re), re,
          let(t = ll_trim(cl_design, CG_BUILT)) q[7] + t[0]*q[6] + t[1]*q[8]]];
POLAR = [for (c = CLS) let(t = ll_trim(c, CG_BUILT), tt = ll_trim(c, CG_TGT))
          [c, v_at(c), cdi_at(c), cdp_at(c), CD_BASE, ld_at(c), ld_trim(c, CG_BUILT), ld_trim(c, CG_TGT),
           t[1]*180/PI, tt[1]*180/PI, cl_margin(c)]];
echo(str("PLOTJSON ", [WING, BODY, CONE, SPAN, POLAR, [for (i = ITEMS) [i[0], i[1]]],
  [span, bw, S, AREA, AR, MAC, NP, CG, CG_TGT, CG_BUILT, X_BATT_BUILT, BAY[0], BAY[1], battery_mass, AUW,
   cl_design, V_CRUISE, LL_E, target_sm, SM_BUILT, LD_BUILT, LD_TGT, CL_STALL, ETA_STALL, tail_x, CONE_X1,
   fin ? FIN_XLE : 0, fin ? FIN_XTE : 0, CD_FIN, CD_CONE, CD_BASE - CD_FIN - CD_CONE, sweep, twist(S) - twist(0), MAC_X(),
   ST_CLB_SW, ST_CLB_DH, ST_CLB_F, ST_CNB_W, ST_CNB_B, ST_CNB_F, ST_CLP, ST_CLR, ST_CNR, ST_CNP, ST_CLDA, ST_CNDA,
   ST_CN_ROLL, ST_SPIRAL, ST_CMQ, LL_CLA, X_NOSE,
   motor_mass, motor_kv, prop_pitch, battery_cells, static_thrust, prop_d, v_at(CL_STALL), M_EMPTY, cd_rough,
   elevon_throw, dihedral, LD_BEST[0], LD_BEST[1], SM_PCT, X_BATT_TGT, bed[0], bed[1], bed[2],
   FS ? 1 : 0, EL_TWO ? 1 : 0, HS_N, motor ? 1 : 0, np_shift, flaperon ? 1 : 0, mid_count]]));
"""
# X of the MAC's leading edge: the chord-weighted mean LE over the half span (wing panel + body strips)
MAC_FN = """
function MAC_X() = let(ws = [for (s = AERO_S) [chord(s), xle(s), AERO_DS]], bs = [for (z = B_YS) [b_c(z), b_xle(z), B_DY]])
  (sumv([for (q = ws) q[0]*q[0]*q[1]*q[2]]) + sumv([for (q = bs) q[0]*q[0]*q[1]*q[2]]))
  / (sumv([for (q = ws) q[0]*q[0]*q[2]]) + sumv([for (q = bs) q[0]*q[0]*q[2]]));
"""
SC = ["span", "bw", "S", "AREA", "AR", "MAC", "NP", "CG", "CG_TGT", "CG_BUILT", "X_BATT", "BAY0", "BAY1", "m_batt", "AUW",
      "cl_design", "V", "E", "target_sm", "SM_BUILT", "LD_BUILT", "LD_TGT", "CL_STALL", "ETA_STALL", "tail_x", "CONE_X1",
      "FIN_XLE", "FIN_XTE", "CD_FIN", "CD_CONE", "CD_BASE0", "sweep", "washout", "MAC_X",
      "CLB_SW", "CLB_DH", "CLB_F", "CNB_W", "CNB_B", "CNB_F", "CLP", "CLR", "CNR", "CNP", "CLDA", "CNDA",
      "CN_ROLL", "SPIRAL", "CMQ", "CLA", "X_NOSE",
      "motor_mass", "motor_kv", "prop_pitch", "battery_cells", "static_thrust", "prop_d", "V_STALL", "M_EMPTY", "cd_rough",
      "elevon_throw", "dihedral", "CL_LDBEST", "LD_BEST", "SM_ZERO", "X_BATT_TGT", "bed_x", "bed_y", "bed_z",
      "fs", "el_two", "hs_n", "motor", "np_shift", "flaperon", "mid_count"]
POLAR_COLS = ["CL", "V", "CDi", "CDp", "CD_base", "LD_untrimmed", "LD_built", "LD_target", "trim_built", "trim_target",
              "cl_clmax"]
ITEM_REST = ["elevons", "fuselage + hatches",
             "main spar", "rear spar", "joiner", "tail cone, mount, fin", "servo boxes", "TPU hinges", "motor",
             "ESC", "receiver", "flight controller", "wiring", "servos", "ballast", "winglets"]
# 4 wing sections (root, mid, flap, tip) or 2 (root, outer): told apart by the number of mass items
ITEM_NAMES_4 = ["root sections", "mid sections", "flap sections", "tip sections"] + ITEM_REST
ITEM_NAMES_2 = ["root sections", "outer sections"] + ITEM_REST
ITEM_NAMES = ITEM_NAMES_4


def item_names(n, fs=False, motor=True, flaperon=False):
    # the wing section items come first: root, mid (mid_count of them), flap, tip; or root, outer
    ns = n - len(ITEM_REST)
    names = ITEM_NAMES_2 if ns == 2 else ITEM_NAMES_4 if ns == 4 else \
        (["root sections"] + [f"mid sections {k + 1}" for k in range(ns - 3)] + ["flap sections", "tip sections"] + ITEM_REST
         if ns > 4 else [f"item {i}" for i in range(n)])
    # servo_place = "fuselage": the servo-side item is the servo mounts and the torque rods;
    # glider (motor = false): no motor mount, and esc_mass is the BEC that feeds the receiver and the servos
    ren = {"servo boxes": "servo mounts, torque rods"} if fs else {}
    if flaperon:                       # both: fuselage servos for the flaperons, wing servos for the elevons
        ren = {"servo boxes": "servo mounts, torque rods, servo boxes", "elevons": "elevons + flaperons"}
    if not motor:
        ren |= {"tail cone, mount, fin": "tail cone, fin", "ESC": "BEC"}
    return [ren.get(m, m) for m in names]

# reference palette (dataviz skill, light mode): categorical slots 1-3, text and surface tokens
C1, C2, C3 = "#2a78d6", "#eb6834", "#1baf7a"
INK, INK2, MUTED, GRID, SURF = "#0b0b0b", "#52514e", "#8c8b86", "#e4e3df", "#fcfcfb"
plt.rcParams.update({
    "figure.facecolor": SURF, "axes.facecolor": SURF, "savefig.facecolor": SURF,
    "axes.edgecolor": GRID, "axes.labelcolor": INK2, "axes.titlecolor": INK, "axes.titlesize": 11,
    "axes.titleweight": "bold", "axes.titlelocation": "left", "axes.labelsize": 9,
    "xtick.color": INK2, "ytick.color": INK2, "xtick.labelsize": 8, "ytick.labelsize": 8,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6, "axes.axisbelow": True,
    "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 2, "lines.solid_capstyle": "round",
    "legend.frameon": False, "legend.fontsize": 8, "legend.labelcolor": INK2, "font.size": 9,
})


def export(design):
    d = os.path.abspath(design)
    with tempfile.TemporaryDirectory() as t:
        scad, echo = os.path.join(t, "x.scad"), os.path.join(t, "x.echo")
        open(scad, "w").write(EXPORT.format(design=d) + MAC_FN)
        r = run(["openscad", "-o", echo, scad], capture_output=True, text=True)
        txt = open(echo).read() if os.path.exists(echo) else ""
    m = re.search(r"PLOTJSON (\[.*\])\"", txt)
    if not m:
        raise SystemExit(f"OpenSCAD export failed:\n{r.stderr[-3000:]}")
    W, B, C, SP, P, IT, sc = json.loads(m.group(1).replace("undef", "null"))
    return (np.array(W, float), np.array(B, float), np.array(C, float), np.array(SP, float), np.array(P, float),
            np.array(IT, float), dict(zip(SC, sc)))


def note(fig, text):
    fig.text(0.01, 0.005, text, color=MUTED, fontsize=7, ha="left", va="bottom")


def vline(ax, x, label, color=INK2, ls="-", top=True):
    ax.axvline(x, color=color, lw=1.2, ls=ls)
    ax.annotate(label, (x, 1.0 if top else 0.0), xycoords=("data", "axes fraction"), xytext=(3, -10 if top else 4),
                textcoords="offset points", color=INK2, fontsize=7.5)


def planform(W, B, C, sc, out, name):
    fig, ax = plt.subplots(figsize=(11, 5.2))
    for sg in (1, -1):
        # wing: LE / TE, elevon hinge line (only along the elevon), fuselage outline, tail cone
        y = np.concatenate([B[:, 0], W[:, 0]]); le = np.concatenate([B[:, 1], W[:, 1]]); te = np.concatenate([B[:, 2], W[:, 2]])
        ax.fill(np.concatenate([sg*y, sg*y[::-1]]), np.concatenate([le, te[::-1]]), color=C1, alpha=0.10, lw=0)
        ax.plot(sg*y, le, color=C1, lw=1.5); ax.plot(sg*y, te, color=C1, lw=1.5)
        ax.plot([sg*y[-1]]*2, [le[-1], te[-1]], color=C1, lw=1.5)
        el = W[W[:, 4] > 0]
        ax.plot(sg*el[:, 0], el[:, 3], color=C2, lw=1.5, label="elevon hinge line" if sg > 0 else None)
        ax.plot([sg*sc["bw"]]*2, [W[0, 1], W[0, 2]], color=MUTED, lw=0.8, ls=":")
        ax.fill(np.concatenate([sg*C[:, 1], [0]*len(C)]), np.concatenate([C[:, 0], C[::-1, 0]]), color=C1, alpha=0.10, lw=0)
        ax.plot(sg*C[:, 1], C[:, 0], color=C1, lw=1.5)
    ax.plot([-C[-1, 1], C[-1, 1]], [C[-1, 0]]*2, color=C1, lw=1.5)
    if sc["FIN_XLE"]:
        ax.plot([0, 0], [sc["FIN_XLE"], sc["FIN_XTE"]], color=INK, lw=3, solid_capstyle="butt", label="fin (root)")
    # MAC, battery bay, NP and CGs (X grows aft: the axis is inverted so the nose points up)
    ymac = sc["span"]/2*0.42
    ax.plot([ymac, ymac], [sc["MAC_X"], sc["MAC_X"] + sc["MAC"]], color=C3, lw=3, solid_capstyle="butt",
            label=f"MAC {sc['MAC']:.0f} mm (position indicative)")
    ax.axhspan(sc["BAY0"], sc["BAY1"], xmin=0.47, xmax=0.53, color=MUTED, alpha=0.25, lw=0)
    ax.annotate("battery\nbay", (0, sc["BAY0"]), xytext=(40, 0), textcoords="offset points", color=INK2, fontsize=7.5,
                va="center")
    for x, lab, ls in ((sc["NP"], f"NP X {sc['NP']:.0f}", "-"),
                       (sc["CG_TGT"], f"CG for SM {sc['target_sm']:g} %: X {sc['CG_TGT']:.0f}", "--"),
                       (sc["CG_BUILT"], f"CG as built: X {sc['CG_BUILT']:.0f} (SM {sc['SM_BUILT']:.1f} %)", ":")):
        ax.axhline(x, color=INK2, lw=1, ls=ls, label=lab)
    ax.set_aspect("equal"); ax.invert_yaxis()
    ax.set(xlabel="Y (mm)", ylabel="X (mm, aft +)", title=f"{name}: planform, {sc['span']:.0f} mm span, "
           f"{sc['AREA']/1e4:.1f} dm², AR {sc['AR']:.2f}, sweep {sc['sweep']:g}°")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.13), ncols=3)
    note(fig, "fuselage and tail cone outline in plan; X measured from the root LE")
    fig.tight_layout(); fig.savefig(os.path.join(out, "planform.png"), dpi=130, bbox_inches="tight", pad_inches=0.15); plt.close(fig)


def spanwise(SP, sc, out, name):
    eta = SP[:, 0]/(sc["span"]/2); o = np.argsort(eta); SP = SP[o]; eta = eta[o]
    eb = sc["bw"]/(sc["span"]/2)
    fig, ax = plt.subplots(2, 2, figsize=(11, 7.5))
    a = ax[0, 0]
    a.plot(eta, SP[:, 1], color=C1); a.set(xlabel="η = 2y/b", ylabel="chord (mm)", title="Chord")
    a = ax[0, 1]
    a.plot(eta, -SP[:, 2], color=C1, label="geometric washout (twist, nose-down −)")
    a.plot(eta, -(SP[:, 2] + SP[:, 3]), color=C2, label="aerodynamic (twist + zero-lift angle)")
    a.set(xlabel="η", ylabel="angle (°)", title=f"Twist ({sc['washout']:g}° washout)"); a.legend(loc="lower left")
    a = ax[1, 0]
    a.plot(eta, SP[:, 5], color=C1, label=f"cl, elevon 0 (CL {sc['cl_design']:g})")
    a.plot(eta, SP[:, 8], color=C3, label="cl, trimmed as built")
    a.plot(eta, SP[:, 6], color=C2, label="cl_max at the cruise Re")
    a.set(xlabel="η", ylabel="section cl", title=f"Section lift at {sc['V']:.1f} m/s (stall first at η {sc['ETA_STALL']:.2f}, "
          f"CL {sc['CL_STALL']:.2f})"); a.legend(loc="lower left")
    a = ax[1, 1]
    L = SP[:, 5]*SP[:, 1]; area = np.trapezoid(L, eta)
    bell = (1 - eta**2)**1.5; bell *= area/np.trapezoid(bell, eta)
    ell = np.sqrt(np.clip(1 - eta**2, 0, None)); ell *= area/np.trapezoid(ell, eta)
    norm = L.max()
    a.plot(eta, L/norm, color=C1, label=f"design (lifting line, e {sc['E']:.2f})")
    a.plot(eta, bell/norm, color=C2, ls="--", label="Prandtl bell, same lift")
    a.plot(eta, ell/norm, color=C3, ls=":", label="elliptic, same lift")
    a.set(xlabel="η", ylabel="cl·c (normalised)", title="Span loading"); a.legend(loc="lower left")
    for a in ax.flat:
        a.axvspan(0, eb, color=MUTED, alpha=0.12, lw=0); a.set_xlim(0, 1)
    ax[0, 0].annotate("fuselage", (eb/2, 0.03), xycoords=("data", "axes fraction"), ha="center", color=INK2, fontsize=7.5)
    ax2 = ax[0, 0].inset_axes([0.55, 0.55, 0.42, 0.4])
    ax2.plot(eta, SP[:, 7]/1000, color=C1, lw=1.5); ax2.set_title("Re at cruise (×1000)", fontsize=8, loc="left")
    ax2.tick_params(labelsize=7); ax2.set_xlim(0, 1)
    fig.suptitle(f"{name}: spanwise lifting-line solution", x=0.01, ha="left", fontweight="bold", color=INK)
    note(fig, "shaded: fuselage strips; lifting line (Glauert, 20 terms) with the station polars, as lib/estimate.scad")
    fig.tight_layout(); fig.savefig(os.path.join(out, "spanwise.png"), dpi=130, bbox_inches="tight", pad_inches=0.15); plt.close(fig)


def polar(P, sc, out, name):
    CL, V, CDI, CDP, CDB = P[:, 0], P[:, 1], P[:, 2], P[:, 3], P[:, 4]
    LD, LDB, LDT, DEB, DET, MARG = P[:, 5], P[:, 6], P[:, 7], P[:, 8], P[:, 9], P[:, 10]
    ok = MARG < 1.0                                         # below the first strip stall
    fig, ax = plt.subplots(2, 2, figsize=(11, 7.5))
    a = ax[0, 0]
    a.plot(CL, LD, color=C1, label="elevon 0 (zero-trim CG)")
    a.plot(CL, LDB, color=C2, label=f"trimmed, as built (SM {sc['SM_BUILT']:.1f} %)")
    a.plot(CL, LDT, color=C3, label=f"trimmed, SM {sc['target_sm']:g} %")
    i = np.argmax(np.where(ok, LDB, -1))
    a.plot(CL[i], LDB[i], "o", ms=8, color=C2, mec=SURF, mew=2)
    a.annotate(f"best {LDB[i]:.1f} at CL {CL[i]:.2f}", (CL[i], LDB[i]), xytext=(6, 6), textcoords="offset points",
               color=INK2, fontsize=8)
    a.set(xlabel="CL", ylabel="L/D", title="Glide ratio"); a.legend(loc="lower center")
    a = ax[0, 1]
    parts = [(CDB, "fin, tail cone, base", MUTED), (CDP, "profile (strips)", C1), (CDI, "induced", C2)]
    a.stackplot(CL, *[p[0] for p in parts], labels=[p[1] for p in parts], colors=[p[2] for p in parts],
                alpha=0.85, edgecolor=SURF, linewidth=1.5)
    a.set(xlabel="CL", ylabel="CD", title="Drag breakdown (elevon 0)")
    h, l = a.get_legend_handles_labels(); a.legend(h[::-1], l[::-1], loc="upper left")
    a = ax[1, 0]
    sink = V/LDB; m = ok
    a.plot(V[m], -sink[m], color=C2, label="trimmed, as built")
    a.plot(V[m], -(V/LDT)[m], color=C3, label=f"trimmed, SM {sc['target_sm']:g} %")
    j = np.argmin(np.where(m, sink, 9)); k = np.argmax(np.where(m, LDB, -1))
    a.plot(V[j], -sink[j], "o", ms=8, color=C2, mec=SURF, mew=2)
    a.annotate(f"min sink {sink[j]:.2f} m/s at {V[j]:.1f} m/s", (V[j], -sink[j]), xytext=(2, 12),
               textcoords="offset points", color=INK2, fontsize=8)
    a.plot([0, V[k]*1.6], [0, -sink[k]*1.6], color=MUTED, lw=1, ls="--")
    a.plot(V[k], -sink[k], "o", ms=8, color=C2, mec=SURF, mew=2)
    a.annotate(f"best glide {V[k]:.1f} m/s, L/D {LDB[k]:.1f}", (V[k], -sink[k]), xytext=(-4, -46), textcoords="offset points", ha="left",
               arrowprops=dict(arrowstyle="-", color=MUTED, lw=0.8),
               color=INK2, fontsize=8)
    a.set_xlim(V[m].min()*0.9, V[m].max()*1.02); a.set_ylim(-(sink[m].max())*1.15, 0)
    a.set(xlabel="airspeed (m/s)", ylabel="vertical speed (m/s)", title=f"Speed polar ({sc['AUW']:.0f} g)")
    a.legend(loc="lower left")
    a = ax[1, 1]
    a.plot(CL, DEB, color=C2, label="as built")
    a.plot(CL, DET, color=C3, label=f"SM {sc['target_sm']:g} %")
    a.axhline(0, color=INK2, lw=0.8)
    a.set(xlabel="CL", ylabel="elevon (°, + TE down)", title="Elevon trim")
    a.legend(loc="lower left")
    st = sc["CL_STALL"]
    for a in ax[0, 0], ax[0, 1], ax[1, 1]:
        a.axvspan(st, CL.max(), color=MUTED, alpha=0.15, lw=0)
    ax[1, 1].annotate(f"first strip at\ncl_max (CL {st:.2f})", (st, 0.97), xycoords=("data", "axes fraction"),
                      xytext=(-4, 0), textcoords="offset points", ha="right", va="top", color=INK2, fontsize=7.5)
    fig.suptitle(f"{name}: performance (lifting line + station polars)", x=0.01, ha="left", fontweight="bold", color=INK)
    note(fig, "shaded: beyond the first local stall; trimmed = root incidence and elevon for CL and zero pitching moment")
    fig.tight_layout(); fig.savefig(os.path.join(out, "polar.png"), dpi=130, bbox_inches="tight", pad_inches=0.15); plt.close(fig)


def mass(IT, sc, out, name):
    names = item_names(len(IT), sc.get("fs"), sc.get("motor", 1) > 0, sc.get("flaperon", 0) > 0) + ["battery"]
    m = np.append(IT[:, 0], sc["m_batt"]); x = np.append(IT[:, 1], sc["X_BATT"])
    keep = m > 0                                            # no zero-mass items (glider: motor; no ballast)
    names = [n for n, k in zip(names, keep) if k]; m, x = m[keep], x[keep]
    o = np.argsort(m)
    fig, ax = plt.subplots(1, 2, figsize=(11, 5.6), gridspec_kw={"width_ratios": [1, 1.25]})
    a = ax[0]
    a.barh(np.arange(len(m)), m[o], color=C1, height=0.7, edgecolor=SURF, linewidth=2)
    a.set_yticks(np.arange(len(m)), [names[i] for i in o]); a.grid(axis="y", visible=False)
    for k, i in enumerate(o):
        a.annotate(f"{m[i]:.0f}", (m[i], k), xytext=(3, 0), textcoords="offset points", va="center", color=INK2, fontsize=7.5)
    a.set(xlabel="mass (g)", title=f"Mass breakdown, AUW {sc['AUW']:.0f} g")
    a = ax[1]
    a.scatter(x, np.arange(len(x))[np.argsort(np.argsort(m))], s=np.clip(m, 5, None)*2.5, color=C1, alpha=0.55,
              edgecolor=SURF, linewidth=1.5)
    a.set_yticks(np.arange(len(m)), [names[i] for i in o]); a.grid(axis="y", visible=False)
    vline(a, sc["NP"], "NP"); vline(a, sc["CG_BUILT"], "CG as built", ls=":", top=False)
    vline(a, sc["CG_TGT"], f"CG SM {sc['target_sm']:g} %", ls="--")
    a.axvspan(sc["BAY0"], sc["BAY1"], color=MUTED, alpha=0.15, lw=0)
    a.set(xlabel="X of the item's centre of mass (mm, aft +)", title="Where the mass sits (area ∝ mass)")
    fig.suptitle(f"{name}: masses", x=0.01, ha="left", fontweight="bold", color=INK)
    note(fig, "shaded: battery bay; battery shown at its as-built position (clamped to the bay)")
    fig.tight_layout(); fig.savefig(os.path.join(out, "mass.png"), dpi=130, bbox_inches="tight", pad_inches=0.15); plt.close(fig)


def stability(sc, out, name):
    fig, ax = plt.subplots(1, 3, figsize=(12, 4.4), gridspec_kw={"width_ratios": [1, 1, 1.3]})

    def bars(a, items, total, title, good):
        lab = [i[0] for i in items] + ["total"]; v = [i[1] for i in items] + [total]
        col = [C1]*len(items) + [INK2]
        a.bar(range(len(v)), v, color=col, width=0.6, edgecolor=SURF, linewidth=2)
        a.axhline(0, color=INK2, lw=0.8); a.set_xticks(range(len(v)), lab); a.grid(axis="x", visible=False)
        for k, y in enumerate(v):
            a.annotate(f"{y:+.4f}", (k, y), xytext=(0, 3 if y >= 0 else -11), textcoords="offset points",
                       ha="center", color=INK2, fontsize=7.5)
        lo, hi = min(min(v), 0), max(max(v), 0); pad = 0.15*(hi - lo)
        a.set_ylim(lo - pad, hi + pad); a.set(title=title, ylabel=f"per rad ({good})")

    bars(ax[0], [("sweep", sc["CLB_SW"]), ("dihedral", sc["CLB_DH"]), ("fin", sc["CLB_F"])],
         sc["CLB_SW"] + sc["CLB_DH"] + sc["CLB_F"], "Roll: Cl_β contributions", "negative = stable")
    bars(ax[1], [("wing", sc["CNB_W"]), ("fuselage", sc["CNB_B"]), ("fin", sc["CNB_F"])],
         sc["CNB_W"] + sc["CNB_B"] + sc["CNB_F"], "Yaw: Cn_β contributions", "positive = stable")
    a = ax[2]
    rows = [("CL_α (/rad)", sc["CLA"]), ("Cm_q", sc["CMQ"]), ("Cl_p", sc["CLP"]), ("Cl_r", sc["CLR"]),
            ("Cn_r", sc["CNR"]), ("Cn_p", sc["CNP"]), ("Cl_δa", sc["CLDA"]), ("Cn_δa", sc["CNDA"]),
            ("yaw in roll (+ proverse)", sc["CN_ROLL"]), ("spiral ×1e6 (+ stable)", sc["SPIRAL"]*1e6)]
    a.axis("off"); a.set_title("Derivatives (lifting line, strip theory)")
    for k, (n, v) in enumerate(rows):
        yy = 0.92 - k*0.088
        a.text(0.02, yy, n, color=INK2, fontsize=9, transform=a.transAxes)
        a.text(0.98, yy, f"{v:+.4f}" if abs(v) < 100 else f"{v:+.1f}", color=INK, fontsize=9, ha="right",
               transform=a.transAxes, family="monospace")
    fig.suptitle(f"{name}: lateral-directional stability at CL {sc['cl_design']:g}", x=0.01, ha="left",
                 fontweight="bold", color=INK)
    fig.tight_layout(); fig.savefig(os.path.join(out, "stability.png"), dpi=130, bbox_inches="tight", pad_inches=0.15); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design", nargs="?", default="designs/wing1_8_default.scad")
    ap.add_argument("--out", default="output/wing1_8_default/report")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    W, B, C, SP, P, IT, sc = export(a.design)
    name = os.path.splitext(os.path.basename(a.design))[0]
    names = item_names(len(IT), sc.get("fs"), sc.get("motor", 1) > 0, sc.get("flaperon", 0) > 0)
    json.dump({"design": a.design, "name": name, "sc": sc, "polar_cols": POLAR_COLS, "polar": P.tolist(),
               "items": [{"name": n, "mass": m, "x": x} for n, (m, x) in zip(names, IT.tolist())]},
              open(os.path.join(a.out, "data.json"), "w"), indent=1)
    planform(W, B, C, sc, a.out, name)
    spanwise(SP, sc, a.out, name)
    polar(P, sc, a.out, name)
    mass(IT, sc, a.out, name)
    stability(sc, a.out, name)
    print(f"diagrams -> {a.out}/{{planform,spanwise,polar,mass,stability}}.png, data -> {a.out}/data.json")


if __name__ == "__main__":
    main()
