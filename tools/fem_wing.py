#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Structural analysis (FEM) of a design: spars, shell, joints, elevon hinges, impacts, load limits.

Finite-element models (PyNite, open source 3D frame FEM, MIT: https://github.com/JWock82/Pynite) built from
the design's geometry (exported from OpenSCAD: sections, spar axes, hinge axis, hinge stations, masses, the
lifting-line load distributions, fuselage sections):

  1  Wing (half span, clamped at the root face): the vase shell as a beam (thin-walled closed section of the
     actual section contour, LW-PLA), the main and rear carbon rods as beams on their real axes, tied to the
     shell at every station (glued in printed tubes fused to the ribs). Two stiffness models bound the load
     share: A, the shell fully effective; B, the shell's bending stiffness at 10 % (the 1-line skin between the
     ribs buckles at a few MPa, so in compression it sheds its load to the rods; its shear stiffness is scaled
     alike, so B is the rods-carry-everything bound). Rods are sized on B, the shell is checked on A. Loads: lifting-line lift (twist + angle-of-attack loadings at the CL of the case), section
     pitching moments, inertia relief of the wing masses, winglet mass.
  2  Spar layout study: rod diameters (rods and tubes) and rod end stations, each candidate checked for the
     ultimate loads (n_limit x safety factor, positive and negative), fit in the airfoil, tip deflection,
     and the shell alone outboard of the rod ends; the lightest that passes is recommended.
  3  Elevon on its hinges: the elevon shell as a beam on the TPU hinges (springs: the flex web as a fixed-guided
     beam) and the drive (the servo's horn) as a torsion spring; thin-airfoil flap loading (Glauert, with a
     viscous factor) at the design dive speed and at the manoeuvre speed. Hinge web stresses, glue, sag between
     hinges against the hinge gap, elevon twist, drive torque.
  4  Impacts (quasi-static FE stiffness + energy balance with the effective mass of the strike point):
     leading edge (2D frame of the nose section: skin, nose-box spokes, rib webs), wing tip (the wing model,
     tip forces up and aft; winglet: lateral), nose (the fuselage nose as a beam of its sandwich wall sections,
     head-on and 30 deg). For each: stiffness, force at first failure, elastic energy, the strike speed it takes
     elastically, the crush depth a strike at the scenario speed needs. LE construction study: spokes, nose-box
     depth, skin lines. LE crash (an obstacle at --vcrash): progressive crushing from the LE to the main spar, the
     crush force from the walls the crush front cuts at their mean crush stress (or the buckling stress), the
     energy against the strike's; crash construction study (no box, ribs through the box, spokes, box depth, skin).
  5  Limits: structural positive / negative load factors (governing component), V-n diagram with the stall
     lines and gust lines, manoeuvre speed.
  6  Spar joiner and centre fuselage (tools/joiner_fem.py): the clamped wing's root reactions (model B, both sides) on
     the rods, the joiner's V sleeves and ribs (PLA beams of their real sections on the swept axes, the rods on
     elastic bearings), the fuselage between the root faces as a box beam, the glue between the joiner and the
     cavity and the side-wall bearing; stresses, the share of the root moment the joiner carries, the root's
     rotation the clamped wing model leaves out. Also with the side-wall bore relieved (the rod bearing in the
     joiner only).

Writes output/<design>/report/fem.md (+ fem_*.png, fem.json): the results, a judgement of the design and
recommendations for the CAD library (spars, hinges, leading edge, nose).

Materials are ASSUMED typical values (see MAT) until the bending-shear test (docs/print-test.md, step 5) has measured
your LW-PLA's E, G, st_z and tau (printtest/material.json, loaded here); change the others for your rods. Vase parts are anisotropic:
the wing sections print standing on their root face, so spanwise bending stresses in the skin act ACROSS the
layers (interlayer strength); the section plane (LE impact) is the layer plane; the fuselage nose prints nose up.

usage: .venv/bin/python tools/fem_wing.py designs/wing1000_fin_winglet.scad [--out output/<name>/report]
       [--nlim 5 --nneg 2.5 --sf 1.5 --vd 25 --gust 5 --clmin -0.35] [--quick]
"""
import argparse, json, math, os, re, shutil, subprocess, sys, itertools
from fwrun import run          # subprocess.run that reports failed commands
import numpy as np
import material
from shapely.geometry import Polygon, LineString, Point
from Pynite import FEModel3D

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TMP = os.path.join(os.environ.get("TMPDIR", "/tmp"), "fem"); os.makedirs(TMP, exist_ok=True)
G0, RHO = 9.81, 1.225

# ---------------------------------------------------------------- materials (ASSUMED, N / mm / MPa)
MAT = {
    # foamed LW-PLA at the design's density (~0.65 g/cm3): along the extrusion (in the layer) / across the layers
    "lwpla": dict(E=1100.0, G=400.0, st_in=14.0, st_z=7.0, sc=14.0, tau=6.0, name="LW-PLA (foamed, 0.65 g/cm3)"),
    "pla":   dict(E=3500.0, G=1300.0, st_in=50.0, st_z=25.0, sc=60.0, tau=25.0, name="PLA"),
    # pultruded carbon rods / tubes: compression (micro-buckling) governs
    "cfrp":  dict(E=120000.0, G=5000.0, st=1400.0, sc=900.0, rho=1.55e-3, name="carbon rod / tube (pultruded)"),
    "steel": dict(E=200000.0, G=80000.0, tau=600.0, name="spring steel wire"),
    "tpu":   dict(E=26.0, st=35.0, s_allow=12.0, name="TPU 95A"),   # s_allow: repeated-load bending stress
    "glue_lw": dict(tau=3.0, st=3.0, name="epoxy on LW-PLA"),
    "glue_pla": dict(tau=5.0, st=5.0, name="epoxy PLA on PLA"),
    "screw_m2": dict(F=150.0, name="M2 self-tapping screw in printed PLA, shear (bearing in the pilot hole)"),
}
material.load(MAT["lwpla"])      # E, G, st_z, tau measured by the bending-shear test (printtest/material.json), if there
# carbon rod / tube catalogue: (label, outer d, inner d)
RODS_MAIN = [("3 rod", 3, 0), ("4x3 tube", 4, 3), ("4 rod", 4, 0), ("5x3 tube", 5, 3), ("5 rod", 5, 0), ("6x4 tube", 6, 4),
             ("8x6 tube", 8, 6), ("10x8 tube", 10, 8), ("12x10 tube", 12, 10), ("14x12 tube", 14, 12), ("14x10 tube", 14, 10), ("16x14 tube", 16, 14), ("16x12 tube", 16, 12),
             ("18x16 tube", 18, 16), ("18x14 tube", 18, 14), ("20x18 tube", 20, 18), ("20x16 tube", 20, 16)]
RODS_REAR = [("1.5 rod", 1.5, 0), ("2 rod", 2, 0), ("3x2 tube", 3, 2), ("3 rod", 3, 0), ("4x2 tube", 4, 2), ("5x3 tube", 5, 3),
             ("6x4 tube", 6, 4), ("8x6 tube", 8, 6)]

EXPORT = r"""
include <@DESIGN@>
part = "none";
FX_S_END = winglet ? S + winglet_stub : S;
// JSON objects (named keys): jobj([[key, value], ...]); a string value is quoted, [key, json, true] inserts json as is
function FX_jv(v) = is_string(v) ? str("\"", v, "\"") : str(v);
function FX_join(l, i = 0) = i >= len(l) ? "" : str(i > 0 ? ", " : "", l[i], FX_join(l, i + 1));
function jobj(kv) = str("{", FX_join([for (p = kv) str("\"", p[0], "\": ", len(p) > 2 && p[2] ? p[1] : FX_jv(p[1]))]), "}");
FX_SG = qsort(concat([for (k = [0:56]) FX_S_END*k/56], flaperon ? [FP_S0, FP_S1] : [], [s1, s2, s3, EL_S0, EL_S1, min(main_spar_end, FX_S_END), min(rear_spar_end, FX_S_END),
                   for (f = [0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]) FX_S_END*f]));
FX_SS = [for (i = [0:len(FX_SG) - 1]) if (FX_SG[i] <= FX_S_END && (i == 0 || FX_SG[i] - FX_SG[i - 1] > 0.8)) FX_SG[i]];
function FX_p2(r, s) = [for (q = r) let(p = to3d(q, s)) [p[0], p[1]]];
function FX_in_face(s) = has_face(s) && s <= EL_S1;
function FX_el_on(s) = (s >= EL_S0 && s <= EL_S1) || (flaperon && s >= FP_S0 && s <= FP_S1);   // a control surface
FX_STN = [for (s = FX_SS) jobj([["s", s], ["xle", xle(s)], ["c", chord(s)], ["tw", twist(s)], ["xc4", x_c4(s)],
        ["cm", af_blend(s, function(i) airfoils[i][3])], ["ring", FX_p2(FX_in_face(s) ? wing_ring(s) : foil_ring(s), s)],
        ["elring", FX_el_on(s) ? FX_p2(elevon_ring(s), s) : []], ["hinge", hinge_pt(s)], ["main", spar_axis_pt(0, s)],
        ["rear", spar_axis_pt(1, s)], ["hub", FX_p2([nose_hub(s)], s)[0]], ["foil", FX_p2(foil_ring(s), s)], ["xte", xte(s)]])];
FX_LLX = [for (q = LL_G) [q[0], q[1], q[2], q[3], q[6], q[7], q[8], ll_cm(q[0])]];
FX_XB = [for (k = [0:30]) lerp(X_NOSE + 0.5, JOINER_X0, k/30)];
FX_BODY = [for (X = FX_XB) [X, f_ring(X), X >= CAV_X0 + 0.5 ? cav_ring(X) : [], X >= HATCH_X0 && X <= HT_X1 ? hatch_ho(X) : 0]];
FX_HSX = [for (i = [0:HS_N - 1]) [hs_s(i), hs_len(i), hs_depth("wing", i), hs_depth("elevon", i)]];
FX_WNG_M = [for (i = [0:NWS]) ITEMS[i][0]];
FX_SCAL = [["span", span], ["bw", bw], ["S", S], ["S_END", FX_S_END], ["s1", s1], ["s2", s2], ["s3", s3],
        ["AREA", AREA], ["MAC", MAC], ["AR", AR], ["AUW", AUW], ["M_EMPTY", M_EMPTY], ["m_batt", battery_mass],
        ["X_BATT", X_BATT_BUILT], ["CG", CG_BUILT], ["NP", NP], ["cl_design", cl_design], ["CL_STALL", CL_STALL],
        ["AT0", LL_AT[0]], ["AA0", LL_AA[0]], ["lw", line_width], ["slit_w", slit_w], ["bridge_h", bridge_h],
        ["ribgrid", ribgrid], ["rho_wing", rho_wing], ["rho_body", rho_body], ["body_lw", body_lw],
        ["body_wall", body_wall], ["main_d", main_spar_d], ["rear_d", rear_spar_d], ["main_end", main_spar_end],
        ["rear_end", rear_spar_end], ["spar_clear", spar_clearance], ["main_gpm", main_spar_gpm],
        ["rear_gpm", rear_spar_gpm], ["joint_len", joint_len], ["joint_gap", joint_gap], ["EL_S0", EL_S0],
        ["EL_S1", EL_S1], ["throw", elevon_throw], ["hinge_gap", hinge_gap],
        ["hs_w", hinge_slot[0]], ["hs_t", hinge_slot[2]], ["hs_leaf", hinge_tpu[0]], ["hs_web", hinge_tpu[1]],
        ["hs_flex", hinge_tpu[2]], ["FS", FS ? 1 : 0], ["nose_box", nose_box ? 1 : 0], ["nose_pos", nose_box_pos],
        ["nose_spokes", nose_spokes], ["winglet", winglet ? 1 : 0], ["WL_M", winglet ? WL_M : 0],
        ["WL_HV", winglet ? WL_HV : 0], ["WL_C", winglet ? winglet_chord[0] : 0], ["WL_T", winglet ? winglet_t : 0],
        ["WL_SV", winglet ? WL_SV : 0], ["X_NOSE", X_NOSE], ["JOINER_X0", JOINER_X0], ["JOINER_X1", JOINER_X1],
        ["CAV_X0", CAV_X0], ["hatch_w", hatch_w], ["servo_s", WS ? servo_cell()[1] : 0],
        ["servo_m", WS ? servo_mass + servo_box_mass : 0], ["WNG_M", FX_WNG_M], ["tip_cap", tip_cap_len],
        ["two_sec", two_sec ? 1 : 0], ["wing_z", wing_z], ["WL_L4", winglet ? WL_L4 : 0], ["root_chord", root_chord],
        ["ell_fill", ell_fill], ["sweep", sweep], ["motor_mass", motor ? motor_mass : 0], ["tail_x", tail_x],
        ["CONE_X2", CONE_X2], ["elevon_cap", elevon_cap], ["body_split", body_split], ["body_mid", BM_ON ? BM_X : 1e4], ["ledge_len", ledge_len],
        ["flaperon", flaperon ? 1 : 0], ["FP_S0", FP_S0], ["FP_S1", FP_S1], ["WS", WS ? 1 : 0],
        ["ribs_nose", RIBS_NOSE ? 1 : 0]];
// spar joiner and the fuselage between the root faces (tools/joiner_fem.py): Y stations (right side), per spar the
// cavity floor / ceiling and half width at the sleeve axis, the fuselage's longitudinal section (X, top, bottom) at Y
FX_JY = qsort(concat([for (k = [0:36]) bw*k/36], [joiner_a(0), joiner_rib_y, bw - body_wall/2, 0.5, joiner_gap/2, JB_W/2, JS_Y],
                     [for (k = [1:16]) joiner_a(0) - 0.6*k], [for (k = [1:5]) JB_W/2*k/6]));
FX_JS = [for (Y = FX_JY) [Y, [for (i = [0, 1]) let(P = joiner_p0(i) + Y*joiner_dir(i)) [P, cav_floor(P[0], Y), cav_ceil(P[0], Y), cav_a(P[0])]],
          let(x0 = b_xle(Y), x1 = b_xte(Y)) [for (k = [0:40]) let(X = lerp(x0, x1, k/40)) [X, b_up(X, Y), b_lo(X, Y)]],
          [for (k = [0:10]) cav_floor(lerp(JB_X[0], JB_X[1], k/10), min(Y, JB_W/2))]]];
echo(str("JOINERJSON ", jobj([["geo", jobj([["T", JOINER_T], ["a", joiner_a(0)], ["d0", joiner_d(0)],
          ["d1", joiner_d(1)], ["dir0", joiner_dir(0)], ["dir1", joiner_dir(1)], ["p00", joiner_p0(0)],
          ["p01", joiner_p0(1)], ["rib", joiner_rib], ["rib_h", joiner_rib_h], ["rib_y", joiner_rib_y],
          ["plate", joiner_plate], ["hx0", HATCH_X0], ["hx1", HT_X1], ["hatch_w", hatch_w], ["wall", body_wall],
          ["blw", body_lw], ["xle0", xle(0)], ["xte0", xte(0)], ["bw", bw], ["clear", spar_clearance],
          ["drop", drop_bay ? 1 : 0], ["hang", JB_FLOOR ? 0 : 1], ["jb_w", JB_W], ["jb_x", JB_X], ["jb_zt", JB_ZT],
          ["zb", JN_ZB], ["pad", JP_ON ? [jp_y0(0), jp_y0(1)] : [999, 999]], ["js_p", JS_P], ["js_grip", JS_GRIP], ["gap", joiner_gap], ["jb_t", joiner_base_t],
          ["screw", joiner_screw], ["x0", JOINER_X0], ["x1", JOINER_X1]]), true],
          ["stations", FX_JS]])));
// FEMJSON: one object; tables: lifting line rows [s, ...], body rows [X, outer ring, cavity ring, hatch half width],
// hinge slots [s, len, depth wing, depth elevon], wing sections, mass items
echo(str("FEMJSON ", jobj([["scal", jobj(FX_SCAL), true], ["stations", str("[", FX_join(FX_STN), "]"), true],
          ["ll", FX_LLX], ["body", FX_BODY], ["hinge_slots", FX_HSX], ["wsec", WSEC], ["items", [for (i = [0:len(ITEMS) - 1]) ITEMS[i]]]])));
"""


JOINER_EXPORT = None      # the joiner / centre fuselage geometry of the last export (tools/joiner_fem.py)


def export(design):
    scad = os.path.join(TMP, re.sub(r"\W", "_", design) + ".scad"); echo = scad[:-5] + ".echo"
    open(scad, "w").write(EXPORT.replace("@DESIGN@", os.path.join(ROOT, design)))
    # the JS engine of the browser designer (web/cli.mjs, same echo, ~20x faster) when Node.js is installed;
    # FW_ENGINE=openscad forces desktop OpenSCAD
    js = os.environ.get("FW_ENGINE", "js") == "js" and shutil.which("node")
    cmd = ["node", os.path.join(ROOT, "web", "cli.mjs"), scad, "-o", echo] if js else ["openscad", "-o", echo, scad]
    run(cmd, capture_output=True, cwd=ROOT)
    m = re.search(r"FEMJSON (\{.*\})\"", open(echo).read())
    if not m:
        sys.exit(f"export of {design} failed, see {echo}")
    F = json.loads(m.group(1))
    mj = re.search(r"JOINERJSON (\{.*\})\"", open(echo).read())
    global JOINER_EXPORT
    JOINER_EXPORT = json.loads(mj.group(1)) if mj else None
    return F["scal"], F["stations"], np.array(F["ll"]), F["body"], F["hinge_slots"], F["wsec"], F["items"]


# ---------------------------------------------------------------- section properties
def thin_wall(ring, t):
    """closed thin-walled section along the polygon ring (x, y), wall t: A, centroid, I about the horizontal
    axis (vertical bending, Iz), I about the vertical axis (chordwise bending, Iy), Bredt J, enclosed area,
    extreme fibre distances"""
    p = np.asarray(ring, float); q = np.roll(p, -1, 0); L = np.linalg.norm(q - p, axis=1)
    A = t*L.sum()
    xc = t*np.sum(L*(p[:, 0] + q[:, 0])/2)/A; yc = t*np.sum(L*(p[:, 1] + q[:, 1])/2)/A
    Ix = t*np.sum(L*(p[:, 1]**2 + p[:, 1]*q[:, 1] + q[:, 1]**2)/3) - A*yc*yc
    Iy = t*np.sum(L*(p[:, 0]**2 + p[:, 0]*q[:, 0] + q[:, 0]**2)/3) - A*xc*xc
    Ae = abs(np.sum(p[:, 0]*q[:, 1] - q[:, 0]*p[:, 1]))/2
    J = 4*Ae*Ae*t/L.sum()
    return dict(A=A, xc=xc, yc=yc, Iz=Ix, Iy=Iy, J=J, Ae=Ae, per=L.sum(),
                cy=max(p[:, 1].max() - yc, yc - p[:, 1].min()), cx=max(p[:, 0].max() - xc, xc - p[:, 0].min()))


def rod_sec(do, di):
    A = math.pi/4*(do**2 - di**2); I = math.pi/64*(do**4 - di**4)
    return dict(A=A, I=I, J=2*I, ro=do/2)


def thickness_at(ring, x):
    """section depth at chord position x (vertical line through the polygon)"""
    P = Polygon(ring)
    if not P.is_valid:
        P = P.buffer(0)
    y0, y1 = min(p[1] for p in ring) - 5, max(p[1] for p in ring) + 5
    g = P.intersection(LineString([(x, y0), (x, y1)]))
    return g.length


# ---------------------------------------------------------------- loads
class Design:
    def __init__(self, design, args):
        self.name = os.path.splitext(os.path.basename(design))[0]
        self.sc, self.st, self.ll, self.body, self.hs, self.wsec, self.items = export(design)
        sc = self.sc
        self.W = sc["AUW"]/1000*G0                          # N
        self.args = args
        self.s = np.array([r["s"] for r in self.st])
        self.secs = [thin_wall(r["ring"], sc["lw"]) for r in self.st]
        self.elsecs = [thin_wall(r["elring"], sc["lw"]) if r["elring"] else None for r in self.st]
        # the shell's beam axis: a straight swept line fitted to the section centroids outboard of the root
        # fairing (a centroid line kinked by the fairing would turn bending into torsion of a skewed member)
        sel = self.s >= 0.15*sc["S"]
        xs, ys = np.array([q["xc"] for q in self.secs]), np.array([q["yc"] for q in self.secs])
        self.xax = np.polyval(np.polyfit(self.s[sel], xs[sel], 1), self.s)
        self.yax = np.polyval(np.polyfit(self.s[sel], ys[sel], 1), self.s)
        # mass per mm of span (one side), at the section's 45 % chord: shell + ribs by section (proportional to
        # the perimeter), elevon, winglet at the tip; rods are added per layout
        per = np.array([q["per"] for q in self.secs])
        m = np.zeros(len(self.s))
        for k, (a, b) in enumerate(self.wsec):
            sel = (self.s >= a - 1e-6) & (self.s <= b + 1e-6)
            if sel.sum() > 1:
                w = per*sel; m += w/np.trapezoid(w, self.s)*sc["WNG_M"][k]/2
        el = np.array([e["per"] if e else 0 for e in self.elsecs])
        if el.sum() > 0:
            m += el/np.trapezoid(el, self.s)*sc["WNG_M"][-1]/2
        self.m_lin = m/1000                                 # kg / mm
        self.tip_mass = sc["WL_M"]/1000 if sc["winglet"] else 0.0
        # VLM data if present (trimmed stall CL, inertias)
        vt = os.path.join(args.out, "vlm.txt")
        txt = open(vt).read() if os.path.exists(vt) else ""
        mm = re.search(r"as built.*?trimmed stall CL ([\d.]+)", txt, re.S)
        self.clmax = float(mm.group(1)) if mm else 0.85*sc["CL_STALL"]
        mi = re.search(r"Ixx ([\d.]+), Iyy ([\d.]+), Izz ([\d.]+)", txt)
        if mi:
            self.I = [float(x)*1e-3 for x in mi.groups()]      # kg m^2
        else:                                               # rough: wing mass at 40 % of the half span
            mw = sum(sc["WNG_M"])/1000; r = 0.4*sc["span"]/2000
            self.I = [mw*r*r + 2*self.tip_mass*(sc["span"]/2000)**2, 0.05*sc["AUW"]/1000*(sc["MAC"]/1000)**2*20,
                      mw*r*r*1.1 + 2*self.tip_mass*(sc["span"]/2000)**2]

    def q(self, V):
        return 0.5*RHO*V*V*1e-6                            # N/mm2

    def strip_loads(self, n, V, delta=0.0):
        """lift [N] and pitching moment [N mm] of the wing strips (y >= bw) at load factor n and speed V:
        the lifting line's twist loading + alpha loading for the CL that n needs at V"""
        sc, L = self.sc, self.ll
        CL = n*self.W/(self.q(V)*sc["AREA"])
        al = (CL/(math.pi*sc["AR"]) - sc["AT0"])/sc["AA0"]
        cl = L[:, 5] + al*L[:, 4] + delta*L[:, 6]
        wing = L[:, 0] >= sc["bw"]
        s = L[wing, 0] - sc["bw"]; c = L[wing, 2]; dy = L[wing, 1]
        lift = self.q(V)*c*cl[wing]*dy
        mom = self.q(V)*c*c*L[wing, 7]*dy                  # nose-up positive
        return s, lift, mom, L[wing, 3], CL, cl[wing]


def solve(m):
    """linear analysis; PyNite's residual stability test (1e-6) trips on the stiff rod / shell ties, so it is off
    and replaced by an equilibrium check: the support reactions must balance the applied loads in every combo"""
    m.analyze_linear(check_stability=False, check_statics=False)
    for c in m.load_combos:
        app = sum(sum(v*f for cs, f in m.load_combos[c].factors.items() for d, v, case in nd.NodeLoads if d == "FY" and case == cs)
                  for nd in m.nodes.values())
        rx = sum(nd.RxnFY[c] for nd in m.nodes.values() if c in nd.RxnFY)
        sp = sum(abs(nd.DY[c])*nd.spring_DY[0] for nd in m.nodes.values() if getattr(nd, "spring_DY", [None])[0])
        if abs(app + rx) > 0.01*max(1e-6, sum(abs(v) for nd in m.nodes.values() for d, v, cs in nd.NodeLoads if d in ("FX", "FY", "FZ"))) + sp:
            raise RuntimeError(f"FE equilibrium check failed in {c}: applied {app:.4g}, reactions {rx:.4g}")


# ---------------------------------------------------------------- wing FE model
def wing_model(D, main, rear, main_end, rear_end, shell_k=1.0, cases=(), extra=None):
    """half-wing frame model. main / rear: (do, di) or None; ends: rod end stations. cases: list of
    (name, n, V). extra: dict case -> list of (node, dof, value) point loads. Returns the model and node maps.
    Frame: GX = span s (outboard), GY = up, GZ = -x (forward)."""
    sc, E = D.sc, MAT["lwpla"]
    m = FEModel3D()
    m.add_material("lw", E["E"]*shell_k, E["G"]*shell_k, 0.35, 1e-9)
    m.add_material("lwt", E["E"], E["G"], 0.35, 1e-9)      # torsion / link reference
    m.add_material("cf", MAT["cfrp"]["E"], MAT["cfrp"]["G"], 0.3, 1e-9)
    # ties rod <-> shell: steel-like and stout (>> the rods' stiffness, but well conditioned: a much stiffer tie
    # trips PyNite's residual check)
    m.add_material("rig", 2e5, 8e4, 0.3, 1e-9)
    m.add_section("rig", 30.0, 500.0, 500.0, 1000.0)
    s = D.s
    for k, r in enumerate(D.st):
        q = D.secs[k]
        m.add_node(f"S{k}", s[k], D.yax[k], -D.xax[k])
    for k in range(len(s) - 1):
        a, b = D.secs[k], D.secs[k + 1]
        nm = f"sh{k}"
        m.add_section(nm, (a["A"] + b["A"])/2, (a["Iy"] + b["Iy"])/2, (a["Iz"] + b["Iz"])/2, (a["J"] + b["J"])/2)
        m.add_member(f"SH{k}", f"S{k}", f"S{k + 1}", "lw", nm)
    rods = {}
    for tag, rd, key, end in (("M", main, "main", main_end), ("R", rear, "rear", rear_end)):
        if rd is None:
            continue
        sec = rod_sec(*rd); m.add_section(tag, sec["A"], sec["I"], sec["I"], sec["J"])
        ks = [k for k in range(len(s)) if s[k] <= end + 1e-6]
        for k in ks:
            p = D.st[k][key]
            m.add_node(f"{tag}{k}", s[k], p[1], -p[0])
            m.add_member(f"L{tag}{k}", f"S{k}", f"{tag}{k}", "rig", "rig")
            if k > 0:                                      # the tube holds the rod laterally, it does not clamp its rotation
                m.def_releases(f"L{tag}{k}", Rxj=True, Ryj=True, Rzj=True)
        for a, b in zip(ks[:-1], ks[1:]):
            m.add_member(f"{tag}M{a}", f"{tag}{a}", f"{tag}{b}", "cf", tag)
        rods[tag] = dict(ks=ks, sec=sec, end=s[ks[-1]])
        m.def_support(f"{tag}{ks[0]}", True, True, True, True, True, True)
    m.def_support("S0", True, True, True, True, True, True)
    for nm, n, V in cases:
        sl, lift, mom, xc4, CL, cl = D.strip_loads(n, V)
        F = np.zeros(len(s)); Mx = np.zeros(len(s))
        for j in range(len(sl)):
            k = int(np.clip(np.searchsorted(s, sl[j]) - 1, 0, len(s) - 2)); t = (sl[j] - s[k])/(s[k + 1] - s[k])
            for kk, w in ((k, 1 - t), (k + 1, t)):
                F[kk] += w*lift[j]
                Mx[kk] += w*((xc4[j] - D.xax[kk])*lift[j] - mom[j])
        # inertia relief: wing mass at 45 % chord (+ rods: in their own nodes), winglet at the tip
        ds = np.gradient(s)
        for k in range(len(s)):
            wm = -n*G0*D.m_lin[k]*ds[k]
            xm = D.st[k]["xle"] + 0.45*D.st[k]["c"]
            F[k] += wm; Mx[k] += (xm - D.xax[k])*wm
        F[-1] += -n*G0*D.tip_mass
        for tag, rd in rods.items():
            gpm = (MAT["cfrp"]["rho"]*rd["sec"]["A"])               # kg/m -> g/mm = kg/m
            for k in rd["ks"]:
                m.add_node_load(f"{tag}{k}", "FY", -n*G0*gpm*ds[k]/1000, case=nm)
        for k in range(len(s)):
            m.add_node_load(f"S{k}", "FY", F[k], case=nm)
            m.add_node_load(f"S{k}", "MX", Mx[k], case=nm)
        m.add_load_combo(nm, {nm: 1.0})
    for nm, loads in (extra or {}).items():
        for node, dof, v in loads:
            m.add_node_load(node, dof, v, case=nm)
        m.add_load_combo(nm, {nm: 1.0})
    solve(m)
    return m, rods


def wing_results(D, m, rods, combo, shell_k=1.0):
    """per station: shell N, My, Mz, T and stresses; rod stresses; tip deflection and twist"""
    s = D.s; out = dict(s=s[:-1])
    sh = [m.members[f"SH{k}"] for k in range(len(s) - 1)]
    val = lambda mb, f, d=None: max(abs(getattr(mb, f)(*((d,) if d else ()), 0, combo)), abs(getattr(mb, f)(*((d,) if d else ()), mb.L(), combo)))
    Mz = np.array([val(mb, "moment", "Mz") for mb in sh]); My = np.array([val(mb, "moment", "My") for mb in sh])
    T = np.array([val(mb, "torque") for mb in sh]); N = np.array([val(mb, "axial") for mb in sh])
    out.update(Mz=Mz, My=My, T=T, N=N)
    sig_t, sig_c, tau = [], [], []
    for k in range(len(s) - 1):
        a = D.secs[k]
        b = N[k]/a["A"]; mz = Mz[k]*a["cy"]/(a["Iz"]*shell_k)*shell_k; my = My[k]*a["cx"]/(a["Iy"]*shell_k)*shell_k
        sig_t.append(b + mz + my); sig_c.append(b + mz + my)
        tau.append(T[k]/(2*a["Ae"]*D.sc["lw"]))
    out.update(sig_shell=np.array(sig_t), tau_shell=np.array(tau))
    for tag, rd in rods.items():
        ks = rd["ks"]; sec = rd["sec"]; ss, sg, mm = [], [], []
        for a, b in zip(ks[:-1], ks[1:]):
            mb = m.members[f"{tag}M{a}"]
            for x in (0, mb.L()):
                M = math.hypot(mb.moment("My", x, combo), mb.moment("Mz", x, combo))
                Nn = abs(mb.axial(x, combo))
                ss.append(s[a] if x == 0 else s[b]); sg.append(Nn/sec["A"] + M*sec["ro"]/sec["I"]); mm.append(M)
        out[f"sig_{tag}"] = (np.array(ss), np.array(sg), np.array(mm))
        # load the last tie hands to the shell (rod end): bearing on the printed tube
        lk = m.members[f"L{tag}{ks[-1]}"]
        out[f"end_{tag}"] = math.hypot(lk.shear("Fy", 0, combo), lk.shear("Fz", 0, combo))
    tip = m.nodes[f"S{len(s) - 1}"]
    out.update(tip_dy=tip.DY[combo], tip_dz=tip.DZ[combo], tip_rx=math.degrees(tip.RX[combo]))
    out["dy"] = np.array([m.nodes[f"S{k}"].DY[combo] for k in range(len(s))])
    out["rx"] = np.degrees([m.nodes[f"S{k}"].RX[combo] for k in range(len(s))])
    return out


# ---------------------------------------------------------------- flight envelope cases
def envelope(D, a):
    sc = D.sc; S = sc["AREA"]/1e6; W = D.W
    vs1 = math.sqrt(2*W/(RHO*S*D.clmax))
    va = vs1*math.sqrt(a.nlim)                             # manoeuvre speed (stall line meets n_lim)
    vneg = math.sqrt(2*a.nneg*W/(RHO*S*abs(a.clmin)))
    return dict(vs1=vs1, va=va, vneg=vneg, vd=a.vd)


def cases_for(D, a, env, f=1.0):
    """ultimate cases (n x sf x f): positive at the stall corner (V_A, CL max) and at V_D; negative likewise"""
    n1, n2 = a.nlim*a.sf*f, -a.nneg*a.sf*f
    return [("P_A", n1, env["va"]), ("P_D", n1, env["vd"]), ("N_A", n2, max(env["vneg"], env["vs1"])), ("N_D", n2, env["vd"])]


def rod_ratio(res, tag, n):
    """stress / strength of a rod (compression side governs for pultruded carbon)"""
    if f"sig_{tag}" not in res:
        return 0.0
    return res[f"sig_{tag}"][1].max()/MAT["cfrp"]["sc"]


# ---------------------------------------------------------------- spar layout study
def fit_ok(D, key, d, end):
    """the printed tube fits where the rod ends: depth >= OD + 2 lines + 0.5 (as lib/report.scad)"""
    sc = D.sc; od = d + sc["spar_clear"] + 2*sc["lw"] + 2*sc["slit_w"]
    k = int(np.argmin(abs(D.s - end)))
    x = D.st[k][key][0]
    return thickness_at(D.st[k]["ring"], x) >= od + 2*sc["lw"] + 0.5


def shell_alone_ratio(D, resA, end):
    """the shell alone outboard of the rods (model A): interlayer tension and skin buckling"""
    s = resA["s"]; sel = s >= end - 1e-6
    if not sel.any():
        return 0.0
    st = resA["sig_shell"][sel]
    crit = np.array([min(MAT["lwpla"]["st_z"], skin_buckle(D, k)) for k in np.where(sel)[0]])
    return float((st/crit).max())


def skin_buckle(D, k):
    """compression buckling of the 1-line skin between the ribs (flat plate b = rib pitch, curved: 0.3 E t / R)"""
    sc, E = D.sc, MAT["lwpla"]["E"]
    t, b = sc["lw"], sc["ribgrid"]/math.sqrt(2)
    flat = 3.6*E*(t/b)**2
    c = D.st[k]["c"]; th = max(1.0, D.secs[k]["cy"]*2)
    R = c*c/(16*th) + th/4                                # upper surface radius ~ chord / camber of the half section
    return max(flat, 0.3*E*t/R)


def layout_study(D, a, env):
    sc = D.sc; S_END = sc["S_END"]
    ends = sorted(set([round(S_END*f, 1) for f in (0.55, 0.7, 0.85, 1.0)] + [round(min(sc["main_end"], S_END), 1)]))
    rends = sorted(set([round(S_END*f, 1) for f in (0.45, 0.6, 0.75, 1.0)] + [round(min(sc["rear_end"], S_END), 1)]))
    cases = cases_for(D, a, env)
    rows = []
    mains = [r for r in RODS_MAIN if r[1] <= sc["main_d"] + 1e-6] if not a.quick else [r for r in RODS_MAIN if r[1] in (3, 4, 5)]
    rears = [r for r in RODS_REAR if r[1] <= max(sc["rear_d"], 2) + 1e-6]
    for (ml, mdo, mdi), (rl, rdo, rdi), me, re_ in itertools.product(mains, rears, ends, rends):
        fit = fit_ok(D, "main", mdo, me) and fit_ok(D, "rear", rdo, re_)
        if not fit:
            continue
        rows.append(dict(layout_check(D, a, cases, (mdo, mdi), (rdo, rdi), me, re_), main=ml, rear=rl))
    return rows


def layout_check(D, a, cases, md, rd, me, re_):
    """one spar layout: rods at the ultimate cases (model B), the shell alone outboard of the rods (A), tip deflection
    at the limit load (B), tip strike (A), rod mass of both wings (g)"""
    S_END = D.sc["S_END"]
    mB, rB = wing_model(D, md, rd, me, re_, 0.1, cases)
    rr = max(max(rod_ratio(wing_results(D, mB, rB, c, 0.1), t, None) for t in ("M", "R")) for c, _, _ in cases)
    mA, rA = wing_model(D, md, rd, me, re_, 1.0, cases, extra={"T_up": [(f"S{len(D.s) - 1}", "FY", 1.0)]})
    resA = [wing_results(D, mA, rA, c) for c, _, _ in cases]
    vt = tip_strike(D, wing_results(D, mA, rA, "T_up"), "up")["vcrit"]
    sh = max(shell_alone_ratio(D, r, min(me, re_)) for r in resA)
    resL = wing_results(D, mB, rB, "P_A", 0.1)
    defl = abs(resL["tip_dy"])/(a.sf)/S_END*100            # % of the half span at limit load (model B)
    mass = 2*(MAT["cfrp"]["rho"]*rod_sec(*md)["A"]*me + MAT["cfrp"]["rho"]*rod_sec(*rd)["A"]*re_)
    ok = rr <= 1 and sh <= 1 and defl <= a.defl and vt >= a.vtip
    return dict(me=me, re=re_, md=md, rd=rd, rod_ratio=rr, shell_ratio=sh, defl=defl, mass=mass, vtip=vt, ok=ok)


def tip_strike(D, res, kind):
    """unit tip load result (model A) -> stiffness, force at first failure (rods, shell across the layers),
    elastic energy, effective mass of the tip (roll / yaw inertia), strike speed carried elastically"""
    dd = abs(res["tip_dy"]) if kind == "up" else abs(res["tip_dz"]); kk = 1/max(dd, 1e-12)
    rr = max(rod_ratio(res, "M", 1), rod_ratio(res, "R", 1), float((res["sig_shell"]/MAT["lwpla"]["st_z"]).max()))
    F = 1/rr; me = m_eff(D.sc["AUW"]/1000, D.I[0] if kind == "up" else D.I[2], (D.sc["bw"] + D.sc["S_END"])/1000)
    U = F*F/(2*kk)
    return dict(k=kk, F_fail=F, U=U, me=me, vcrit=math.sqrt(2*U/1000/me))


# ---------------------------------------------------------------- elevon and hinges
def flap_load(E, alpha, delta, n_terms=120):
    """thin-airfoil (Glauert) flapped plate: normal force on the flap / (q c) and its centre of pressure
    (fraction of the flap chord aft of the hinge), for alpha and delta in rad (delta + TE down)"""
    th_h = math.acos(1 - 2*(1 - E))                       # hinge at x/c = 1 - E
    A0 = alpha + delta*(math.pi - th_h)/math.pi
    nn = np.arange(1, n_terms + 1); An = 2*delta*np.sin(nn*th_h)/(nn*math.pi)
    th = np.linspace(th_h, math.pi - 1e-6, 600)
    dcp = 4*(A0*(1 + np.cos(th))/np.sin(th) + (An[:, None]*np.sin(nn[:, None]*th)).sum(0))
    xc = (1 - np.cos(th))/2; dx = np.sin(th)/2
    N = np.trapezoid(dcp*dx, th)
    xcp = np.trapezoid(dcp*dx*xc, th)/N if abs(N) > 1e-9 else 1 - E/2
    return N, (xcp - (1 - E))/E


def cs_span(sc, surf):
    """span of a control surface: "el" elevon, "fp" flaperon"""
    return (sc["FP_S0"], sc["FP_S1"]) if surf == "fp" else (sc["EL_S0"], sc["EL_S1"])


def elevon_analysis(D, a, env, add_hinge=None, surf="el"):
    """a control surface (surf "el": elevon, "fp": flaperon) as a beam on its TPU hinges and its drive"""
    sc = D.sc; s0, s1 = cs_span(sc, surf)
    idx = [k for k, r in enumerate(D.st) if r["elring"] and s0 - 1e-6 <= r["s"] <= s1 + 1e-6]
    s = D.s[idx]
    tpu = MAT["tpu"]
    w, t, Lf = sc["hs_w"], sc["hs_web"], sc["hs_flex"]
    k_h = 12*tpu["E"]*(w*t**3/12)/Lf**3                   # N/mm, fixed-guided flex web
    own = [h for h in D.hs if s0 <= h[0] <= s1]           # this surface's hinges
    hs_s = [h[0] for h in own] + ([add_hinge] if add_hinge else [])
    hsd = own + ([own[-1]] if add_hinge else [])
    # drive: the fuselage servo's horn at the inboard end (the flaperon, or the elevon of an elevon-only wing), else the wing servo's horn;
    # stiff (servo gears)
    root = sc["FS"] and (surf == "fp" or not sc.get("flaperon"))
    k_t = 2e5; drive_s = s[0] if root else sc["servo_s"]     # N mm / rad
    res = []
    for nm, V, dmax in (("V_D, 10 deg", env["vd"], 10.0), ("V_A, full throw", env["va"], min(sc["throw"], 20.0))):
        m = FEModel3D()
        m.add_material("lw", MAT["lwpla"]["E"], MAT["lwpla"]["G"], 0.35, 1e-9)
        nodes = sorted(set(list(s) + hs_s + [drive_s]))
        nodes = [x for i, x in enumerate(nodes) if i == 0 or x - nodes[i - 1] > 0.5]
        sec = lambda x: D.elsecs[idx[int(np.argmin(abs(s - x)))]]
        for i, x in enumerate(nodes):
            m.add_node(f"E{i}", x, 0, 0)
        for i in range(len(nodes) - 1):
            q = sec((nodes[i] + nodes[i + 1])/2)
            m.add_section(f"e{i}", q["A"], q["Iy"], q["Iz"], q["J"])
            m.add_member(f"EM{i}", f"E{i}", f"E{i + 1}", "lw", f"e{i}")
        ih = [int(np.argmin([abs(x - h) for x in nodes])) for h in hs_s]
        idr = int(np.argmin([abs(x - drive_s) for x in nodes]))
        for i in ih:
            m.def_support_spring(f"E{i}", "DY", k_h)
            m.def_support(f"E{i}", False, False, True, False, False, False)
        m.def_support_spring(f"E{idr}", "RX", k_t)
        m.def_support(f"E{idr}", True, False, True, False, True, False)
        if root:                                           # the servo's shaft also carries the inboard end
            m.def_support_spring("E0", "DY", 50.0)
        # loads: flap normal force per span from the section's alpha (lift at n = 1) and the deflection
        sl, lift, mom, xc4, CL, cl = D.strip_loads(1.0, V)
        q = D.q(V); tot, hm = 0.0, 0.0
        for i, x in enumerate(nodes):
            k = idx[int(np.argmin(abs(s - x)))]; r = D.st[k]
            cf = r["xte"] - r["hinge"][0]; E = cf/r["c"]
            alpha = float(np.interp(x, sl, cl))/(2*math.pi)
            N1, x1 = flap_load(E, alpha*0.9, 0.0); N2, x2 = flap_load(E, 0.0, math.radians(dmax))
            N2 *= 0.65                                    # viscous flap effectiveness (VLM elevon polars ~0.66)
            dx = (nodes[min(i + 1, len(nodes) - 1)] - nodes[max(i - 1, 0)])/2
            f = q*r["c"]*(N1 + N2)*dx                      # N (normal to the elevon)
            arm = ((N1*x1 + N2*x2)/(N1 + N2) if abs(N1 + N2) > 1e-9 else 0.5)*cf
            m.add_node_load(f"E{i}", "FY", f, case="L"); m.add_node_load(f"E{i}", "MX", -f*arm, case="L")
            tot += f; hm += f*arm
        m.add_load_combo("L", {"L": 1.0})
        solve(m)
        Pk = [abs(m.nodes[f"E{i}"].DY["L"])*k_h for i in ih]
        sag = max(abs(m.nodes[f"E{i}"].DY["L"]) for i in range(len(nodes)))
        twist = max(abs(math.degrees(m.nodes[f"E{i}"].RX["L"] - m.nodes[f"E{idr}"].RX["L"])) for i in range(len(nodes)))
        T_drive = abs(m.nodes[f"E{idr}"].RX["L"])*k_t
        sig_web = [3*P*Lf/(w*t*t) for P in Pk]
        tau_glue = [P/(2*w*min(h[2], h[3])) for P, h in zip(Pk, hsd)]
        dys = [abs(m.nodes[f"E{i}"].DY["L"]) for i in range(len(nodes))]
        s_sag = nodes[int(np.argmax(dys))]
        res.append(dict(case=nm, V=V, delta=dmax, F=tot, H=hm, P=Pk, sag=sag, twist=twist, T=T_drive,
                        sig_web=sig_web, tau_glue=tau_glue, k_h=k_h, nodes=nodes, s_sag=s_sag,
                        dy=[m.nodes[f"E{i}"].DY["L"] for i in range(len(nodes))],
                        rx=[math.degrees(m.nodes[f"E{i}"].RX["L"]) for i in range(len(nodes))], hs=[nodes[i] for i in ih],
                        root=root, n_h=len(hs_s)))
    return res


# ---------------------------------------------------------------- leading-edge section (2D frame)
def le_section(D, k, spokes=None, pos=None, t_skin=None, F=1.0, ang=0.0):
    """2D frame of the front of section k (in the layer plane): skin from the main spar's chord position
    round the LE, the nose-box spokes from the hub, rib webs between the box and the spar. Unit width b
    (one rib pitch). Load F at the LE, ang deg below the chord line (0 = head on). Returns stiffness,
    stresses per unit F, spoke buckling load."""
    sc = D.sc; r = D.st[k]; lw = sc["lw"]
    t_skin = t_skin or lw; b = sc["ribgrid"]/math.sqrt(2)
    spokes = sc["nose_spokes"] if spokes is None else spokes
    pos = sc["nose_pos"] if pos is None else pos
    foil = np.array(r["foil"]); xs = r["main"][0]
    P = Polygon(foil).buffer(0)
    ile = int(np.argmin(foil[:, 0]))
    # skin polyline from the upper spar point round the LE to the lower spar point, resampled ~1.5 mm
    up = foil[:ile + 1][::-1]; lo = foil[ile:]
    up = up[up[:, 0] <= xs]; lo = lo[lo[:, 0] <= xs]
    path = np.vstack([up[::-1], lo[1:]])
    seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    ns = max(20, int(seg[-1]/1.5)); u = np.linspace(0, seg[-1], ns)
    pts = np.c_[np.interp(u, seg, path[:, 0]), np.interp(u, seg, path[:, 1])]
    m = FEModel3D()
    m.add_material("lw", MAT["lwpla"]["E"], MAT["lwpla"]["G"], 0.35, 1e-9)
    m.add_section("skin", b*t_skin, b*t_skin**3/12, b**3*t_skin/12, b*t_skin**3/3)
    m.add_section("web", b*2*lw, b*(2*lw)**3/12, b**3*2*lw/12, b*(2*lw)**3/3)
    for i, p in enumerate(pts):
        m.add_node(f"K{i}", p[0], p[1], 0)
    for i in range(len(pts) - 1):
        m.add_member(f"SK{i}", f"K{i}", f"K{i + 1}", "lw", "skin")
    webs = []
    def connect(p0, nd0, direction_pts):
        pass
    xle = foil[:, 0].min(); c = r["c"]
    hub = None
    if spokes and D.sc["nose_box"]:
        hx = xle + c*pos/100
        yu_h = np.interp(hx, *zip(*sorted(zip(pts[:np.argmin(pts[:, 0]) + 1, 0], pts[:np.argmin(pts[:, 0]) + 1, 1]))))
        yl_h = np.interp(hx, *zip(*sorted(zip(pts[np.argmin(pts[:, 0]):, 0], pts[np.argmin(pts[:, 0]):, 1]))))
        hub = np.array([hx, (yu_h + yl_h)/2]); m.add_node("H", hub[0], hub[1], 0)
        da = 180/(spokes - 1)
        for j in range(spokes):
            a_ = math.radians(90 + j*da); d = np.array([math.cos(a_), math.sin(a_)])
            # nearest skin node along the ray
            v = pts - hub; proj = v @ d; perp = np.abs(v[:, 0]*d[1] - v[:, 1]*d[0])
            cand = np.where(proj > 0)[0]
            i = cand[np.argmin(perp[cand] + 0.01*proj[cand])]
            m.add_member(f"SP{j}", "H", f"K{i}", "lw", "web"); webs.append((f"SP{j}", float(np.linalg.norm(pts[i] - hub))))
        x0 = hx
    else:
        x0 = xle + 0.06*c
    # rib webs (the diagonal ribs cut by the section plane) every ribgrid/2 from the box to the spar
    iu = np.arange(0, np.argmin(pts[:, 0])); il = np.arange(np.argmin(pts[:, 0]), len(pts))
    for j, x in enumerate(np.arange(x0 + sc["ribgrid"]/2, xs - 2, sc["ribgrid"]/2)):
        a_ = iu[np.argmin(abs(pts[iu, 0] - x))]; b_ = il[np.argmin(abs(pts[il, 0] - x))]
        m.add_member(f"RW{j}", f"K{a_}", f"K{b_}", "lw", "web")
    for i in range(len(pts)):
        m.def_support(f"K{i}", False, False, True, True, True, False)
    if hub is not None:
        m.def_support("H", False, False, True, True, True, False)
    m.def_support("K0", True, True, True, True, True, True); m.def_support(f"K{len(pts) - 1}", True, True, True, True, True, True)
    ilo = int(np.argmin(pts[:, 0]))
    fa = math.radians(ang)
    m.add_node_load(f"K{ilo}", "FX", F*math.cos(fa), case="I"); m.add_node_load(f"K{ilo}", "FY", F*math.sin(fa), case="I")
    m.add_load_combo("I", {"I": 1.0})
    solve(m)
    nd = m.nodes[f"K{ilo}"]; dd = math.hypot(nd.DX["I"], nd.DY["I"])
    kk = F/max(dd, 1e-12)
    smax = 0.0
    for i in range(len(pts) - 1):
        mb = m.members[f"SK{i}"]
        for x in (0, mb.L()):
            smax = max(smax, abs(mb.axial(x, "I"))/(b*t_skin) + abs(mb.moment("Mz", x, "I"))*6/(b*t_skin**2))
    buck = 1e9
    for nm, L in webs:
        Pax = -m.members[nm].axial(0, "I")            # compression positive
        Pcr = math.pi**2*MAT["lwpla"]["E"]*(b*(2*lw)**3/12)/(0.5*L)**2
        if Pax > 1e-9:
            buck = min(buck, Pcr/Pax*F)
    F_fail = min(MAT["lwpla"]["st_in"]/smax*F, buck)
    mass = (seg[-1]*t_skin + sum(L for _, L in webs)*2*lw)*b*MAT_RHO(D)  # g per rib pitch
    return dict(k=kk, F_fail=F_fail, mode="skin bending" if F_fail < buck else "spoke buckling",
                U=F_fail**2/(2*kk), b=b, mass=mass, pts=pts, hub=hub, s=r["s"])


# ---------------------------------------------------------------- leading-edge crash (progressive crushing)
CRUSH_ETA = 0.5                                           # ASSUMED: mean crush stress of a stable (non-buckling) wall / compressive
                                                          # strength (foamed LW-PLA fragments rather than folds)


def le_crush(D, k, ribs_box=None, spokes=None, pos=None, t_skin=None, n_d=120, web_keep=None):
    """Head-on crash of the LE of section k against a flat obstacle, per rib pitch b of span, as progressive crushing:
    the crush front x = x_LE + d moves aft from the LE to the main spar's tube; the force is the sum over every wall the
    front cuts (skins, the nose-box spokes, the diagonal rib webs: behind the aft wall, and inside the box with ribs_box)
    of its cross-section in the front plane x its mean crush stress: CRUSH_ETA x the compressive strength, or less, the
    stress at which the wall buckles (it then folds at about that stress):
      skins      (their x part, cos of the wall's angle to the crush: the nose cap, across the crush, mostly flattens)
                 curved panel 0.3 E t / R (R from the local curvature), or a flat plate between the ribs (3.6 E (t/b)^2,
                 b = ribgrid/sqrt 2) where ribs back it, or a wide column between the LE and the aft wall in the box;
      spokes     the forward spoke a wide column over the length left ahead of the hub (both ends held: 0.5 L); the
                 ribs crossing it (ribs_box) hold it on diamonds of side ribgrid/sqrt 2 (plate, k = 4);
      rib webs   2 lines between the skins (plate, k = 4, width = the local depth), crossing the front at 45 deg;
                 web_keep(x): the mean fraction of their depth left at x by the lightening holes (tools/fem_holes.py).
    The aft wall (perpendicular to the crush) only passes the load on; its fold is left out (conservative).
    Returns the stroke d (mm), the force F(d) (N), the energy E(d) (mJ), the box depth, the depth to the spar, mass (g / pitch)."""
    sc = D.sc; r = D.st[k]; lw = sc["lw"]; E = MAT["lwpla"]["E"]; sc_ = MAT["lwpla"]["sc"]
    t_skin = t_skin or lw; b = sc["ribgrid"]/math.sqrt(2); g = sc["ribgrid"]; tw = 2*lw
    if ribs_box is None: ribs_box = bool(sc.get("ribs_nose", 0))          # as built (ribs_nose)
    box = bool(sc["nose_spokes"] if spokes is None else spokes) and (sc["nose_box"] or spokes is not None)
    spokes = sc["nose_spokes"] if spokes is None else spokes
    pos = sc["nose_pos"] if pos is None else pos
    foil = np.array(r["foil"]); ile = int(np.argmin(foil[:, 0])); xle = foil[ile, 0]; c = r["c"]
    up = foil[:ile + 1][::-1]; lo = foil[ile:]
    up = up[np.argsort(up[:, 0])]; lo = lo[np.argsort(lo[:, 0])]
    yu = lambda x: np.interp(x, up[:, 0], up[:, 1]); yl = lambda x: np.interp(x, lo[:, 0], lo[:, 1])
    x_end = r["main"][0] - sc["main_d"]/2 - sc["spar_clear"] - 2*lw
    hx = xle + c*pos/100 if box else xle
    sig0 = CRUSH_ETA*sc_
    def curv_R(f, x):
        h = min(1.0, 0.5*(x - xle))
        y0, y1, y2 = f(x - h), f(x), f(x + h)
        d1 = (y2 - y0)/(2*h); d2 = (y2 - 2*y1 + y0)/h**2
        return (1 + d1*d1)**1.5/max(abs(d2), 1e-6), d1
    def plate(t, w):                                       # simply supported long plate, k = 4
        return 4*math.pi**2*E/(12*(1 - 0.35**2))*(t/max(w, 1e-6))**2
    def column(t, L):                                      # wide column, both ends held
        return math.pi**2*E*t*t/(12*(0.5*max(L, 1e-6))**2)
    ds = np.linspace(0, max(1.0, x_end - xle), n_d)
    F = []
    for d in ds:
        x = xle + max(d, 0.05)
        in_box = box and x < hx
        ribs_here = not in_box or ribs_box
        A_sig = 0.0
        for f in (yu, yl):                                 # skins
            R, sl = curv_R(f, x)
            A = t_skin/math.sqrt(1 + sl*sl)                # wall force sigma t along the wall, its x part: sigma t cos(theta)
            cr = 0.3*E*t_skin/R                            # (ribs only add support: the largest of the three)
            if ribs_here:
                cr = max(cr, 3.6*E*(t_skin/b)**2)
            if in_box:
                cr = max(cr, column(t_skin, hx - xle))
            A_sig += A*min(sig0, cr)
        if in_box:                                         # inner spokes (the aft wall pair is perpendicular: left out)
            da = 180/(spokes - 1)
            for j in range(1, spokes - 1):
                a_ = math.radians(90 + j*da); ca = abs(math.cos(a_))
                if ca < 0.2:
                    continue
                hy = (yu(hx) + yl(hx))/2; L_full = (hx - x)/ca
                yy = hy + math.tan(a_)*(x - hx) if ca < 0.999 else hy        # the spoke's height at x
                if not (yl(x) < yy < yu(x)):
                    continue
                cr = column(tw, L_full)
                if ribs_box:
                    cr = max(cr, plate(tw, b))
                A_sig += tw*ca*min(sig0, cr)
        if ribs_here:                                      # diagonal rib webs: 2/g webs per mm of span, each at 45 deg:
            h = yu(x) - yl(x)                              # x part of sigma tw h per web (the side parts of the two families cancel)
            if h > sc["bridge_h"] + 2*tw:
                A_sig += 2/g*tw*h/math.sqrt(2)*min(sig0, plate(tw, h))*(web_keep(x) if web_keep else 1.0)
        F.append(A_sig*b)
    F = np.array(F); En = np.r_[0, np.cumsum((F[1:] + F[:-1])/2*np.diff(ds))]
    # mass per pitch: skins to the spar, the spokes, the ribs (in the box only with ribs_box)
    xs_ = np.linspace(xle, x_end, 80); hh = yu(xs_) - yl(xs_)
    skin = sum(np.sum(np.hypot(np.diff(xs_), np.diff(f(xs_)))) for f in (yu, yl))*t_skin
    spk = 0.0
    if box:                                                # the aft wall plus each inner spoke from the hub to the skin
        hy = (yu(hx) + yl(hx))/2; spk = yu(hx) - yl(hx)
        for j in range(1, spokes - 1):
            a_ = math.radians(90 + j*180/(spokes - 1)); u = np.array([math.cos(a_), math.sin(a_)])
            for L_ in np.arange(0.5, 3*c, 0.5):
                px, py = hx + L_*u[0], hy + L_*u[1]
                if px <= xle or not (yl(px) < py < yu(px)):
                    break
            spk += L_
        spk *= tw
    sel = (xs_ >= hx) | bool(ribs_box)
    ribs = 2*math.sqrt(2)/g*tw*np.trapezoid(np.where(sel, hh, 0), xs_)          # two families, sqrt2/g mm per mm^2 each
    mass = (skin + spk + ribs)*b*MAT_RHO(D)
    return dict(d=ds, F=F, E=En, box=hx - xle, depth=x_end - xle, mass=mass, s=r["s"], b=b,
                E_box=float(np.interp(hx - xle, ds, En)), E_all=float(En[-1]), F_mean=float(En[-1]/max(ds[-1], 1e-6)))


def crush_speed(Ej, me):
    """strike speed (m/s) whose kinetic energy (effective mass me, kg) the crush energy Ej (mJ) takes"""
    return math.sqrt(2*Ej/1000/me) if me > 0 else 0.0


def MAT_RHO(D):
    return D.sc["rho_wing"]/1000                          # g/mm3


def m_eff(m, I, r):
    """effective mass of a strike at distance r from the CG normal to the arm: 1/(1/m + r^2/I)"""
    return 1/(1/m + r*r/I) if I > 0 else m


# ---------------------------------------------------------------- nose (fuselage beam)
# nose / fuselage-joint study: zones as (from, to, value) in X relative to the nose tip ("n") or the joint ("j")
NOSE_VARIANTS = [
    {},
    dict(grid=("n", 0, 40, 15.0)),
    dict(faces=("n", 0, 40, 2.0)),
    dict(bridge=("j", -6, None)),
    dict(screws=6),
    dict(glued=True),
    dict(faces=("n", 0, 40, 2.0), glued=True),
]


def nose_sections(D, var):
    """fuselage nose sections from the tip to the joiner: faces (skin + cavity line, body_lw each, x a doubler
    factor) + the diagonal rib webs of the wall smeared in (area fraction 2 sqrt2 x 2 lines / grid, x cos^4 45 for
    stiffness along X); the hatch slot cuts the top wall open except over a bridge. Station X relative to the
    joint (body_split, j) in var."""
    sc = D.sc; lw = sc["body_lw"]
    ref = lambda z: sc["X_NOSE"] if z[0] == "n" else sc["body_split"]
    inz = lambda z, X: ref(z) + z[1] <= X and (z[2] is None or X <= ref(z) + z[2])
    rows = []
    for X, outer, cav, ho in D.body:
        O = Polygon([(p[0], p[1]) for p in outer]).buffer(0)
        if O.area < 1:
            continue
        g = sc["ribgrid"]; kf = 1.0
        if "grid" in var and inz(var["grid"], X):
            g = var["grid"][3]
        if "faces" in var and inz(var["faces"], X):
            kf = var["faces"][3]
        t = lw*kf
        if cav:
            C = Polygon([(p[0], p[1]) for p in cav]).buffer(0)
            faces = O.difference(O.buffer(-t)).union(C.buffer(t).difference(C))
            core = O.buffer(-t).difference(C.buffer(t))
            br = var.get("bridge")
            open_ = ho > 0 and not (br and inz(br, X))
            if open_:                                      # hatch slot: the top wall is open (the flush hatches carry nothing)
                top = max(p[1] for p in outer)
                cut = Polygon([(-ho, C.centroid.y), (ho, C.centroid.y), (ho, top + 5), (-ho, top + 5)])
                faces = faces.difference(cut); core = core.difference(cut)
        else:
            faces = O.difference(O.buffer(-t)); core = O.buffer(-t)
        fw = 2*math.sqrt(2)*2*lw/g                         # rib web area fraction of the wall core
        A = faces.area + 0.25*fw*core.area
        cy = faces.centroid.y
        Iz = polygon_I(faces, cy) + 0.25*fw*polygon_I(core, cy)
        zmax = max(abs(b - cy) for b in (faces.bounds[1], faces.bounds[3]))
        h = O.bounds[3] - O.bounds[1]
        per_cav = Polygon([(p[0], p[1]) for p in cav]).buffer(0).length if cav else 0.0
        rows.append(dict(X=X, A=A, Iz=Iz, cy=cy, zmax=zmax, R=max(2.0, math.sqrt(O.area/math.pi)), g=g, t=t, h=h, per_cav=per_cav,
                         mass=(faces.area + fw*core.area)*sc["rho_body"]/1000))     # g per mm of length
    return rows


def nose_fe(D, rows, var={}):
    """the nose as a beam clamped at the joiner (the wing), unit strikes at the tip; per case: stiffness, force at
    first failure (wall: tension across the layers in bending, buckling / crushing; the body_nose | body_tail joint:
    pull-out of the two screws on the tension side), where and how"""
    sc = D.sc; E = MAT["lwpla"]; j = sc["body_split"]
    m = FEModel3D()
    m.add_material("lw", E["E"], E["G"], 0.35, 1e-9)
    for i, r in enumerate(rows):
        m.add_node(f"B{i}", r["X"], r["cy"], 0)
    for i in range(len(rows) - 1):
        r, q = rows[i], rows[i + 1]
        m.add_section(f"b{i}", (r["A"] + q["A"])/2, (r["Iz"] + q["Iz"])/2, (r["Iz"] + q["Iz"])/2, (r["Iz"] + q["Iz"]))
        m.add_member(f"BM{i}", f"B{i}", f"B{i + 1}", "lw", f"b{i}")
    m.def_support(f"B{len(rows) - 1}", True, True, True, True, True, True)
    cases = (("head-on", 0.0), ("30 deg nose-down", 30.0))
    for nm, ang in cases:
        f = math.radians(ang)
        m.add_node_load("B0", "FX", math.cos(f), case=nm); m.add_node_load("B0", "FY", math.sin(f), case=nm)
        m.add_load_combo(nm, {nm: 1.0})
    solve(m)
    mid = sc["body_mid"] < 1e3                             # body_mid between the two: a joint at either end
    joints = [(int(np.argmin([abs(r["X"] - x) for r in rows[:-1]])), x, n) for x, n in
              ([(j, "body_mid | body_tail"), (sc["body_mid"], "body_nose | body_mid")] if mid else [(j, "body_nose | body_tail")])]
    out = []
    for nm, ang in cases:
        nd = m.nodes["B0"]; kk = 1/max(math.hypot(nd.DX[nm], nd.DY[nm]), 1e-12)
        worst, where, mode = 1e9, None, ""
        for i in range(len(rows) - 1):
            mb = m.members[f"BM{i}"]; r = rows[i]
            if r["X"] < sc["X_NOSE"] + 10:                 # the first 10 mm crush locally: the nose's crush zone
                continue
            Nn = mb.axial(0, nm); M = abs(mb.moment("Mz", 0, nm))
            comp = abs(min(0, Nn))/r["A"] + M*r["zmax"]/r["Iz"]
            ten = max(0, Nn)/r["A"] + M*r["zmax"]/r["Iz"] - abs(min(0, Nn))/r["A"]
            crit = min(E["sc"], max(3.6*E["E"]*(r["t"]/(r["g"]/math.sqrt(2)))**2, 0.3*E["E"]*r["t"]/r["R"]))
            # the nose prints nose up: axial (X) stresses act across the layers
            for val, c, md in ((comp, crit, "wall buckling / crushing"), (ten, E["st_z"], "wall: tension across the layers")):
                if val > 1e-12 and c/val < worst:
                    worst, where, mode = c/val, r["X"], md
        # the joints: 2 screws on the tension side over the lever of the section height; compression relieves them
        for ij, xj, jn in joints:
            mb = m.members[f"BM{ij}"]; r = rows[ij]
            T = abs(mb.moment("Mz", 0, nm))/(0.8*r["h"]) - abs(min(0, mb.axial(0, nm)))/2
            # capacity on the tension side: half the screws pulling out, or (glued ledge) the glue over half the ledge
            cap = (var.get("screws", 4)/2*SCREW_PULL if not var.get("glued")
                   else MAT["glue_lw"]["tau"]*sc["ledge_len"]*r["per_cav"]/2)
            if T > 1e-12 and cap/T < worst:
                worst, where, mode = cap/T, xj, jn + " joint: " + ("glue on the ledge" if var.get("glued") else "screw pull-out")
        out.append(dict(case=nm, k=kk, F_fail=worst, X=where, mode=mode, U=worst**2/(2*kk)))
    r5 = min(rows, key=lambda r: abs(r["X"] - (sc["X_NOSE"] + 5)))
    for q in out:
        q["F_tip"] = r5["A"]*E["sc"]
    return out


def var_label(var, j, sc):
    if not var:
        return "as designed"
    ref = lambda z: sc["X_NOSE"] if z[0] == "n" else sc["body_split"]
    parts = []
    if "grid" in var:
        z = var["grid"]; parts.append(f"rib grid {z[3]:g} mm (instead of {sc['ribgrid']:g}) over the front {z[2]:g} mm of the nose")
    if "faces" in var:
        z = var["faces"]; parts.append(f"2-line wall (skin + cavity line) over the front {z[2]:g} mm of the nose")
    if "bridge" in var:
        z = var["bridge"]; parts.append(f"top wall closed from X {ref(z) + z[1]:.0f} to the joiner (hatch split there)")
    if "screws" in var:
        parts.append(f"{var['screws']} screws in the fuselage joint (instead of 4)")
    if var.get("glued"):
        parts.append(f"fuselage joint glued over its {sc['ledge_len']:g} mm ledge")
    return "; ".join(parts)


SCREW_PULL = 40.0      # N, ASSUMED pull-out of an M2 self-tapping screw in LW-PLA (fuselage joint)


def nose_analysis(D, a):
    rows = nose_sections(D, {})
    study = []
    j = D.sc["body_split"]; m0 = None
    for var in NOSE_VARIANTS:
        rr = nose_sections(D, var); res = nose_fe(D, rr, var)
        mass = sum((rr[i]["mass"] + rr[i + 1]["mass"])/2*(rr[i + 1]["X"] - rr[i]["X"]) for i in range(len(rr) - 1))
        m0 = mass if m0 is None else m0
        study.append(dict(label=var_label(var, j, D.sc), res=res, dm=mass - m0, var=var))
    return rows, study[0]["res"], study


def polygon_I(geom, yc):
    """second moment of area about y = yc of a (multi)polygon"""
    def ring_I(c):
        x, y = np.asarray(c.xy); y = y - yc
        return np.sum((x[:-1]*y[1:] - x[1:]*y[:-1])*(y[:-1]**2 + y[:-1]*y[1:] + y[1:]**2))/12
    polys = getattr(geom, "geoms", [geom]); I = 0.0
    for p in polys:
        I += abs(ring_I(p.exterior)) - sum(abs(ring_I(h)) for h in p.interiors)
    return I


# ---------------------------------------------------------------- report
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design"); ap.add_argument("--out", default=None)
    ap.add_argument("--nlim", type=float, default=5.0, help="positive limit load factor (requirement)")
    ap.add_argument("--nneg", type=float, default=2.5, help="negative limit load factor (magnitude)")
    ap.add_argument("--sf", type=float, default=1.5, help="safety factor ultimate / limit")
    ap.add_argument("--vd", type=float, default=25.0, help="design dive speed (m/s)")
    ap.add_argument("--gust", type=float, default=5.0, help="design gust (m/s) for the gust lines")
    ap.add_argument("--clmin", type=float, default=-0.35, help="negative stall CL (ASSUMED)")
    ap.add_argument("--defl", type=float, default=8.0, help="max tip deflection at limit load (%% of the half span)")
    ap.add_argument("--vland", type=float, default=8.0, help="nose-in speed for the nose crush case (m/s)")
    ap.add_argument("--vcrash", type=float, default=10.0, help="flying speed of the LE obstacle strike (pole, branch) for the crush case (m/s)")
    ap.add_argument("--vtip", type=float, default=3.0, help="tip-first landing speed the wing must take elastically (m/s)")
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    import design_io; design_io.need_controls(a.design)  # noqa: E702
    name = os.path.splitext(os.path.basename(a.design))[0]
    a.out = a.out or os.path.join(ROOT, "output", name, "report")
    os.makedirs(a.out, exist_ok=True)
    D = Design(a.design, a)
    report(D, a)


def fmt(x, n=1):
    return f"{x:.{n}f}"


def report(D, a):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    sc = D.sc; env = envelope(D, a); out = a.out; name = D.name
    S_END = sc["S_END"]
    # the rods' bore from their weight per metre (tube if lighter than a solid rod of that diameter)
    def bore(d, gpm):
        A = gpm/(MAT["cfrp"]["rho"]*1000)                   # mm2 (g/m = A mm2 x rho g/cm3)
        return math.sqrt(max(0.0, d*d - 4*A/math.pi)) if A < 0.9*math.pi/4*d*d else 0.0
    def snap(d, di, cat):                                   # to a catalogue tube of that diameter if one is close
        c = [r[2] for r in cat if abs(r[1] - d) < 1e-6 and abs(r[2] - di) <= 0.4]
        return (d, c[0] if c else round(di, 1))
    cur_main = snap(sc["main_d"], bore(sc["main_d"], sc["main_gpm"]), RODS_MAIN)
    cur_rear = snap(sc["rear_d"], bore(sc["rear_d"], sc["rear_gpm"]), RODS_REAR)
    cases = cases_for(D, a, env)
    tipN = f"S{len(D.s) - 1}"
    tipx = {"T_up": [(tipN, "FY", 1.0)], "T_aft": [(tipN, "FZ", -1.0)]}
    # ---- current design, both stiffness models
    mA, rA = wing_model(D, cur_main, cur_rear, sc["main_end"], sc["rear_end"], 1.0, cases + [("N1", 1.0, 10.0)], extra=tipx)
    mB, rB = wing_model(D, cur_main, cur_rear, sc["main_end"], sc["rear_end"], 0.1, cases + [("N1", 1.0, 10.0)])
    RA = {c: wing_results(D, mA, rA, c) for c, _, _ in cases + [("N1", 0, 0)]}
    RB = {c: wing_results(D, mB, rB, c, 0.1) for c, _, _ in cases + [("N1", 0, 0)]}
    R1A, R1B = RA["N1"], RB["N1"]
    # ---- spar joiner and centre fuselage (the wing's root reactions, model B)
    import joiner_fem
    cn = [c for c, _, _ in cases] + ["N1"]
    JG, JR = joiner_fem.analyse(D, mB, rB, cn, [cur_main, cur_rear], MAT, JOINER_EXPORT, wall=True)
    _, JR2 = joiner_fem.analyse(D, mB, rB, cn, [cur_main, cur_rear], MAT, JOINER_EXPORT, wall=False)
    JCOMP = [("sleeve", "joiner sleeve bending (PLA)"), ("rib", "joiner ribs / plate (PLA)"), ("bear", "rod bearing in the joiner sleeve"),
             ("wall", "rod bearing in the fuselage side wall"), ("glue", "joiner sleeve ends glued to the cavity (mean)"),
             ("butt", "joiner halves' butt on the centre line"), ("base", "joiner_base (PLA, the tension tie across the centre)"),
             ("feet", "joiner halves glued onto joiner_base (mean)")] + ([] if JG.hang else [("floor", "joiner_base glued to the cavity floor (mean)")]) + [
             ("fus", "fuselage centre box (walls)")]
    uc = [c for c, _, _ in cases]
    jw = lambda RR, key: max(((RR[c][key], c) for c in uc), key=lambda x: x[0])
    jt = max(jw(JR, k)[0] for k, _ in JCOMP)
    j1 = JR["N1"]; jrot = abs(j1["root_rot"]); jdy = math.radians(jrot)*S_END
    comp = []                                              # [component, case, stress / strength at ultimate, note]
    wrinkle = []
    bk = np.array([skin_buckle(D, k) for k in range(len(D.s) - 1)])
    for c, n, V in cases:
        for t, lbl in (("M", "main rod"), ("R", "rear rod")):
            comp.append((lbl, c, rod_ratio(RB[c], t, n), "model B (rods carry the bending)"))
        st = RA[c]["sig_shell"]; kmax = int(np.argmax(st))
        comp.append(("shell, tension across the layers", c, float(st.max()/MAT["lwpla"]["st_z"]), f"model A, s {D.s[kmax]:.0f}"))
        comp.append(("shell outboard of the rods", c, shell_alone_ratio(D, RA[c], min(sc["main_end"], sc["rear_end"])), "model A, alone"))
        comp.append(("shell shear (torsion)", c, float(RA[c]["tau_shell"].max()/MAT["lwpla"]["tau"]), "Bredt"))
        comp.append(("root face glue joint (shell to fuselage)", c, float(st[0]/MAT["glue_lw"]["st"]), "tension in the glue, model A"))
        k1 = min(int(np.argmin(abs(D.s - sc["s1"]))), len(D.s) - 2)
        if sc["s1"] > 0: comp.append(("sleeve joint glue (s1)", c, st[k1]*sc["lw"]/sc["joint_len"]/MAT["glue_lw"]["tau"], "lap shear over joint_len"))
        for key, lbl in JCOMP:
            at = {"sleeve": JR[c]["sleeve_at"] and f"{JR[c]['sleeve_at'][0]}, Y {JR[c]['sleeve_at'][1]:.0f}",
                  "bear": JR[c]["bear_at"] and f"{JR[c]['bear_at'][0]}, Y {JR[c]['bear_at'][1]:.0f}", "glue": JR[c]["glue_at"]}.get(key)
            comp.append((lbl, c, float(JR[c][key]), "joiner model" + (f", {at}" if at else "")))
        wrinkle.append((c, n, float((st/bk).max())))
    def gov(sign):
        return max((x for x in comp if (x[1][0] == "P") == (sign > 0)), key=lambda x: x[2])
    nfp, nfn = a.nlim*a.sf/gov(1)[2], a.nneg*a.sf/gov(-1)[2]
    # skin wrinkling onset (linear in n at the case's load shape)
    wr_p = min(abs(n)/r for c, n, r in wrinkle if c[0] == "P"); wr_n = min(abs(n)/r for c, n, r in wrinkle if c[0] == "N")

    # ---- layout study
    print("spar layout study ...", flush=True)
    rows = layout_study(D, a, env)
    okr = sorted([r for r in rows if r["ok"]], key=lambda r: r["mass"])
    best = okr[0] if okr else None

    # ---- elevon, LE, tips, nose
    print("elevon, impacts ...", flush=True)
    EL = elevon_analysis(D, a, env)
    s_add = max(EL, key=lambda e: e["sag"])["s_sag"]
    EL2 = elevon_analysis(D, a, env, add_hinge=min(s_add, sc["EL_S1"] - 12)) if max(e["sag"] for e in EL) > sc["hinge_gap"] else None
    FP = elevon_analysis(D, a, env, surf="fp") if sc.get("flaperon") else None
    m_all = sc["AUW"]/1000; Ixx, Iyy, Izz = D.I
    ks = [int(np.argmin(abs(D.s - f*sc["S"]))) for f in (0.15, 0.5, 0.85)]
    LE = [dict(le_section(D, k, ang=ang), ang=ang) for k in ks for ang in (0.0, 45.0)]
    kmid = ks[1]
    STUDY = []
    for sp, pos, tl in [(0, 12, 1), (3, 8, 1), (3, 12, 1), (3, 18, 1), (5, 12, 1), (5, 18, 1), (7, 18, 1), (3, 12, 2), (5, 18, 2)]:
        q = le_section(D, kmid, spokes=sp, pos=pos, t_skin=sc["lw"]*tl)
        q45 = le_section(D, kmid, spokes=sp, pos=pos, t_skin=sc["lw"]*tl, ang=45.0)
        STUDY.append(dict(sp=sp, pos=pos, tl=tl, F0=q["F_fail"], F45=q45["F_fail"], k=q["k"], U=q["U"], mass=q["mass"], mode=q["mode"]))
    # crash: progressive crushing of the LE against an obstacle one rib pitch wide, at the flying speed a.vcrash
    def crush_case(k, **kw):
        q = le_crush(D, k, **kw)
        q["me"] = m_eff(m_all, Izz, (sc["bw"] + q["s"])/1000); q["Es"] = 0.5*q["me"]*a.vcrash**2*1000
        q["v_box"] = crush_speed(q["E_box"], q["me"]); q["v_spar"] = crush_speed(q["E_all"], q["me"])
        q["d_need"] = float(np.interp(q["Es"], q["E"], q["d"])) if q["Es"] <= q["E_all"] else None
        q["F_peak"] = float(q["F"].max())
        return q
    CRASH = [crush_case(k) for k in ks]
    CSTUDY = []
    nsp = sc["nose_spokes"] if sc["nose_box"] and sc["nose_spokes"] else 3
    for lbl, kw in [("as built", {}), ("no nose box", dict(spokes=0)), ("ribs stop at the aft wall" if sc.get("ribs_nose") else "ribs through the box", dict(spokes=nsp, ribs_box=not sc.get("ribs_nose"))),
                    ("5 spokes", dict(spokes=5, ribs_box=False)), ("box to 18 % chord", dict(spokes=nsp, pos=18)), ("2-line skin", dict(t_skin=2*sc["lw"])),
                    ("2-line skin, ribs stop at the aft wall" if sc.get("ribs_nose") else "ribs through the box + 2-line skin",
                     dict(spokes=nsp, ribs_box=not sc.get("ribs_nose"), t_skin=2*sc["lw"]))]:
        CSTUDY.append(dict(crush_case(kmid, **kw), lbl=lbl))
    TIP = [dict(tip_strike(D, wing_results(D, mA, rA, "T_up"), "up"), case="upward (lands on a tip)"),
           dict(tip_strike(D, wing_results(D, mA, rA, "T_aft"), "aft"), case="aft (tip catches the ground)")]
    if sc["winglet"]:
        c_, tt = sc["WL_C"], sc["WL_T"]
        x = np.linspace(0, 1, 60); yt = 5*tt*(0.2969*np.sqrt(x) - 0.126*x - 0.3516*x**2 + 0.2843*x**3 - 0.1036*x**4)*c_
        ws = thin_wall(np.r_[np.c_[x*c_, yt], np.c_[x[::-1]*c_, -yt[::-1]]], sc["lw"]); h = sc["WL_HV"]
        F = MAT["lwpla"]["st_z"]*ws["Iz"]/(ws["cy"]*h); kk = 3*MAT["lwpla"]["E"]*ws["Iz"]/h**3
        me = m_eff(m_all, Izz, (sc["bw"] + S_END)/1000); U = F*F/(2*kk)
        TIP.append(dict(case="winglet, lateral", k=kk, F_fail=F, U=U, me=me, vcrit=math.sqrt(2*U/1000/me)))
    NR, NOSE, NSTUDY = nose_analysis(D, a)
    for q in NOSE:
        me = m_all if q["case"] == "head-on" else m_eff(m_all, Iyy, abs(sc["CG"] - sc["X_NOSE"])/1000)
        q["me"] = me; q["vcrit"] = math.sqrt(2*q["U"]/1000/me)
        q["vcap"] = {d: math.sqrt(2*(q["U"] + q["F_fail"]*d)/1000/me) for d in (20, 30)}   # crush cap at F_fail
        q["crush"] = max(0.0, (0.5*me*a.vland**2*1000 - q["U"])/max(q["F_fail"], 1e-9))

    # ---------------------------------------------------------------- plots
    fig, ax = plt.subplots(2, 2, figsize=(11, 7.5))
    cA, cB = RA["P_A"], RB["P_A"]
    ax[0, 0].plot(cA["s"], cA["Mz"]/1000, label="shell, model A"); ax[0, 0].plot(cB["s"], cB["Mz"]/1000, label="shell, model B")
    for t, lbl in (("M", "main rod"), ("R", "rear rod")):
        for R_, mdl, ls in ((cA, "A", ":"), (cB, "B", "--")):
            if f"sig_{t}" in R_:
                ax[0, 0].plot(R_[f"sig_{t}"][0][::2], (R_[f"sig_{t}"][2][::2] + R_[f"sig_{t}"][2][1::2])/2000, ls, label=f"{lbl}, model {mdl}")
        if f"sig_{t}" in cB:
            ax[0, 1].plot(cB[f"sig_{t}"][0][::2], np.maximum(cB[f"sig_{t}"][1][::2], cB[f"sig_{t}"][1][1::2]), label=f"{lbl} (B)")
    ax[0, 0].set(xlabel="s (mm)", ylabel="bending moment (N m)", title=f"Bending at the ultimate +{a.nlim*a.sf:g} g, V_A"); ax[0, 0].legend(fontsize=7)
    ax[0, 1].set(xlabel="s (mm)", ylabel="MPa", title=f"Rod stress (ultimate, V_A); strength {MAT['cfrp']['sc']:g} MPa"); ax[0, 1].legend(fontsize=7)
    ax[1, 0].plot(cA["s"], cA["sig_shell"], label="shell peak stress (A)")
    ax[1, 0].plot(D.s[:-1], bk, ":", label="skin buckling stress")
    ax[1, 0].axhline(MAT["lwpla"]["st_z"], color="k", lw=0.8, ls="--", label="strength across the layers")
    ax[1, 0].set(xlabel="s (mm)", ylabel="MPa", title="Shell (ultimate, V_A, model A)"); ax[1, 0].legend(fontsize=7)
    ax[1, 1].plot(D.s, R1A["dy"], label="deflection n = 1 (A)"); ax[1, 1].plot(D.s, R1B["dy"], label="deflection n = 1 (B)")
    a2 = ax[1, 1].twinx(); a2.plot(D.s, R1A["rx"], "r--"); a2.set_ylabel("elastic twist (deg, red, + nose down)")
    ax[1, 1].set(xlabel="s (mm)", ylabel="mm", title="Deflection and twist at n = 1, 10 m/s"); ax[1, 1].legend(fontsize=7, loc="lower left")
    fig.suptitle(f"{name}: wing", x=0.01, ha="left", fontweight="bold")
    fig.tight_layout(); fig.savefig(os.path.join(out, "fem_wing.png"), dpi=120); plt.close(fig)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    P = JR["P_A"]["prof"]
    ax[0].plot(P["Y"], np.abs(P["fus"])/1000, label="fuselage box")
    for i, nm in ((0, "main"), (1, "rear")):
        ax[0].plot(P["Y"], np.abs(P["sl"][i])/1000, label=f"{nm} sleeve"); ax[0].plot(P["Y"], np.abs(P["rod"][i])/1000, "--", label=f"{nm} rod")
        ax[1].plot(P["Y"], P["bear"][i], "o-", ms=2, label=f"{nm} rod bearing in the sleeve")
        ax[1].plot(P["Y"], P["glue"][i], "s", ms=4, label=f"{nm} sleeve glue (local)")
    ax[0].axvline(JG.bw, color="k", lw=0.6); ax[0].axvline(JG.a, color="gray", lw=0.6, ls=":")
    ax[0].set(xlabel="Y from the centre line (mm; root face solid, sleeve end dotted)", ylabel="N m",
              title=f"Vertical bending across the centre (ultimate +{a.nlim*a.sf:g} g, V_A)"); ax[0].legend(fontsize=7)
    ax[1].axhline(MAT["glue_lw"]["tau"], color="k", lw=0.6, ls=":")
    ax[1].set(xlabel="Y (mm)", ylabel="MPa", title="Bearing pressure and glue stress (glue strength dotted)"); ax[1].legend(fontsize=7)
    fig.suptitle(f"{name}: spar joiner and centre fuselage", x=0.01, ha="left", fontweight="bold")
    fig.tight_layout(); fig.savefig(os.path.join(out, "fem_joiner.png"), dpi=120); plt.close(fig)
    fig, ax = plt.subplots(figsize=(8, 5))
    V = np.linspace(0, a.vd, 200); S_ = sc["AREA"]/1e6
    npos = 0.5*RHO*V**2*S_*D.clmax/D.W; nneg = 0.5*RHO*V**2*S_*a.clmin/D.W
    ax.plot(V, np.minimum(npos, nfp/a.sf), label="positive limit: stall / structure")
    ax.plot(V, np.maximum(nneg, -nfn/a.sf), label="negative limit: stall / structure")
    ax.axhline(a.nlim, ls=":", color="k", lw=0.8); ax.axhline(-a.nneg, ls=":", color="k", lw=0.8, label="requirement")
    ax.axhline(wr_p, ls="-.", color="tab:orange", lw=0.8, label="skin starts to wrinkle"); ax.axhline(-wr_n, ls="-.", color="tab:orange", lw=0.8)
    mu = 2*(D.W/S_)/(RHO*sc["MAC"]/1000*4.6*G0); Kg = 0.88*mu/(5.3 + mu)
    dn = RHO*V*4.6*a.gust*Kg/(2*D.W/S_)
    ax.plot(V, 1 + dn, "g--", lw=0.9, label=f"gust {a.gust:g} m/s"); ax.plot(V, 1 - dn, "g--", lw=0.9)
    ax.set(xlabel="V (m/s)", ylabel="n", title=f"{name}: V-n (structure + {nfp/a.sf:.1f} / − {nfn/a.sf:.1f} g limit)")
    ax.legend(fontsize=8); fig.tight_layout(); fig.savefig(os.path.join(out, "fem_vn.png"), dpi=120); plt.close(fig)
    gust_n = 1 + RHO*env["vd"]*4.6*a.gust*Kg/(2*D.W/S_); gust_m = 2 - gust_n
    v_gust_neg = (1 + nfn/a.sf)/(RHO*4.6*a.gust*Kg/(2*D.W/S_))        # speed where a down-gust reaches the negative limit
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    for e in EL + ([dict(EL2[0], case=EL2[0]["case"] + ", + hinge")] if EL2 else []):
        ax[0].plot(e["nodes"], e["dy"], label=e["case"]); ax[1].plot(e["nodes"], e["rx"], label=e["case"])
    for h in EL[0]["hs"]:
        ax[0].axvline(h, color="gray", lw=0.5)
    ax[0].axhline(sc["hinge_gap"], ls=":", color="k", lw=0.8)
    ax[0].set(xlabel="s (mm)", ylabel="mm", title="Elevon sag on the hinges (gap dotted)"); ax[0].legend(fontsize=7)
    ax[1].set(xlabel="s (mm)", ylabel="deg", title="Elevon rotation under the hinge moment"); ax[1].legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(out, "fem_elevon.png"), dpi=120); plt.close(fig)
    fig, ax = plt.subplots(figsize=(7, 3.2))
    q = le_section(D, kmid)
    ax.plot(q["pts"][:, 0], q["pts"][:, 1], "k-")
    if q["hub"] is not None:
        ax.plot(*q["hub"], "ro")
    ax.set_aspect("equal"); ax.set(title=f"LE model at s {D.s[kmid]:.0f}: skin, nose-box hub (red), clamped at the main rod", xlabel="x (mm)")
    fig.tight_layout(); fig.savefig(os.path.join(out, "fem_le.png"), dpi=120); plt.close(fig)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    for q in CSTUDY:
        ax[0].plot(q["d"], q["F"], lw=1.6 if q["lbl"] == "as built" else 0.9, label=q["lbl"])
    ax[0].axvline(CSTUDY[0]["box"], color="k", ls=":", lw=0.8)
    ax[0].set(xlabel="crush stroke from the LE (mm)", ylabel=f"N per rib pitch ({CSTUDY[0]['b']:.0f} mm)",
              title=f"Crush force at s {D.s[kmid]:.0f} (aft wall of the box dotted)"); ax[0].legend(fontsize=7)
    for q in CRASH:
        l_, = ax[1].plot(q["d"], q["E"]/1000, label=f"s {q['s']:.0f}: m_eff {q['me']*1000:.0f} g")
        ax[1].axhline(q["Es"]/1000, color=l_.get_color(), ls="--", lw=0.8)
    ax[1].set(xlabel="crush stroke from the LE (mm)", ylabel="J", title=f"Crush energy to the main spar; strike at {a.vcrash:g} m/s dashed")
    ax[1].legend(fontsize=7); fig.tight_layout(); fig.savefig(os.path.join(out, "fem_le_crush.png"), dpi=120); plt.close(fig)
    if rows:
        fig, ax = plt.subplots(figsize=(8, 4.5))
        for r in rows:
            ax.plot(r["mass"], r["vtip"], "o", ms=3, color="tab:green" if r["ok"] else "tab:red", alpha=0.6)
        if best:
            ax.plot(best["mass"], best["vtip"], "k*", ms=12, label="recommended")
        ax.axhline(a.vtip, color="k", lw=0.8, ls=":")
        ax.set(xlabel="rod mass, both wings (g)", ylabel="tip-strike speed carried (m/s)", title="Spar layout candidates (green: pass every check)")
        ax.legend(fontsize=8); fig.tight_layout(); fig.savefig(os.path.join(out, "fem_layout.png"), dpi=120); plt.close(fig)

    # ---------------------------------------------------------------- markdown
    rate = lambda r: "✓" if r <= 0.67 else "ok" if r <= 1 else "✗"
    le_mid = [x for x in LE if abs(x["s"] - D.s[kmid]) < 1e-6]
    worst_web = max(max(e["sig_web"]) for e in EL); worst_sag = max(e["sag"] for e in EL); worst_tw = max(e["twist"] for e in EL)
    L = [f"# {name}: structural analysis (FEM)", "",
         f"Generated by `tools/fem_wing.py` (PyNite frame FEM) from `designs/{name}.scad`. Back to the [design report](README.md).", "",
         "## Summary", "", "| item | result | judgement |", "|---|---|---|",
         f"| structural limit load factor, positive | **+{nfp/a.sf:.1f} g** (ultimate {nfp:.1f}), governed by {gov(1)[0]} | "
         f"{'meets' if nfp/a.sf >= a.nlim else '**below**'} the +{a.nlim:g} g requirement |",
         f"| structural limit load factor, negative | **−{nfn/a.sf:.1f} g** (ultimate {nfn:.1f}), governed by {gov(-1)[0]} | "
         f"{'meets' if nfn/a.sf >= a.nneg else '**below**'} the −{a.nneg:g} g requirement |",
         f"| skin starts to wrinkle (1-line skin between the ribs) | at +{wr_p:.1f} / −{wr_n:.1f} g | "
         f"{'not before the limit loads' if wr_p >= a.nlim and wr_n >= a.nneg else '**within the flight envelope**: the rods take over, but the skin wrinkles visibly'} |",
         f"| manoeuvre speed V_A (full pull to stall at +{a.nlim:g} g) | {env['va']:.1f} m/s (stall {env['vs1']:.1f} m/s, CL max {D.clmax:.2f}) | "
         f"the structure allows a full pull up to {env['vs1']*math.sqrt(nfp/a.sf):.0f} m/s |",
         f"| gust {a.gust:g} m/s at V_D {a.vd:g} m/s | n = {gust_n:.1f} / {gust_m:.1f} | "
         + ("within the structural limits" if gust_n <= nfp/a.sf and -gust_m <= nfn/a.sf else
            f"**a down-gust exceeds the negative limit above {v_gust_neg:.0f} m/s**") + " |",
         f"| tip deflection at n = 1 / at +{a.nlim:g} g | {abs(R1A['dy'][-1]):.1f} (A) … {abs(R1B['dy'][-1]):.1f} mm (B) / "
         f"{abs(R1B['dy'][-1])*a.nlim:.0f} mm (B) | {abs(R1B['dy'][-1])*a.nlim/S_END*100:.1f} % of the half span |",
         f"| elastic twist at the tip, n = 1 | {R1A['rx'][-1]:+.2f}° (A, + = more washout) | {'negligible' if abs(R1A['rx'][-1]) < 0.3 else 'noticeable'} |",
         f"| spar rods | main {cur_main[0]:g}{'x' + format(cur_main[1], 'g') if cur_main[1] else ' rod'} to s {sc['main_end']:.0f}, rear {cur_rear[0]:g} to s {sc['rear_end']:.0f}: "
         f"stress ≤ {max(x[2] for x in comp if 'rod' in x[0] and 'joiner' not in x[0])*100:.0f} % of strength at ultimate | "
         + (f"lightest passing: main {best['main']} to s {best['me']:.0f}, rear {best['rear']} to s {best['re']:.0f} ({best['mass']:.1f} g)" if best else "no candidate passes") + " |",
         f"| hinges, worst case | flex web {worst_web:.1f} MPa, sag {worst_sag:.2f} mm (gap {sc['hinge_gap']:g}), elevon twist {worst_tw:.1f}°, drive {max(e['T'] for e in EL)/1000:.3f} N m | "
         f"{'web ok' if worst_web <= MAT['tpu']['s_allow'] else 'web overstressed'}; {'sag within the gap' if worst_sag <= sc['hinge_gap'] else 'the nose rests on the face'} |",
         f"| leading edge, mid span | dents at {le_mid[0]['F_fail']:.0f} N head-on / {le_mid[1]['F_fail']:.0f} N from 45° below (per {le_mid[0]['b']:.0f} mm of span) | "
         f"{'fragile' if le_mid[1]['F_fail'] < 10 else 'adequate'} for handling and grass landings |",
         f"| wing tip strike | up to {TIP[0]['vcrit']:.1f} m/s (up), {TIP[1]['vcrit']:.1f} m/s (aft) elastically"
         + (f"; winglet {TIP[2]['vcrit']:.1f} m/s" if sc['winglet'] else "") + " | |",
         f"| spar joiner and centre fuselage (ultimate) | worst {max(JCOMP, key=lambda k: jw(JR, k[0])[0])[1]}: {jt:.2f} of strength | "
         f"{'ok' if jt <= 1 else '**fails below the ultimate load**'}; root rotation {jrot:.2f}° at n = 1 (+{jdy:.1f} mm at the tip) |",
         f"| nose, head-on | the wall behind the tip fails at {NOSE[0]['F_fail']:.0f} N: elastic up to {NOSE[0]['vcrit']:.1f} m/s, "
         f"{NOSE[0]['vcap'][30]:.1f} m/s with a 30 mm crush cap | a {a.vland:g} m/s nose-in breaks it without a cap |",
         f"| nose-down knock (30°) | {NOSE[1]['F_fail']:.0f} N: {NOSE[1]['mode']} | "
         f"{'weak: glue the fuselage joint' if 'joint' in NOSE[1]['mode'] else 'ok'} |", ""]
    L += ["## Method and assumptions", "",
          "* **Wing**: half span clamped at the fuselage side face; its root reactions then load the joiner and the centre fuselage (their own model, "
          "[below](#spar-joiner-and-centre-fuselage)). "
          "The vase shell is a beam on a straight swept axis with the thin-walled closed section of the real section contour (1 line, `line_width`); "
          "the rods are beams on their real axes, tied to the shell at every station. **Model A**: the shell fully effective. **Model B**: the shell's "
          "stiffness at 10 % — the 1-line skin between the ribs buckles at a few MPa in compression and sheds its load into the rods; B is the "
          "rods-carry-everything bound. Rods are sized on B, the shell is checked on A.",
          "* **Loads**: the lifting line's twist and angle-of-attack loadings at the CL of each case (no elevon trim), section pitching moments, inertia "
          "relief of the wing structure, elevons, rods and winglets (the wing's own weight relieves a large part of its lift: it is half the aircraft). "
          f"Ultimate = limit × {a.sf:g}. Cases: positive / negative at the stall corner (P_A, N_A) and at the dive speed V_D = {a.vd:g} m/s (P_D, N_D).",
          "* **Anisotropy**: the wing sections print standing on their root face, so spanwise skin stresses act **across the layers**; the section plane "
          "(LE impact) is the layer plane; the fuselage nose prints nose up (axial stresses across the layers).",
          "* **Impacts**: quasi-static FE stiffness k and force at first failure F; elastic energy U = F²/2k; the strike speed taken elastically "
          "v = √(2U/m_eff) with the effective mass of the strike point (whole aircraft head-on, 1/(1/m + r²/I) off the CG; inertias Ixx "
          f"{Ixx*1e3:.1f}, Iyy {Iyy*1e3:.1f}, Izz {Izz*1e3:.1f} g m² from the VLM's mass model).",
          "* **Elevon**: a beam (its shell section) on the TPU hinges (the flex web as a fixed-guided beam: a spring) with the drive as a torsion "
          "spring; thin-airfoil (Glauert) flap loading × 0.65 (viscous) plus the section's angle-of-attack loading.",
          "* **Not modelled**: the root's flexibility in the wing model (it is in the joiner model and its effect is given there), stress concentrations at rod ends and hinge slots, fatigue, heat (PLA softens above "
          "~50 °C, e.g. in a car), print defects, flutter, dynamic amplification in impacts; skin buckling is an onset criterion, not a "
          "post-buckling analysis.", "",
          "| material (ASSUMED) | E (MPa) | strength (MPa) |", "|---|---:|---|"]
    for v in MAT.values():
        L.append(f"| {v['name']} | {v.get('E', '–')} | " + ", ".join(f"{kk} {vv:g}" for kk, vv in v.items() if kk in ("st", "sc", "st_in", "st_z", "tau", "s_allow", "F")) + " |")
    L += ["", "*st_in: along the extrusion (in the layer), st_z: across the layers, sc: compression, tau: shear, s_allow: allowable repeated bending stress, F: force (N).*", ""]
    L += ["## Load factors and V-n diagram", "", "![V-n](fem_vn.png)", "",
          f"Requirement (input): +{a.nlim:g} / −{a.nneg:g} g limit, safety factor {a.sf:g}. Stall {env['vs1']:.1f} m/s at CL max {D.clmax:.2f}"
          f"{' (VLM, trimmed)' if os.path.exists(os.path.join(out, 'vlm.txt')) else ''}; negative stall CL {a.clmin:g} (assumed). Gusts: K_g {Kg:.2f}; "
          f"the light wing loading makes them large ({a.gust:g} m/s at {a.vd:g} m/s: n {gust_n:.1f}).", "",
          "| component (ultimate) | case | stress / strength | rating | note |", "|---|---|---:|:---:|---|"]
    for x in sorted(comp, key=lambda x: -x[2])[:16]:
        L.append(f"| {x[0]} | {x[1]} | {x[2]:.2f} | {rate(x[2])} | {x[3]} |")
    L += ["", "*ratio > 1: fails below the ultimate load; ✓ ≤ 0.67, ok ≤ 1. The structural limit load factor is the requirement × safety factor / the "
          "worst ratio of each sign.*", ""]
    tot = lambda R_: R_["Mz"][0] + sum(R_[f"sig_{t}"][2][0] for t in ("M", "R") if f"sig_{t}" in R_)
    L += ["## Wing: spars and shell", "", "![wing](fem_wing.png)", "",
          f"* Root bending moment at the ultimate +{a.nlim*a.sf:g} g (V_A): {tot(RB['P_A'])/1000:.2f} N m. Model B: the rods take "
          f"{100*(1 - RB['P_A']['Mz'][0]/tot(RB['P_A'])):.0f} % (main rod peak {RB['P_A']['sig_M'][1].max():.0f} MPa"
          + (f", rear {RB['P_A']['sig_R'][1].max():.0f} MPa" if 'sig_R' in RB['P_A'] else "") + f" of {MAT['cfrp']['sc']:g}); "
          f"model A: the shell takes {100*RA['P_A']['Mz'][0]/tot(RA['P_A']):.0f} %, with a peak of {RA['P_A']['sig_shell'].max():.1f} MPa.",
          f"* The skin buckles at {bk.min():.1f}–{bk.max():.1f} MPa (1 line between ribs {sc['ribgrid']/math.sqrt(2):.0f} mm apart, curvature helps near the LE): "
          f"it starts to wrinkle at +{wr_p:.1f} / −{wr_n:.1f} g, then the rods carry the bending.",
          f"* Rod ends: the last tie hands {RB['P_A']['end_M']:.2f} N (main) / {RB['P_A'].get('end_R', 0):.2f} N (rear) into the shell at the ultimate load.",
          f"* Elastic twist at n = 1: {R1A['rx'][-1]:+.2f}° at the tip (model A; root GJ {D.secs[0]['J']*MAT['lwpla']['G']/1e6:.1f} N m²); in model B "
          f"{R1B['rx'][-1]:+.2f}°.", ""]
    L += ["## Spar joiner and centre fuselage", "", "![joiner](fem_joiner.png)", "",
          "The wing model above is clamped at the root face. Here its root reactions (model B: the rods take the root moment; both wings) "
          "load what really holds the root: each rod runs from the root face through the fuselage side wall (bearing in the spar channel) "
          "into its joiner half's V sleeve to the centre line, where the left and right rods butt. The joiner is three PLA parts built in "
          "the cavity through the hatch (printed: "
          f"{joiner_fem.PRINT_K:g} × the solid's stiffness and strength): the left and right halves, each its main and rear sleeve on their "
          "swept axes (every station with its real section: hulled up to the flat top, trimmed by the cavity, over the base reaching down to "
          "it, the bore taken out) tied by its ribs under the top plate; and `joiner_base`, "
          + ("a plate on the cavity floor (glued to it) " if not JG.hang else "a plate hanging under the sleeves (drop bay: the slot lies under the joiner) ")
          + "under both halves, their feet glued onto it and held by M2 screws. The halves butt on the centre line (glued; modelled to pass "
          "forces only, so the bending across the centre is a couple: the butt in compression, the base in tension in positive loads). The "
          "rods sit in the sleeves and the side wall on elastic bearings. The fuselage between the root faces is a box beam (its "
          "longitudinal section over the root chord, skin + cavity line; open where the hatch is), carrying the shell's root load (the glued "
          "root face) and holding the joiner where its sleeve ends fill the cavity" + (" and under the base" if not JG.hang else "")
          + " (glued, elastic ties). The fuselage's own load balances the vertical resultant.", "",
          f"| component (ultimate) | as built: worst ratio (case) | side-wall bore relieved (rod bears in the joiner only) |", "|---|---:|---:|"]
    for key, lbl in JCOMP:
        r1, c1 = jw(JR, key); r2, c2 = jw(JR2, key)
        L.append(f"| {lbl} | {r1:.2f} ({c1}) {rate(r1)} | " + (f"{r2:.2f} ({c2}) {rate(r2)}" if key != "wall" else "–") + " |")
    gA = JR["P_A"].get("glue_area", 0); gpk = max(JR[c].get("glue_peak", 0) for c in uc)
    L += ["", f"* Across the centre line the joiner's sleeves carry {100*JR['P_A']['share']:.0f} % of the vertical bending (the fuselage box the "
          f"rest; {100*JR2['P_A']['share']:.0f} % with the side-wall bore relieved). Peak sleeve stress at {JR['P_A']['sleeve_at'][0]}, Y "
          f"{JR['P_A']['sleeve_at'][1]:.0f} mm.",
          f"* The rods bear on the side wall at up to {max(JR[c].get('wall_p', 0) for c in uc):.1f} MPa (LW-PLA, {MAT['lwpla']['sc']:g} MPa); "
          f"that force goes into the fuselage and back into the joiner through the glue at its sleeve ends"
          + (" and under the base." if not JG.hang else "."),
          f"* Halves on the base: {max(JR[c].get('feet_F', 0) for c in uc):.0f} N per half through the glued feet at the ultimate load; the "
          f"{len(JG.js_p)} M2 screws alone (if the glue let go) would carry {1/max(1e-9, max(JR[c]['screws'] for c in uc)):.2f} × that "
          f"({MAT['screw_m2']['F']:g} N each, ASSUMED): the glue is the joint, the screws clamp it while it cures and hold the parts "
          + ("in normal flight." if max(JR[c]['screws'] for c in uc) <= a.nlim*a.sf else "at low load only.")
          + " Tension tie across the centre: up to " + f"{max(JR[c].get('base_N', 0) for c in uc):.0f} N in joiner_base.",
          f"* Glued area of each sleeve end (where it fills the cavity, and its end face on the side wall): {gA:.0f} mm²"
          + (f"; of the base on the floor {JR['P_A'].get('floor_A', 0):.0f} mm² per side" if not JG.hang else "") + "; mean glue stress "
          f"{JR['P_A']['glue']*min(MAT['glue_lw']['tau'], MAT['glue_lw']['st']):.1f} MPa at +{a.nlim*a.sf:g} g (P_A), locally up to {gpk:.1f} MPa.",
          f"* Root rotation (the clamped wing model leaves it out): {jrot:.3f}° at n = 1 → {jdy:.1f} mm more tip deflection "
          f"({jdy*a.nlim:.0f} mm at +{a.nlim:g} g).", ""]
    L += ["## Spar layout study", "", "![layout](fem_layout.png)", "",
          f"{len(rows)} candidates that fit the airfoil at the rod end (rods / tubes from the catalogue, end stations), each checked for: rods ≤ "
          f"strength at the four ultimate cases (model B); the shell alone outboard of the rods (A); tip deflection at the limit ≤ {a.defl:g} % of the "
          f"half span; a tip-first landing (upward tip strike) carried elastically up to {a.vtip:g} m/s (model A). Flight loads are small for this "
          "light wing: the rods are sized by stiffness and the tip strike.", "",
          "| main | to s | rear | to s | rods (g) | rod ratio | shell outboard | tip defl. % | tip strike (m/s) | pass |",
          "|---|---:|---|---:|---:|---:|---:|---:|---:|:---:|"]
    cur = [r for r in rows if abs(r["md"][0] - cur_main[0]) < 1e-6 and abs(r["md"][1] - cur_main[1]) < 1e-6 and abs(r["rd"][0] - cur_rear[0]) < 1e-6
           and abs(r["me"] - round(min(sc["main_end"], S_END), 1)) < 0.2 and abs(r["re"] - round(min(sc["rear_end"], S_END), 1)) < 0.2]
    for r in cur[:1] + okr[:8] + [r for r in sorted(rows, key=lambda r: r["mass"]) if not r["ok"]][:3]:
        L.append(f"| {r['main']}{' (current)' if r in cur[:1] else ''} | {r['me']:.0f} | {r['rear']} | {r['re']:.0f} | {r['mass']:.1f} | {r['rod_ratio']:.2f} | "
                 f"{r['shell_ratio']:.2f} | {r['defl']:.1f} | {r['vtip']:.1f} | {'✓' if r['ok'] else '✗'} |")
    L += [""]
    L += ["## Elevon and hinges", "", "![elevon](fem_elevon.png)", "",
          f"Elevon on {EL[0]['n_h']} TPU hinges per side (flex web {sc['hs_web']:g} × {sc['hs_w']:g} mm, {sc['hs_flex']:g} mm free: {EL[0]['k_h']:.2f} N/mm each), "
          f"driven by {'the fuselage servo at its inboard end' if EL[0]['root'] else 'the horn'}.", "",
          "| case | load (N) | hinge moment (N mm) | hinge forces (N) | web stress (MPa) | glue (MPa) | sag (mm) at s | twist (°) |", "|---|---:|---:|---|---|---:|---|---:|"]
    for e in EL + ([dict(e, case=e["case"] + f", + hinge at s {EL2[0]['hs'][-1]:.0f}") for e in EL2] if EL2 else []):
        L.append(f"| {e['case']} ({e['V']:.1f} m/s, {e['delta']:g}°) | {e['F']:.2f} | {e['H']:.0f} | {', '.join(f'{p:.2f}' for p in e['P'])} | "
                 f"{', '.join(f'{x:.1f}' for x in e['sig_web'])} | {max(e['tau_glue']):.2f} | {e['sag']:.2f} at {e['s_sag']:.0f} | {e['twist']:.1f} |")
    L += ["", f"* The sag is mostly the hinges' own springiness (P/k ≈ {max(EL[0]['P'])/EL[0]['k_h']:.1f} mm) plus the elevon's bending between and beyond them; "
          f"beyond {sc['hinge_gap']:g} mm (the radial gap) the elevon nose rests on the concave face: a stop, but friction.",
          f"* Drive torque {max(e['T'] for e in EL)/1000:.3f} N m at the worst case"
          + ("; the servo's cut horn in the root drives it directly" if EL[0]['root'] else "")
          + " — far below a micro servo's 0.15–0.18 N m.", ""]
    if FP:
        L += ["### Flaperon", "",
              f"Flaperon (s {sc['FP_S0']:.0f} .. {sc['FP_S1']:.0f}) on {FP[0]['n_h']} TPU hinges per side, driven by the fuselage servo at its inboard end "
              "(the same load model: the flap's normal force at the section's lift plus the deflection).", "",
              "| case | load (N) | hinge moment (N mm) | hinge forces (N) | web stress (MPa) | glue (MPa) | sag (mm) at s | twist (°) |", "|---|---:|---:|---|---|---:|---|---:|"]
        for e in FP:
            L.append(f"| {e['case']} ({e['V']:.1f} m/s, {e['delta']:g}°) | {e['F']:.2f} | {e['H']:.0f} | {', '.join(f'{p:.2f}' for p in e['P'])} | "
                     f"{', '.join(f'{x:.1f}' for x in e['sig_web'])} | {max(e['tau_glue']):.2f} | {e['sag']:.2f} at {e['s_sag']:.0f} | {e['twist']:.1f} |")
        Tf = max(e['T'] for e in FP)
        L += ["", f"* Drive torque {Tf/1000:.3f} N m; the servo's cut horn in the root drives it directly; "
              f"twist of the flaperon over its span up to {max(e['twist'] for e in FP):.1f}° (the far end lags the driven end).", ""]
    L += ["## Impacts", "", "### Leading edge", "", "![LE](fem_le.png)", "",
          f"Force to the first damage of the LE (per rib pitch, {le_mid[0]['b']:.0f} mm of span) and the elastic energy up to it. Any strike at flying speed "
          "dents the LE (the energy of the aircraft is joules, the LE stores millijoules): what matters is how much it takes in handling, grass and "
          "launches, and what dents rather than cracks.", "",
          "| station | strike | k (N/mm) | F first damage (N) | mode | U (mJ) |", "|---:|---|---:|---:|---|---:|"]
    for q in LE:
        L.append(f"| s {q['s']:.0f} | {'head-on' if q['ang'] == 0 else '45° from below'} | {q['k']:.0f} | {q['F_fail']:.1f} | {q['mode']} | {q['U']:.2f} |")
    L += ["", f"**LE construction study** (s {D.s[kmid]:.0f}):", "",
          "| nose-box spokes | box depth (% chord) | skin lines | F head-on (N) | F 45° (N) | k (N/mm) | mass (g / pitch) | F 45° per g | mode |",
          "|---:|---:|---:|---:|---:|---:|---:|---:|---|"]
    for q in STUDY:
        L.append(f"| {q['sp'] or 'none'} | {q['pos'] if q['sp'] else '–'} | {q['tl']} | {q['F0']:.1f} | {q['F45']:.1f} | {q['k']:.0f} | {q['mass']:.3f} | "
                 f"{q['F45']/q['mass']:.0f} | {q['mode']} |")
    bestle = max(STUDY, key=lambda q: min(q["F0"], q["F45"])/q["mass"])
    L += ["", "#### Crash: progressive crushing", "", "![LE crush](fem_le_crush.png)", "",
          f"An obstacle one rib pitch wide (a pole, a post, a branch) strikes the LE head-on at {a.vcrash:g} m/s (`--vcrash`) and crushes it back "
          "towards the main spar. The force is the sum over the walls the crush front cuts (skins, the nose-box spokes, the diagonal rib webs) of "
          f"their force along the crush: each wall at its mean crush stress, {CRUSH_ETA:g} × the compressive strength (ASSUMED: foamed LW-PLA "
          "fragments rather than folds) or less, the stress at which it buckles (curved skin 0.3 E t / R, the skin between ribs as a plate, the "
          "spokes as columns ahead of the hub, the rib webs as plates over the local depth). The aft wall of the box only passes the load on "
          "(left out, conservative). The strike's energy, ½ m_eff v², with the effective mass of the strike point (yaw inertia), has to be taken "
          "within the depth to the main spar; what is left hits the spar tube and the wing.", "",
          "| station | m_eff (g) | strike (J) | mean force (N) | peak (N) | energy in the box (J) | to the spar (J) | taken up to (m/s), box / spar | crush depth needed (mm) |",
          "|---:|---:|---:|---:|---:|---:|---:|---|---:|"]
    for q in CRASH:
        L.append(f"| s {q['s']:.0f} | {q['me']*1000:.0f} | {q['Es']/1000:.2f} | {q['F_mean']:.0f} | {q['F_peak']:.0f} | {q['E_box']/1000:.2f} | "
                 f"{q['E_all']/1000:.2f} | {q['v_box']:.1f} / {q['v_spar']:.1f} | "
                 + (f"{q['d_need']:.0f} of {q['depth']:.0f}" if q["d_need"] is not None else f"> {q['depth']:.0f}: **hits the spar**") + " |")
    L += ["", f"**Crash construction study** (s {D.s[kmid]:.0f}, per rib pitch):", "",
          "| construction | mean force (N) | peak (N) | energy to the spar (J) | mass (g / pitch) | J per g | taken up to (m/s) |",
          "|---|---:|---:|---:|---:|---:|---:|"]
    for q in CSTUDY:
        L.append(f"| {q['lbl']} | {q['F_mean']:.0f} | {q['F_peak']:.0f} | {q['E_all']/1000:.2f} | {q['mass']:.2f} | "
                 f"{q['E_all']/1000/q['mass']:.2f} | {q['v_spar']:.1f} |")
    L += ["", "The crush force is far above the first-damage force (the obstacle dents the nose at once); what a crash leaves is set by the "
          "energy taken per mm. The peak force is what the main spar and the root take when the crush reaches them.", ""]
    L += ["", "### Wing tips", "", "| strike | k (N/mm) | F at failure (N) | U (mJ) | m_eff (g) | elastic up to (m/s) |", "|---|---:|---:|---:|---:|---:|"]
    for q in TIP:
        L.append(f"| {q['case']} | {q['k']:.2f} | {q['F_fail']:.1f} | {q['U']:.0f} | {q['me']*1000:.0f} | {q['vcrit']:.1f} |")
    L += ["", "### Nose and fuselage joint", "", "The first 10 mm of the nose crush locally (the tip's wall takes ≈ "
          f"{NOSE[0]['F_tip']:.0f} N); behind it the fuselage wall (skin + cavity line with the diagonal rib webs between them, the "
          "hatch slot open: the flush hatches carry nothing) takes the strike back to the wing (clamped at the joiner). The "
          f"`{'body_mid' if sc['body_mid'] < 1e3 else 'body_nose'} | body_tail` joint at X {sc['body_split']:g}{' and body_mid' + chr(39) + 's front joint are' if sc['body_mid'] < 1e3 else ' is'} checked too: on the tension side of the bending two of its four M2 screws "
          f"pull out (≈ {SCREW_PULL:g} N each, ASSUMED for self-tapping screws in LW-PLA).", "",
          "| strike | k (N/mm) | F at failure (N) | at X | mode | U (mJ) | m_eff (g) | elastic up to (m/s) | with a 20 / 30 mm crush cap (m/s) |",
          "|---|---:|---:|---:|---|---:|---:|---:|---|"]
    for q in NOSE:
        L.append(f"| {q['case']} | {q['k']:.1f} | {q['F_fail']:.0f} | {q['X']:.0f} | {q['mode']} | {q['U']:.1f} | {q['me']*1000:.0f} | {q['vcrit']:.2f} | "
                 f"{q['vcap'][20]:.1f} / {q['vcap'][30]:.1f} |")
    L += ["", "**Nose and joint study** (force at first failure; mass relative to the design):", "",
          "| change | mass (g) | head-on (N) | where / how | 30° nose-down (N) | where / how |", "|---|---:|---:|---|---:|---|"]
    for q in NSTUDY:
        r0, r1 = q["res"]
        L.append(f"| {q['label']} | {q['dm']:+.1f} | {r0['F_fail']:.0f} | X {r0['X']:.0f}: {r0['mode']} | {r1['F_fail']:.0f} | X {r1['X']:.0f}: {r1['mode']} |")
    L += ["", "*A denser rib grid only raises the wall's buckling stress; the nose fails by tension across the layers in bending, which "
          "more wall material (a second line) addresses. The hatch slot near the joint is not the weak point.*", ""]
    # ---- recommendations
    rec = []
    if nfp/a.sf < a.nlim or nfn/a.sf < a.nneg:
        rec.append(f"**Strength**: below the required load factors — governing {gov(1)[0]} (positive) / {gov(-1)[0]} (negative): strengthen that first.")
    else:
        g1, g2 = gov(1)[0], gov(-1)[0]
        rec.append(f"**Strength**: the wing carries +{nfp/a.sf:.1f} / −{nfn/a.sf:.1f} g (limit; × {a.sf:g} to failure), governed by the "
                   + (f"{g1} both ways" if g1 == g2 else f"{g1} (positive) and the {g2} (negative)") +
                   ". Negative loads govern because at the dive speed the washout's own loading (root up, tips down) bends the wing whatever the load "
                   "factor. These are the wing's figures with the fuselage and the joiner taken as rigid: well before them the stall limits the "
                   f"positive load factor below {env['vs1']*math.sqrt(nfp/a.sf):.0f} m/s, and flight loads do not size this light wing — handling, "
                   "landings and knocks do.")
    if "glue" in gov(1)[0] or "glue" in gov(-1)[0]:
        rec.append("**Root joint**: the glued root face (shell to fuselage side face) is the weakest link: epoxy on LW-PLA holds ≈ "
                   f"{MAT['glue_lw']['st']:g} MPa in tension, less than the layers. Roughen both faces, glue the full face (not only the rim), and "
                   "add a fillet of thickened epoxy round the root; a printed root rib with a 5 mm flange over the fuselage side (a larger glue area) "
                   "would move the weak link into the rods, where it belongs.")
    if best:
        same = abs(best["md"][0] - cur_main[0]) < 1e-6 and abs(best["md"][1] - cur_main[1]) < 1e-6 and abs(best["rd"][0] - cur_rear[0]) < 1e-6 \
            and abs(best["me"] - sc["main_end"]) < 15 and abs(best["re"] - sc["rear_end"]) < 15
        if same:
            rec.append("**Spars**: the current layout is the lightest that passes; keep it.")
        else:
            curm = [r for r in cur[:1]]
            rec.append(f"**Spars**: lightest passing layout main **{best['main']}** to s {best['me']:.0f}, rear **{best['rear']}** to s {best['re']:.0f} "
                       f"(`main_spar_d = {best['md'][0]:g}`, `main_spar_end = {best['me']:.0f}`, `rear_spar_d = {best['rd'][0]:g}`, `rear_spar_end = {best['re']:.0f}`; "
                       f"{best['mass']:.1f} g of rods{', ' + format(curm[0]['mass'] - best['mass'], '.1f') + ' g less than now' if curm else ''}). "
                       + ("With winglets the rods must reach the winglet stub to carry it: keep both rods to the tip (the study's shorter rods leave the winglet "
                          "on the shell alone), but a lighter section is possible." if sc["winglet"] else
                          "Shorter rods leave the outer wing to the shell: fine for flight loads, but hand-launch and landing knocks favour longer ones."))
    if -gust_m > nfn/a.sf:
        rec.append(f"**Speed limit**: a {a.gust:g} m/s down-gust above {v_gust_neg:.0f} m/s takes the wing past its negative limit "
                   f"(−{nfn/a.sf:.1f} g): fly below that in turbulence (V_NE) or strengthen what governs negative loads ({gov(-1)[0]}).")
    if wr_p < a.nlim or wr_n < a.nneg:
        rec.append(f"**Skin**: wrinkles at +{wr_p:.1f} / −{wr_n:.1f} g, inside the envelope. The rods carry the bending, but repeated wrinkling cracks LW-PLA "
                   "across the layers. Raise the buckling stress (∝ (t/b)²): a closer rib grid over the inner wing (`ribgrid`) or a 2-line skin on the compression side there.")
    jg, js = jw(JR, "glue")[0], jw(JR, "sleeve")[0]
    if jg > 0.67:
        rec.append(f"**Joiner glue**: the sleeve ends' glue in the cavity ({gA:.0f} mm² per sleeve end) reaches "
                   f"{jg:.2f} of the glue's strength at the ultimate load (mean; locally {gpk:.1f} MPa). At assembly, fill round each sleeve end "
                   "with thickened epoxy (micro-balloons or flock): a fillet 10 mm inboard along the floor and the top wall doubles the area"
                   + (f". Relieving the side-wall bore (the rod bearing in the joiner only) lowers it to {jw(JR2, 'glue')[0]:.2f} but raises the sleeve "
                      f"to {jw(JR2, 'sleeve')[0]:.2f}." if jw(JR2, "glue")[0] < jg else "."))
    jsc = max(JR[c]["screws"] for c in uc)
    if jsc > 1:
        rec.append(f"**Joiner screws**: the {len(JG.js_p)} M2 screws alone would carry only 1/{jsc:.1f} of the ultimate load between the halves and "
                   "joiner_base: the joint relies on the glue. Glue the full feet (roughen, 30-min epoxy); larger designs: M3 screws "
                   "(`joiner_screw = [2.5, 3.2, 8]`) roughly double their share.")
    if js > 0.67:
        rec.append(f"**Joiner sleeves**: {js:.2f} of the printed PLA's strength at the V's apex at the ultimate load. A deeper top plate over the "
                   "centre (`joiner_plate`) or deeper ribs (`joiner_rib_h`) stiffen the apex; print the joiner with more walls (6) or 100 % infill.")
    if worst_web > MAT["tpu"]["s_allow"] or worst_sag > sc["hinge_gap"]:
        rec.append(f"**Hinges**: the elevon sags {worst_sag:.2f} mm at s {max(EL, key=lambda e: e['sag'])['s_sag']:.0f} (gap {sc['hinge_gap']:g} mm)"
                   + (f"; one more hinge at s {EL2[0]['hs'][-1]:.0f} brings it to {max(e['sag'] for e in EL2):.2f} mm (`hinge_stations` + "
                      f"{(EL2[0]['hs'][-1] - sc['EL_S0'])/(sc['EL_S1'] - sc['elevon_cap'] - sc['EL_S0']):.3f}; check the slot fits there in report.txt)" if EL2 else "")
                   + f". Web stress {worst_web:.1f} MPa is fine for TPU.")
    else:
        rec.append(f"**Hinges**: adequate ({worst_web:.1f} MPa in the flex web, sag {worst_sag:.2f} mm).")
    if worst_tw > 3:
        rec.append(f"**Elevon torsion**: {worst_tw:.1f}° of twist along the elevon at the worst case (driven at one end): the outer elevon lags — at speed "
                   "less roll and pitch authority than the polars promise. A 2-line elevon skin or a carbon rod in the elevon nose (on the hinge axis) "
                   "stiffens it.")
    rec.append(f"**Leading edge**: best force per gram here: {bestle['sp'] or 'no'} spokes" + (f" at {bestle['pos']} % chord" if bestle["sp"] else "")
               + f", {bestle['tl']} skin line(s) ({bestle['F0']:.0f} N head-on, {bestle['F45']:.0f} N from below)"
               + (": a **2-line skin over the front 15 % of the chord** (two perimeters there, or a 0.8 mm extrusion width) quadruples the bending "
                  "strength of the curved skin, which is what fails" if bestle["tl"] == 2 else "")
               + ". More spokes add mass but little strength. Clear tape over the LE of the outer wing protects against grass and gravel.")
    c0 = CSTUDY[0]                                         # the most energy per added gram among the changes that add >= 10 %
    cb = max([q for q in CSTUDY[1:] if q["E_all"] >= 1.1*c0["E_all"]] or CSTUDY[:1],
             key=lambda q: (q["E_all"] - c0["E_all"])/max(q["mass"] - c0["mass"], 0.05))
    hit = [q for q in CRASH if q["d_need"] is None]
    rec.append(f"**LE crash**: an obstacle strike at {a.vcrash:g} m/s "
               + (f"crushes the LE through to the main spar at s {', '.join('%.0f' % q['s'] for q in hit)}" if hit else
                  f"crushes at most {max(q['d_need'] for q in CRASH):.0f} mm of the LE, short of the main spar")
               + f". Per rib pitch the LE takes {c0['E_all']/1000:.1f} J to the spar at s {c0['s']:.0f}; the most energy per added gram: "
               f"{cb['lbl']} ({cb['E_all']/1000:.1f} J, {cb['mass'] - c0['mass']:+.2f} g per pitch).")
    jnt = [q for q in NSTUDY if q["var"].get("glued") and len(q["var"]) == 1][0]
    two = [q for q in NSTUDY if "faces" in q["var"] and len(q["var"]) == 1][0]
    grd = [q for q in NSTUDY if "grid" in q["var"]][0]
    rec.append(f"**Fuselage joint**: a nose-down knock of only {NOSE[1]['F_fail']:.0f} N pulls the fuselage joint's screws out ({NOSE[1]['mode']}). "
               f"Gluing the joint over its {sc['ledge_len']:g} mm ledge (the hatches give access to everything inside) raises that to "
               f"{jnt['res'][1]['F_fail']:.0f} N at no extra mass; more screws help little.")
    rec.append(f"**Nose wall**: a head-on strike breaks the wall {NOSE[0]['X'] - sc['X_NOSE']:.0f} mm behind the tip at {NOSE[0]['F_fail']:.0f} N "
               f"(tension across the layers in bending). A **2-line wall over the front 40 mm of the nose** raises that to "
               f"{two['res'][0]['F_fail']:.0f} N for {two['dm']:+.1f} g; a graded (denser) rib grid there only to {grd['res'][0]['F_fail']:.0f} N "
               f"({grd['dm']:+.1f} g). Plus a crushable nose cap of 20–30 mm (TPU, gyroid 10–15 %, or EPP; crush force below the wall's strength): "
               f"the survivable head-on speed goes from {NOSE[0]['vcrit']:.1f} to {NOSE[0]['vcap'][20]:.1f}–{NOSE[0]['vcap'][30]:.1f} m/s. "
               "Restrain the battery (its inertia loads the nose in a crash).")
    if sc["winglet"]:
        wt = TIP[2]
        rec.append(f"**Winglets**: a lateral knock above {wt['F_fail']:.1f} N breaks the winglet (elastic only to {wt['vcrit']:.1f} m/s): it prints tip-down, so "
                   "its bending crosses the layers. Treat it as the sacrificial part (cheap to reprint) or glue a 1 mm carbon rod along its span into a "
                   "printed tube (a 1 mm rod alone takes ≈ 3× the shell's moment).")
    L += ["## Judgement and recommendations for the CAD library", ""] + [f"{i + 1}. {r}" for i, r in enumerate(rec)] + [""]
    open(os.path.join(out, "fem.md"), "w").write("\n".join(L) + "\n")
    json.dump(dict(n_pos=nfp/a.sf, n_neg=nfn/a.sf, gov_pos=gov(1)[0], gov_neg=gov(-1)[0], wrinkle=[wr_p, wr_n], va=env["va"],
                   tip_strike=TIP[0]["vcrit"], nose_F=NOSE[0]["F_fail"], nose_F30=NOSE[1]["F_fail"], nose_mode30=NOSE[1]["mode"], le_F=[le_mid[0]["F_fail"], le_mid[1]["F_fail"]],
                   le_crash=dict(v=a.vcrash, s=[q["s"] for q in CRASH], E_spar=[q["E_all"]/1000 for q in CRASH], E_strike=[q["Es"]/1000 for q in CRASH],
                                 d_need=[q["d_need"] for q in CRASH], v_spar=[q["v_spar"] for q in CRASH]),
                   hinge_web=worst_web, hinge_sag=worst_sag, elevon_twist=worst_tw,
                   joiner={k: jw(JR, k)[0] for k, _ in JCOMP} | dict(share=JR["P_A"]["share"], root_rot_n1=jrot, glue_area=gA, screws=jsc,
                                                                    relieved={k: jw(JR2, k)[0] for k, _ in JCOMP}),
                   best=dict(main=best["main"], me=best["me"], rear=best["rear"], re=best["re"], mass=best["mass"]) if best else None),
              open(os.path.join(out, "fem.json"), "w"), indent=1)
    print(f"fem -> {out}/fem.md (+ fem_*.png, fem.json): limits +{nfp/a.sf:.1f} / -{nfn/a.sf:.1f} g")


if __name__ == "__main__":
    main()
