#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""LW-PLA constants of the FEM from the bending-shear test (docs/print-test.md, step 5).

The specimen is a round tube of one vase line (centre-line radius r, wall t = the line width, as the FEM's thin-wall
sections take it), printed standing and glued on a clamped tongue at one end and on a crossbar at the other. A weight F
hangs on the crossbar, e outside the tube's end:

  at the centre     bending: drop of the bar's centre
                    d/F = ((L+e)^3 - e^3)/(3 E I) + L/(k G A) + c_b (L+e)^2      I = pi r^3 t, A = 2 pi r t, k = 1/2
  on one arm a      the same bending plus the torque F a: rotation of the bar
                    th/(F a) = L/(G J) + c_t                                     J = 2 pi r^3 t
  c_b, c_t          the give of the clamp and glue joint: the same for both tube lengths, so two lengths give E, G and c

  break, centre     st_z = F (L+e) r/I: bending tension across the layers at the root
  break, arm        bending s and shear T/(2 pi r^2 t) at once: (s/st_z)^2 + (tau_a/tau)^2 = 1 -> tau

The same formulas run in the browser page (web/src/beam_eval.js); tests/python/test_material.py compares the two.
evaluate() needs E and G from the stiffness readings; st_z and tau where tubes were broken. What was not measured keeps
the book value of tools/fem_wing.py MAT. `make printtest-eval` writes printtest/material.json; the FEM loads it.
"""
import json, math, os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FILE = os.path.join(ROOT, "printtest", "material.json")
KEYS = ("E", "G", "st_z", "tau")
RANGE = dict(E=(100, 5000), G=(30, 2000), st_z=(0.5, 60), tau=(0.5, 40))     # MPa: outside, a reading or unit is wrong
G0 = 9.81e-3                                                                # N per g


def section(d, t):
    r = d/2
    return dict(r=r, A=2*math.pi*r*t, I=math.pi*r**3*t, J=2*math.pi*r**3*t, Ae=math.pi*r*r)


def _fit(rows):
    """y = x1 p + x2 c in relative least squares, p > 0, c >= 0; rows (y, x1, x2); None without a usable reading"""
    rows = [(1.0, a/y, b/y) for y, a, b in rows if y > 0]
    if not rows:
        return None
    s11 = sum(a*a for _, a, _ in rows); s22 = sum(b*b for *_, b in rows); s12 = sum(a*b for _, a, b in rows)
    b1 = sum(a for _, a, _ in rows); b2 = sum(b for *_, b in rows)
    det = s11*s22 - s12*s12
    if det > 1e-9*s11*s22:
        p, c = (b1*s22 - b2*s12)/det, (b2*s11 - b1*s12)/det
        if c >= 0 and p > 0:
            return p, c, True
    return b1/s11, 0.0, False                                    # one length, or a negative give: no clamp term


def evaluate(rows, geo):
    """rows: dicts L (mm), t (line width), and readings (None = not taken): F_g with drop_l0/drop_r0 (weight at the
    centre: drop of the left / right bar end, mm) and drop_l/drop_r (weight on the right arm); break_g and break_at
    ("centre" | "arm"), bar_g (the crossbar's own weight). geo: d, e, arm. -> dict of constants, notes and per-row values"""
    a, e = geo["arm"], geo["e"]
    out = dict(notes=[], n=0)
    use = [r for r in rows if r.get("F_g")]
    twist = []
    for r in use:
        if r.get("drop_l") is None or r.get("drop_r") is None:
            continue
        s = section(geo["d"], r["t"]); F = r["F_g"]*G0
        th = math.atan((r["drop_r"] - r["drop_l"])/(2*a))
        twist.append((th/(F*a), r["L"]/s["J"], 1.0))
    q = _fit(twist)
    if q:
        out["G"], out["give_t"] = 1/q[0], q[1]
        if not q[2]:
            out["notes"].append("twist: no clamp correction (needs both tube lengths, and the short one stiffer per mm)")
    bend = []
    for r in use:
        if r.get("drop_l0") is None or r.get("drop_r0") is None:
            continue
        s = section(geo["d"], r["t"]); F = r["F_g"]*G0; Le = r["L"] + e
        y = (r["drop_l0"] + r["drop_r0"])/2/F - (r["L"]/(0.5*out["G"]*s["A"]) if "G" in out else 0.0)
        bend.append((y, (Le**3 - e**3)/(3*s["I"]), Le*Le))
    q = _fit(bend)
    if q:
        out["E"], out["give_b"] = 1/q[0], q[1]
        if not q[2]:
            out["notes"].append("bending: no clamp correction (needs both tube lengths, and the short one stiffer)")
    out["n"] = max(len(twist), len(bend))
    brk = [r for r in rows if r.get("break_g")]
    sig = lambda r: (r["break_g"] + (r.get("bar_g") or 0))*G0*(r["L"] + e)*geo["d"]/2/section(geo["d"], r["t"])["I"]
    st = [sig(r) for r in brk if r.get("break_at") != "arm"]
    if st:
        out["st_z"] = sum(st)/len(st)
    ta = []
    for r in brk:
        if r.get("break_at") == "arm":
            tq = r["break_g"]*G0*a/(2*section(geo["d"], r["t"])["Ae"]*r["t"])
            u = sig(r)/out["st_z"] if "st_z" in out else None
            if u is None:
                out["notes"].append("tau needs a tube broken at the centre too (st_z)")
            elif u >= 0.9:
                out["notes"].append(f"a tube broken on the arm failed in bending ({100*u:.0f} % of st_z): no shear strength from it")
            else:
                ta.append(tq/math.sqrt(1 - u*u))
    if ta:
        out["tau"] = sum(ta)/len(ta)
    for k in KEYS:
        if k in out and not RANGE[k][0] <= out[k] <= RANGE[k][1]:
            out["notes"].append(f"{k} = {out[k]:.3g} MPa is not plausible: check the readings and units; not used"); del out[k]
    return out


def load(mat, path=None):
    """the measured constants into a MAT["lwpla"] entry (in place); -> the keys taken over"""
    path = path or os.environ.get("FW_MATERIAL") or FILE
    if not os.path.exists(path):
        return []
    m = json.load(open(path)).get("lwpla", {})
    got = [k for k in KEYS if k in m]
    for k in got:
        v = float(m[k])
        if not RANGE[k][0] <= v <= RANGE[k][1]:
            raise ValueError(f"{path}: lwpla {k} = {v:g} MPa is outside {RANGE[k][0]} .. {RANGE[k][1]}")
        mat[k] = v
    if got:
        mat["name"] = f"LW-PLA (measured: {', '.join(got)})"
    return got
