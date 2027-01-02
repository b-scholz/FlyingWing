#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Outer surface of the whole aircraft (right half) as a structured, watertight triangle grid for the flow solver
(tools/cfd_mesh.py grows the boundary-layer cells on it, tools/cfd.py runs OpenFOAM).

The shape comes from the library's own functions, not from the STLs (those carry the rib slits, hinge gaps and part joints): the
fuselage sections with the servo bulges, the tail cone, the wing sections in 1 g flight (built twist + the design's elastic_twist,
as the VLM), the winglets along their bent path, the fin or the V-tail. Smooth: no hatch or hinge gaps, no motor, propeller, pushrods or horns.

Grid: span stations (centre line, fuselage, wing, winglet path), each with n cells along the upper side from the LE to the TE, the same along the
lower one and nb across the blunt TE. The tail cone continues the stations inboard of its side; their lines follow its narrowing to its end face.
The fin's side is a patch of its own on the centre line; so is a V-tail: the side of its mount, the panel's lower side out to the tip, the
upper side back in to the centre plane, where the two panels meet. The wing (winglet) tip and the fin's tip are
closed by caps. Simplified:
  tips          cut where their closing leaves a third of the thickness
  tail cone     ends flat (the motor mount; a glider's rounded tail tip is left out), 5 mm per metre of span longer behind a fin
  fin           its 0.9 mm thick TE closes to an edge over the last cell; a fillet of about 2 mm at its root
  V-tail        the mount is the panels' root section, straight up from the fuselage (its sockets' 0.9 mm walls are left out)
  servo box     where it stands proud of the wing at the root face, the step is eased over 1.6 x its height
Units mm, the design's frame (X aft, Y right, Z up).
"""
import json
import os
import re
import shutil
import sys
import tempfile

import numpy as np
from scipy.interpolate import CubicSpline

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fwrun import run  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

HEAD = """
include <{design}>
part = "none";
echo(str("CFDHEAD ", [bw, S, tail_x, CONE_X1, CONE_X2, BASE_Y, cone_d/2, THR_Z, wing_z, dihedral, fin ? 1 : 0, winglet ? 1 : 0, AREA, MAC, span,
  CG_TGT, AUW, EL_S0, EL_S1, NU_AIR, cl_design, elevon_throw, winglet ? WL_L0 : 0, winglet ? WL_L3 : 0, winglet ? WL_L4 : 0, CONE_X2 > CONE_X1 ? tail_tip_d/2 : cone_d/2,
  FREE ? 1 : 0, FS ? 1 : 0]));
echo(str("CFDFIN ", fin ? [FIN_XTE, FIN_Z0, fin_h, FIN_CP, FIN_XE, FG_ZE, FG_CT ? 1 : 0, fin_chord[0], fin_chord[1], FIN_XLE, FIN_DX, fin_t] : v_tail ? [FIN_XTE, FIN_Z0, 1e6, 1, FIN_XE, FG_ZE, FG_CT ? 1 : 0, vt_chord[0], vt_chord[0], FIN_XLE, 0, vt_t] : []));
echo(str("CFDVEE ", v_tail ? [vt_chord[0], vt_chord[1], vt_h, vt_h*tan(vt_sweep), vt_t, vt_dihedral, vt_inc, VEE_L1, VEE_L2, VEE_CP, VEE_Z, VEE_XP] : []));
"""
HK = ["bw", "S", "tail_x", "X1", "X2", "base_y", "cone_r", "thr_z", "wing_z", "dihedral", "fin", "winglet", "area", "mac", "span", "cg", "auw",
      "el0", "el1", "nu", "cl_design", "throw", "l0", "l3", "l4", "end_r", "free", "fs"]
FK = ["xte", "z0", "h", "cap", "xe", "ze", "cut", "c0", "c1", "xle", "dx", "t"]
VK = ["c0", "c1", "h", "dx", "t", "dih", "inc", "l1", "l2", "cap", "z", "xp"]
BODY = """
include <{design}>
part = "none";
YS = {ys}; SS = {ss}; LS = {ls}; CX = {cx}; M = {m};
function cs(i) = (1 - cos(180*i/M))/2;
echo(str("CFDBODY ", [for (y = YS) let(a = b_xle(y), b = tail_x) [y, a, b, [for (i = [0:M]) b_up(lerp(a, b, cs(i)), y)], [for (i = [0:M]) b_lo(lerp(a, b, cs(i)), y)]]]));
echo(str("CFDCONE ", [for (X = CX) [X, [for (p = cone_ring_x(X)) p]]]));
echo(str("CFDWING ", [for (s = SS) let(r = foil_ring(s)) [s, twist_fl(s) - twist(s), x_ax(s), (hinge_x_mm(s) - xle(s))/chord(s), [for (p = ring3d(r, s)) [p[0], p[1]]]]]));
echo(str("CFDWL ", [for (l = LS) [l, wl_ring3(wl_ring_n(l), l)]]));
"""
# designs without winglets have no wl_* path
BODY0 = BODY.replace('[for (l = LS) [l, wl_ring3(wl_ring_n(l), l)]]', "[]")


def scad(text):
    """run a design snippet, return {tag: value} of its echoed lines"""
    d = tempfile.mkdtemp(prefix="fwcfd_")
    try:
        f = os.path.join(d, "q.scad"); o = os.path.join(d, "q.echo")
        with open(f, "w", encoding="utf-8") as h: h.write(text)
        js = os.environ.get("FW_ENGINE", "js") == "js" and shutil.which("node")
        run(["node", os.path.join(ROOT, "web", "cli.mjs"), f, "-o", o] if js else ["openscad", "-o", o, f], capture_output=True, cwd=ROOT)
        with open(o, encoding="utf-8") as h: txt = h.read()
    finally:
        shutil.rmtree(d, ignore_errors=True)
    out = {m.group(1): json.loads(m.group(2)) for m in re.finditer(r'"(CFD[A-Z]+) (\[.*\])"', txt)}
    if not out: sys.exit("the design gave no geometry: " + txt[:400])
    return out


def vinokur(n, d0, d1):
    """n cells on [0, 1], first about d0, last about d1 wide (two-sided tanh / sin stretching, Vinokur 1983)"""
    A = np.sqrt(d1/d0) if d0 > 0 else 1.0; B = 1/(n*np.sqrt(d0*d1)); t = np.linspace(0, 1, n + 1)
    lo, hi = 1e-6, 40.0
    if B > 1.0005:
        f = lambda d: np.sinh(d)/d - B
        for _ in range(80):
            m = (lo + hi)/2
            lo, hi = (m, hi) if f(m) < 0 else (lo, m)
        u = 0.5*(1 + np.tanh(lo*(t - 0.5))/np.tanh(lo/2))
    elif B < 0.9995:
        lo, hi = 1e-6, np.pi - 1e-6
        f = lambda d: np.sin(d)/d - B
        for _ in range(80):
            m = (lo + hi)/2
            lo, hi = (m, hi) if f(m) > 0 else (lo, m)
        u = 0.5*(1 + np.tan(lo*(t - 0.5))/np.tan(lo/2))
    else:
        u = t
    return u/(A + (1 - A)*u)


def spread(a, b, h0, h1, hmax):
    """points from a to b: spacing h0 at a and h1 at b, growing by 1.25 towards at most hmax"""
    L = b - a
    if L <= 1e-9: return np.array([a])
    x = np.linspace(0, L, 400); h = np.minimum(hmax, np.minimum(h0 + 0.22*x, h1 + 0.22*(L - x)))
    c = np.r_[0, np.cumsum((1/h[1:] + 1/h[:-1])/2*np.diff(x))]; n = max(1, int(np.ceil(c[-1] - 0.25)))
    return a + np.interp(np.linspace(0, c[-1], n + 1), c, x)


def joined(parts):
    v = np.concatenate([p if k == 0 else p[1:] for k, p in enumerate(parts)])
    return v


LEVELS = {"coarse": dict(n=40, nb=2, ds=1/50, fin=14), "medium": dict(n=56, nb=3, ds=1/75, fin=20), "fine": dict(n=80, nb=4, ds=1/110, fin=28)}


class Shape:
    """the sections of a design, sampled once; grid(delta) gives the surface for an elevon deflection (deg, + TE down)"""

    def __init__(self, design, level="medium"):
        self.design = os.path.abspath(design); self.lv = LEVELS[level]
        q = scad(HEAD.format(design=self.design))
        self.h = h = dict(zip(HK, q["CFDHEAD"])); self.f = dict(zip(FK, q["CFDFIN"])) if q["CFDFIN"] else None      # (V-tail: its mount, a straight stub)
        self.vee = dict(zip(VK, q["CFDVEE"])) if q["CFDVEE"] else None
        ds = h["span"]/2*self.lv["ds"]; bw = h["bw"]; yb = h["base_y"]
        k = ds/6.0                                                        # (6 mm: the 1 m design's medium grid)
        h0 = 0.9*k if self.f else 2.5*k
        ys = joined([spread(0, yb, h0, 1.2*k, 4*k), spread(yb, bw, 1.2*k, 2.5*k, 5*k)]); self.jc = int(np.argmin(np.abs(ys - yb)))
        if h["winglet"]: se, tip = h["S"], None
        else: se = h["S"] - 18*(1 - np.sqrt(1 - 0.3/0.96 + 0.04/0.96)); tip = 18
        knots = [(0, 3*k)]
        h["el0"] = max(h["el0"], 3.5*k)                                   # (an elevon from the root face on: the ramp lies on the wing)
        for e in ([h["el0"], h["el1"]] if not h["free"] else []):         # elevon ends: the deflection comes in over ER mm
            if e < se - 12*k: knots += [(e - 3*k, 1.5*k), (e, 1.5*k)]
            else: knots += [(e - 3*k, 1.5*k), (se, 1.0*k)] if e < se - 4*k else []
        self.er = 3*k
        knots = sorted(set(knots)); knots = [q for q in knots if q[0] < se - 1e-6] + [(se, (1.0 if tip else 3.0)*k)]
        ss = joined([spread(a[0], b[0], a[1], b[1], ds) for a, b in zip(knots, knots[1:])])
        ls = np.array([])
        if h["winglet"]: ls = joined([spread(0, h["l0"], 3*k, 2*k, ds), spread(h["l0"], h["l3"], 2*k, 2*k, 0.5*ds), spread(h["l3"], h["l4"], 2*k, 1.0*k, 0.8*ds)])[1:]
        cx = np.unique(np.r_[h["tail_x"] + (h["X1"] - h["tail_x"])*np.linspace(0, 1, 25), h["X1"] + (h["X2"] - h["X1"])*np.sin(np.linspace(0, 1, 17)*np.pi/2)])
        li = lambda v: "[" + ",".join(f"{x:.5f}" for x in v) + "]"
        D = scad((BODY if h["winglet"] else BODY0).format(design=self.design, ys=li(ys), ss=li(ss), ls=li(ls), cx=li(cx), m=90))
        self.ys, self.ss, self.ls = ys, ss, ls
        self.body, self.wing, self.wl = D["CFDBODY"], D["CFDWING"], D["CFDWL"]
        self._cone(D["CFDCONE"])

    # ---- tail cone: upper / lower height over (X, y), half width
    def _cone(self, rings):
        self.cx = np.array([r[0] for r in rings]); U = []; L = []; self.cw = []
        self.cu = np.linspace(0, 1, 41)
        for X, r in rings:
            r = np.array(r); n = len(r)//2; up, lo = r[:n], r[n:]
            a, b = up[np.argsort(up[:, 0])], lo[np.argsort(lo[:, 0])]; w = up[:, 0].max()
            self.cw.append(w)
            U.append(np.interp(self.cu*w, a[:, 0], a[:, 1])); L.append(np.interp(self.cu*w, b[:, 0], b[:, 1]))
        self.cw = np.minimum.accumulate(np.array(self.cw)); self.cU, self.cL = np.array(U), np.array(L)
        m = self.cx <= self.h["X1"] + 1e-6                                # (a glider's tail tip is left out: a flat end, as with a motor)
        self.cx, self.cw, self.cU, self.cL = self.cx[m], self.cw[m], self.cU[m], self.cL[m]
        e = 0.005*self.h["span"] if self.f else 0.0                       # the motor mount / tail tip behind the fin: the fin's TE then stands clear of the flat end
        if e: self.cx, self.cw, self.cU, self.cL = np.r_[self.cx, self.cx[-1] + e], np.r_[self.cw, self.cw[-1]], np.r_[self.cU, self.cU[-1:]], np.r_[self.cL, self.cL[-1:]]
        self.h["X2"] = float(self.cx[-1])

    def cone_z(self, X, y, up):
        T = self.cU if up else self.cL
        w = np.interp(X, self.cx, self.cw); u = np.clip(y/w, 0, 1)
        i = np.clip(np.searchsorted(self.cx, X) - 1, 0, len(self.cx) - 2); t = (X - self.cx[i])/(self.cx[i + 1] - self.cx[i])
        return (1 - t)*np.interp(u, self.cu, T[i]) + t*np.interp(u, self.cu, T[i + 1])

    def body_z(self, j, X, y=None):
        """(upper, lower) height of the body at X (array), station j; y: another y nearby (the fin's side)"""
        def at(jj, X, yy):
            yy0, a, b, u, lo = self.body[jj]; m = len(u) - 1
            th = np.arccos(np.clip(1 - 2*(X - a)/(b - a), -1, 1))/np.pi*m; g = np.arange(m + 1)
            return np.interp(th, g, u), np.interp(th, g, lo)
        y = np.full_like(X, self.ys[j]) if y is None else y
        jj = np.clip(np.searchsorted(self.ys, y, side="right") - 1, 0, len(self.ys) - 2); zu = np.empty_like(X); zl = np.empty_like(X)
        for q in np.unique(jj):
            m = jj == q; t = (y[m] - self.ys[q])/(self.ys[q + 1] - self.ys[q]); A, B = at(q, X[m], 0), at(q + 1, X[m], 0)
            zu[m] = (1 - t)*A[0] + t*B[0]; zl[m] = (1 - t)*A[1] + t*B[1]
        return zu, zl

    def top(self, X):
        """the top surface on the centre line"""
        return self.body_z(0, np.array([X]))[0][0] if X <= self.h["tail_x"] else self.cone_z(X, 0.0, True)

    # ---- fin: front edge, TE and half thickness at height z over the root reference
    def fin_sec(self, z):
        f = self.f; t = np.clip(z/f["h"], 0, 1); c = f["c0"] + (f["c1"] - f["c0"])*t; x0 = f["xle"] + f["dx"]*t
        k = np.clip((z - (f["h"] - f["cap"]))/f["cap"], 0, 1); k = 0.04 + 0.96*(1 - k*k)
        xf = max(x0, f["xe"] - (z + f["z0"] - f["ze"])) if f["cut"] else x0
        return xf, x0 + c, k*f["t"]*c

    @staticmethod
    def fin_half(u, t):
        """half thickness at chord fraction u (NACA 00xx, closed TE), t: the thickness in mm"""
        return 5*t*(0.2969*np.sqrt(np.clip(u, 0, 1)) - 0.1260*u - 0.3516*u**2 + 0.2843*u**3 - 0.1015*u**4 - 0.0000*u - 0.0021*u**4)

    def fin_front(self):
        """X where the fin's front edge meets the top surface on the centre line"""
        f = self.f; g = self.top
        lo, hi = f["xle"] - 40, f["xte"] - 5                             # z(front edge) above / below the surface
        xs = np.linspace(lo, hi, 400)
        for X in xs:
            if self.fin_sec(g(X) - f["z0"])[0] <= X: return float(X)
        return float(f["xle"])

    # ---- the grid
    def grid(self, delta=0.0):
        h, lv = self.h, self.lv; n, nb = lv["n"], lv["nb"]; fin = self.f
        base = vinokur(n, 0.0022*56/n, 0.0050*56/n); bw, jc, tx = h["bw"], self.jc, h["tail_x"]; XL = self.body[0][1]
        # the tail cone's stations: [base .. fin TE .. end], dx about the cell length there
        dx = 0.018*(tx - XL)*56/n; X2 = h["X2"]; seg = lambda a, b, d0, d1, m: a + vinokur(m, d0/(b - a), d1/(b - a))*(b - a)
        cells = lambda a, b, d0, d1: max(4, int(np.ceil(1.25*(b - a)/np.sqrt(d0*d1)/(1 + 0.35*abs(np.log(d0/d1))))))
        if fin:
            XF = self.fin_front(); xt = fin["xte"]; c_ = max(fin["c0"], 0.08*h["span"]) if self.vee else fin["c0"]; dte = 0.0045*56/n*c_; dle = 0.006*56/n*c_; dm = min(dx, (X2 - xt)/2)
            on = lambda a, d: spread(a, xt, d, dte, 0.06*56/n*fin["c0"]) if self.vee else seg(a, xt, d, dte, cells(a, xt, d, dte))      # (a V-tail's short chord: no more cells than it needs)
            back = lambda a, d: joined([on(a, d), seg(xt, X2, dte, dm, cells(xt, X2, dte, dm))])
            if XF < tx - 4*dle:                                           # the fin starts on the fuselage
                nF = n - int(np.clip(cells(XF, tx, dle, dx), 4, round(n*0.45))); cX = back(tx, dx); mF = 0
                fc = (joined([seg(XL, XF, 0.0022*56/n*(tx - XL), dle, nF), seg(XF, tx, dle, dx, n - nF)]) - XL)/(tx - XL)
            else:                                                         # ... or on the cone
                XF = max(XF, tx + 4*dle); nF = n + 1; fc = vinokur(n, 0.0022*56/n, dx/(tx - XL)); f = seg(tx, XF, dx, dle, cells(tx, XF, dx, dle)); mF = len(f) - 1; cX = joined([f, back(XF, dle)])
            mR = int(np.argmin(np.abs(cX - xt)))
        else:
            cX = seg(tx, X2, dx, 0.5*dx, cells(tx, X2, dx, 0.5*dx)); mR = 0; fc = vinokur(n, 0.0022*56/n, dx/(tx - XL))
        fl = vinokur(n, 0.0022*56/n, dx/(tx - XL)); M = len(cX) - 1
        dz = lambda s: max(0.0, s)*np.tan(np.radians(h["dihedral"]))
        UP, LO = [], []; ny = len(self.ys); CU, CL = np.zeros((jc + 1, M + 1, 3)), np.zeros((jc + 1, M + 1, 3))
        fade = lambda y, t: t*max(0.0, 1 - y/max(0.8*h["cone_r"], 2.5*tf))                    # beside the fin the nodes move out by its half thickness
        if fin:
            X = XL + fc*(tx - XL); yf0 = np.array([self._finy(x, z) for x, z in zip(X, self.body_z(0, X)[0])]); yc0 = np.array([self._finy(x, self.top(x)) for x in cX]); tf = max(yf0.max(), yc0.max())
        # a servo box ends proud of the wing's skin at the root face: that step is eased over 1.6 x its height on the fuselage's side
        r0 = self._section(np.array(self.wing[0][4]), base); b0 = self.body_z(len(self.ys) - 1, np.clip(r0[0][:, 0], self.body[-1][1], tx))
        ex = [b0[q] - h["wing_z"] - r0[q][:, 1] for q in (0, 1)]; ex[0] = np.maximum(ex[0], 0); ex[1] = np.minimum(ex[1], 0)
        self.step = float(max(ex[0].max(), -ex[1].min())); W = min(1.6*self.step, 0.4*bw)
        # where the outline runs nearly along the stream the first cells are longer: the same width square to the edge
        ax = np.array([b[1] for b in self.body]); sl = np.gradient(ax, self.ys); sw = np.minimum(np.sqrt(1 + sl**2), 5.0); sw[0] = 1.0
        for j, y in enumerate(self.ys[:-1]):                              # fuselage (the last station is the wing's root section)
            a = self.body[j][1]; w = np.clip((y - self.ys[jc])/(bw - self.ys[jc]), 0, 1); w = w*w*(3 - 2*w)
            if j: fc_, fl_ = (self._coarser(f, sw[j]) for f in (fc, fl))
            else: fc_, fl_ = fc, fl
            X = a + ((1 - w)*fc_ + w*base)*(tx - a); XL_ = a + ((1 - w)*fl_ + w*base)*(tx - a); yy = y + fade(y, yf0) if fin else np.full(n + 1, y)
            zu, _ = self.body_z(j, X, yy); _, zl = self.body_z(j, XL_); zu, zl = zu.copy(), zl.copy()
            if self.step > 0.3 and y > bw - W:
                t = (y - bw + W)/W; t = t*t*(3 - 2*t); zu -= t*np.interp(X, r0[0][:, 0], ex[0]); zl -= t*np.interp(XL_, r0[1][:, 0], ex[1])
            zu[0] = zl[0] = (zu[0] + zl[0])/2
            UP.append(np.c_[X, yy, zu]); LO.append(np.c_[XL_, np.full(n + 1, y), zl])
        cw = np.interp(cX, self.cx, self.cw)
        for j in range(jc + 1):                                           # tail cone: the lines keep their share of its half width
            for p in range(M + 1):
                y = self.ys[j]/self.ys[jc]*cw[p]; yu = y + (fade(y, yc0[p]) if fin else 0.0)
                CU[j, p] = cX[p], yu, self.cone_z(cX[p], yu, True); CL[j, p] = cX[p], y, self.cone_z(cX[p], y, False)
        for k, (s, dtw, xax, hx, r) in enumerate(self.wing):
            u, lw = self._section(np.array(r), base)
            d = delta*self._elevon(s) if not h["free"] else 0.0
            if d: u, lw = self._deflect(u, lw, hx, d)
            if abs(dtw) > 1e-9:                                           # the elastic twist about the main spar
                zc = np.interp(xax, u[:, 0], (u[:, 1] + lw[:, 1])/2); c_, s_ = np.cos(np.radians(dtw)), np.sin(np.radians(dtw))
                for q in (u, lw): dx, dy = q[:, 0] - xax, q[:, 1] - zc; q[:, 0], q[:, 1] = xax + dx*c_ - dy*s_, zc + dx*s_ + dy*c_
            for q, T in ((u, UP), (lw, LO)): T.append(np.c_[q[:, 0], np.full(n + 1, bw + s), h["wing_z"] + q[:, 1] + dz(s)])
        for l, r in self.wl:
            r = np.array(r); m = len(r)//2; iL = m                        # [x, up, outboard]: upper TE .. LE .. lower TE
            P = []
            for q in (r[:iL + 1][::-1], r[iL:]):
                th = np.arccos(np.clip(1 - 2*np.linspace(0, 1, len(q)), -1, 1)); xs = (1 - np.cos(np.linspace(0, np.pi, len(q))))/2
                cs = CubicSpline(np.linspace(0, np.pi, len(q)), q, axis=0); P.append(cs(np.arccos(np.clip(1 - 2*base, -1, 1))))
            for q, T in zip(P, (UP, LO)): T.append(np.c_[q[:, 0], bw + q[:, 2], h["wing_z"] + q[:, 1] + dz(h["S"])])
        UP, LO = np.array(UP), np.array(LO); J = len(UP)
        # ---- nodes and quads (all wound the same way): U, L upper / lower side [station, LE .. TE]; TE the blunt TE's rows (stations outboard of the
        # cone); cone: KU, KL [station, aft], SD its side [aft, across], BD its end face [station, across]
        nodes, Q, tri = [], [], []; cnt = 0
        def new(P):
            nonlocal cnt
            P = np.asarray(P, float); sh = P.shape[:-1]; nodes.append(P.reshape(-1, 3)); i = cnt + np.arange(int(np.prod(sh))).reshape(sh); cnt += i.size; return i
        def between(a, b):                                                # the nb - 1 nodes between a and b
            return np.array([[p + (q - p)*t/nb for t in range(1, nb)] for p, q in zip(a, b)]).reshape(len(a), nb - 1, 3)
        def quads(a, b, c, d): Q.extend(zip(*(np.asarray(x).ravel().tolist() for x in (a, b, c, d))))
        U = new(UP); L = np.c_[U[:, 0], new(LO[:, 1:])]
        TE = np.c_[U[jc:, n], new(between(UP[jc:, n], LO[jc:, n])), L[jc:, n]]
        KU = np.c_[U[:jc + 1, n], new(CU[:, 1:])]; KL = np.c_[L[:jc + 1, n], new(CL[:, 1:])]
        SD = np.r_[TE[:1], np.c_[KU[jc, 1:], new(between(CU[jc, 1:], CL[jc, 1:])), KL[jc, 1:]]]
        BD = np.r_[np.c_[KU[:jc, M], new(between(CU[:jc, M], CL[:jc, M])), KL[:jc, M]], SD[M:]]
        for G in (U, TE, KU, BD): quads(G[:-1, :-1], G[:-1, 1:], G[1:, 1:], G[1:, :-1])
        for G in (L, KL): quads(G[:-1, 1:], G[:-1, :-1], G[1:, :-1], G[1:, 1:])
        quads(SD[:-1, :-1], SD[1:, :-1], SD[1:, 1:], SD[:-1, 1:])
        # wing / winglet tip: rows across the thickness, as many as across the TE
        R = np.c_[U[-1], np.full((n + 1, nb - 1), -1), L[-1]]; R[n] = TE[-1]; R[1:n, 1:nb] = new(between(UP[-1, 1:n], LO[-1, 1:n]))
        for q in range(nb): tri.append((int(R[0, 0]), int(R[1, q]), int(R[1, q + 1])))
        quads(R[1:-1, :-1], R[2:, :-1], R[2:, 1:], R[1:-1, 1:])
        V = np.concatenate(nodes); ntip = len(V); root = (np.r_[U[0, nF:], KU[0, 1:mR + 1]] if nF <= n else KU[0, mF:mR + 1]) if fin else []
        sym = (set(U[0].tolist()) | set(L[0].tolist()) | set(KU[0].tolist()) | set(KL[0].tolist()) | set(BD[0].tolist())) - set(int(x) for x in root[1:-1]); V[sorted(sym), 1] = 0.0
        jn = np.full(ntip, 10**6)
        for G in (U, L): jn[G] = np.arange(J)[:, None]
        jn[TE] = np.arange(jc, J)[:, None]
        for G in (KU, KL, SD, BD): jn[G[1:] if G is SD else G] = 0
        jn[TE[0]] = jc
        if fin: V = (self._vtail if self.vee else self._fin)(V, Q, tri, sym, root)
        if fin: self._fillet(V, Q + tri, sym, root)
        self.corner = (V[root], ntip) if self.vee else None                   # (cfd_mesh.py: lower layers there and on the small panels, the nodes from ntip on)
        # quads -> triangles along the shorter diagonal (the cells on the surface stay quads: self.cells)
        self.cells = [tuple(int(x) for x in t) for t in tri] + [tuple(int(x) for x in q) for q in Q]
        jn = np.r_[jn, np.full(len(V) - ntip, 10**6)]; jb, jw = len(self.ys) - 1, len(self.ys) - 1 + len(self.ss)
        def part(c):
            a = jn[list(c)]
            return ("vtail" if self.vee else "fin") if min(c) >= ntip or (a >= 10**6).any() and max(c) >= ntip else "tip" if (a >= 10**6).any() else "body" if a.max() <= jb else "winglet" if a.max() >= jw else "wing"
        pt = [part(c) for c in self.cells]; self.parts = np.array([("winglet" if h["winglet"] else "wing") if q == "tip" else q for q in pt])
        for a, b, c, d in Q:
            if np.sum((V[a] - V[c])**2) <= np.sum((V[b] - V[d])**2): tri += [(a, b, c), (a, c, d)]
            else: tri += [(a, b, d), (b, c, d)]
        T = np.array(tri, int); T = T[(T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])]
        # outward: the volume of the closed half is positive (the symmetry plane adds nothing at Y = 0)
        vol = np.einsum("ij,ij->i", V[T[:, 0]], np.cross(V[T[:, 1]], V[T[:, 2]])).sum()/6
        if vol < 0: T = T[:, [0, 2, 1]]; self.cells = [c[::-1] for c in self.cells]
        S = np.zeros(len(V), bool); S[sorted(sym)] = True
        V[S, 1] = 0.0
        return V, T, S, dict(volume=abs(vol), ntip=ntip)

    def _finy(self, x, z):
        f = self.f; xf, xt, t = self.fin_sec(z - f["z0"])
        return max(min(0.45, 9*(x - xf)), float(self.fin_half((x - xf)/(xt - xf), t))) if xf + 1e-6 < x < xt - 1e-6 else 0.0

    def _fin(self, V, Q, tri, sym, root):
        """the fin's side on the body nodes root (front .. TE) and its tip; the nodes on the front edge, the TE and the tip's middle lie at Y = 0"""
        f, lv = self.f, self.lv; R = V[root]; m = len(root) - 1
        zt = f["h"] - f["cap"] + f["cap"]*np.sqrt(0.66); H = zt - (R[:, 2].mean() - f["z0"])
        # the root follows the top surface; its front edge and TE there
        k = H/lv["fin"]; v = spread(0, H, 0.35*k, 0.5*k, 1.7*k)/H
        u0 = np.clip((R[:, 0] - R[0, 0])/(R[-1, 0] - R[0, 0]), 0, 1); prev = [int(x) for x in root]; W = [V]; cnt = len(V)
        for a in v[1:]:
            row = []
            for i in range(m + 1):
                z0 = R[i, 2] - f["z0"]; z = z0 + (zt - z0)*a
                xf, xt, t = self.fin_sec(z); u = u0[i]
                y = 0.0 if i in (0, m) else max(min(0.45, 9*u*(xt - xf), 0.35*t), float(self.fin_half(u, t)))
                row.append((xf + (xt - xf)*u, y, z + f["z0"]))
            ids = list(range(cnt, cnt + m + 1)); cnt += m + 1; W.append(np.array(row)); sym.update((ids[0], ids[m]))
            for i in range(m): Q.append((prev[i + 1], prev[i], ids[i], ids[i + 1]))
            prev = ids
        # tip: down to the centre plane
        top = W[-1]; mid = top[1:-1].copy(); mid[:, 1] = 0.0; ids = list(range(cnt, cnt + m - 1)); W.append(mid); sym.update(ids)
        c = [prev[0]] + ids + [prev[m]]
        tri += [(prev[1], prev[0], c[1]), (prev[m], prev[m - 1], c[m - 1])]
        for i in range(1, m - 1): Q.append((prev[i + 1], prev[i], c[i], c[i + 1]))
        return np.concatenate(W)

    def vee_pt(self, x, n, l):
        """a point of the V-tail's right panel in the aircraft (vt_pt of lib/vtail.scad)"""
        v = self.vee; i, g = np.radians(v["inc"]), np.radians(v["dih"]); x = x - v["c0"]/4; N = -np.sin(i)*x + np.cos(i)*n
        return np.stack(np.broadcast_arrays(v["xp"] + np.cos(i)*x + np.sin(i)*n, l*np.cos(g) - N*np.sin(g), v["z"] + l*np.sin(g) + N*np.cos(g)), -1)

    def _vtail(self, V, Q, tri, sym, root):
        """the V-tail on the body nodes root (front .. TE): up the side of the mount, out along the panel's lower side, round the tip and back in
        along the upper side to the centre plane. Lower and upper side share the nodes on the LE and the TE"""
        v, lv = self.vee, self.lv; R = V[root]; m = len(root) - 1; W = [V]; cnt = len(V); g, i_ = np.radians(v["dih"]), np.radians(v["inc"])
        u = np.clip((R[:, 0] - R[0, 0])/(R[-1, 0] - R[0, 0]), 0, 1); lt = v["l2"] - v["cap"] + v["cap"]*np.sqrt(0.66)
        def sec(l):                                                           # x and half thickness at the stations u, l: one value per station
            t = np.clip((l - v["l1"])/v["h"], 0, 1); c = v["c0"] + (v["c1"] - v["c0"])*t; k = np.clip((l - (v["l2"] - v["cap"]))/v["cap"], 0, 1); th = (0.04 + 0.96*(1 - k*k))*v["t"]*c
            h = np.maximum(np.minimum(np.minimum(0.45, 9*u*c), 0.35*th), self.fin_half(u, th)); h[0] = h[-1] = 0.0
            return v["dx"]*t + c*u, h
        # where each side starts: the lower one at the mount's half thickness, the upper one on the centre plane
        x0, h0 = sec(np.zeros(m + 1)); N = lambda s: -np.sin(i_)*(x0 - v["c0"]/4) + s*np.cos(i_)*h0
        la, lb = (h0 + N(-1)*np.sin(g))/np.cos(g), N(1)*np.sin(g)/np.cos(g)
        side = lambda a, s: (lambda l: self.vee_pt(*(lambda q: (q[0], s*q[1]))(sec(l)), l))((la if s < 0 else lb)*(1 - a) + lt*a)
        def row(P, ends=None):                                                # ends: the two nodes that are there already
            nonlocal cnt
            if ends is None: ids = list(range(cnt, cnt + m + 1)); W.append(P)
            else: ids = [ends[0]] + list(range(cnt, cnt + m - 1)) + [ends[1]]; W.append(P[1:-1])
            cnt += len(W[-1]); return ids
        def join(a, b):
            if a[0] == b[0]: tri.extend([(a[1], a[0], b[1]), (a[m], a[m - 1], b[m - 1])])
            for i in range(a[0] == b[0], m - (a[0] == b[0])): Q.append((a[i + 1], a[i], b[i], b[i + 1]))
        k = lt/lv["fin"]; J = side(0.0, -1); prev = [int(x) for x in root]; d = float(np.linalg.norm(J - R, axis=1).mean())
        for a in spread(0, d, 0.35*k, 0.35*k, 0.6*k)[1:]/d:                   # the mount
            P = R + (J - R)*a; P[[0, m], 1] = 0.0; ids = row(P); sym.update((ids[0], ids[m])); join(prev, ids); prev = ids
        foot = prev; rows = []; A = spread(0, lt, 0.35*k, 0.5*k, 1.7*k)[1:]/lt
        for a in A: ids = row(side(a, -1)); join(prev, ids); prev = ids; rows.append(ids)
        for a, low in zip(A[::-1], rows[::-1]): ids = row(side(a, 1), (low[0], low[m])); join(prev, ids); prev = ids
        P = side(0.0, 1); P[:, 1] = 0.0; ids = row(P, (foot[0], foot[m])); sym.update(ids); join(prev, ids)
        return np.concatenate(W)

    @staticmethod
    def _fillet(V, cells, sym, root, weights=(1.0, 0.85, 0.55, 0.25), rounds=14):
        """round the corner between fin and fuselage (the glue fillet, about 2 cells): the nodes up to 3 cells from the fin's root line move
        towards their neighbours' mean; V is changed in place"""
        from scipy.sparse import coo_matrix
        E = np.unique(np.sort(np.array([(c[i], c[(i + 1) % len(c)]) for c in cells for i in range(len(c))]), axis=1), axis=0); n = len(V)
        S = np.zeros(n, bool); S[sorted(sym)] = True
        def mean(e):
            A = coo_matrix((np.ones(2*len(e)), (np.r_[e[:, 0], e[:, 1]], np.r_[e[:, 1], e[:, 0]])), (n, n)).tocsr(); d = np.asarray(A.sum(1)).ravel()
            return A.multiply(1/np.maximum(d, 1)[:, None]).tocsr()
        A, As = mean(E), mean(E[S[E].all(axis=1)]); w = np.zeros(n); ring = np.zeros(n, bool); ring[list(root)] = True; seen = ring.copy()
        for k in weights:
            w[ring] = k; nx = (A @ ring.astype(float) > 0) & ~seen; seen |= nx; ring = nx
        w = 0.5*w[:, None]
        for _ in range(rounds):
            M = A @ V; M[S] = (As @ V)[S]; V += w*(M - V); V[S, 1] = 0.0

    @staticmethod
    def _coarser(f, k):
        """the chord fractions f with the first spacing about k times as wide, fading out over the front third"""
        n = len(f) - 1; i = np.arange(n + 1); g = i + (k - 1)*(1 - np.exp(-i/1.0)); m = n/3
        g = np.where(i < m, g*(1 - (i/m)**2) + i*(i/m)**2, i); g = np.maximum.accumulate(g)
        return np.interp(g, i, f) if k > 1.01 else f

    def _elevon(self, s):
        h = self.h; a = np.clip((s - h["el0"] + self.er)/self.er, 0, 1); b = np.clip((h["el1"] - s)/self.er, 0, 1) if h["el1"] < self.ss[-1] - self.er else 1.0
        return float(min(a, b))

    @staticmethod
    def _deflect(u, lw, hx, d):
        """rotate the part aft of the hinge (chord fraction hx) by d deg, + TE down, smoothly over +-2.5 % chord"""
        x0, c = u[0, 0], u[-1, 0] - u[0, 0]; xh = x0 + hx*c; zh = np.interp(xh, u[:, 0], (u[:, 1] + lw[:, 1])/2)
        out = []
        for q in (u, lw):
            t = np.clip((q[:, 0] - xh)/(0.05*c) + 0.5, 0, 1); a = np.radians(d)*t*t*(3 - 2*t)
            dx, dy = q[:, 0] - xh, q[:, 1] - zh
            out.append(np.c_[xh + dx*np.cos(a) + dy*np.sin(a), zh - dx*np.sin(a) + dy*np.cos(a)])
        return out

    @staticmethod
    def _section(r, base):
        """upper and lower side of a foil_ring (upper TE .. LE .. lower TE, cosine spacing) at the chord fractions base"""
        m = len(r)//2; out = []
        for q in (r[:m + 1][::-1], r[m:]):
            out.append(CubicSpline(np.linspace(0, np.pi, len(q)), q, axis=0)(np.arccos(np.clip(1 - 2*base, -1, 1))))
        return out


def check(V, T, S):
    """closed apart from the symmetry plane, every face wound the same way? -> (number of wrong edges, boundary edges)"""
    D = np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]]); flipped = len(D) - len(np.unique(D, axis=0))
    E = np.sort(np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]]), axis=1)
    u, c = np.unique(E, axis=0, return_counts=True)
    b = u[c == 1]; return int(flipped + (c > 2).sum() + (~(S[b].all(axis=1))).sum()), b
