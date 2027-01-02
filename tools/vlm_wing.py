#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Vortex-lattice analysis of a design (AeroSandbox VortexLatticeMethod, open source, MIT:
https://github.com/peterdsharpe/AeroSandbox), next to the lifting-line estimate of lib/estimate.scad.

Geometry (exported from OpenSCAD): per span station the leading edge, chord, washout (rotation
about the main spar), dihedral (estimate parameter `dihedral`), the blended section and its camber
line and the elevon hinge, over the fuselage and both wing panels. The VLM is inviscid; on top:
  * profile drag: every strip's VLM cl and Re into the station polars (blended like the geometry),
    x cd_rough, the thickness factor of the fuselage sections and of scaled wing sections (root / tip_thickness_scale)
    and the base drag (as the estimate); elevon
    strips x cd(delta)/cd(0) of the deflected-elevon polars
  * pitching moment: the airfoil cm_ac of the design (`airfoils[i][3]`) replaces the thin-airfoil
    moment of the camber line strip by strip; elevon strips: the NeuralFoil cm change of the deflection
  * elevon polars: NeuralFoil (XFOIL surrogate) of the actual elevon sections (5 span stations,
    blended airfoil, thickness taper, hinge line) deflected -20..+20 deg at Re 50k..270k. The VLM gets the
    effective deflection that reproduces the viscous lift change (thin-airfoil theory overestimates it)
  * yaw: Cn_beta + the fuselage side area term of the estimate (a thin surface has none),
    Cn_r + the profile-drag term, Cn_da + the differential profile drag of the deflected elevons
  * induced drag in the Trefftz plane (the near-field VLM drag does not converge on this wing)
Trim: root incidence and symmetric elevon for CL and Cm = 0 about the CG (superposition of unit VLM
solutions, which are linear in alpha, elevon and pitch rate). Stability derivatives in stability axes.
Flight envelope (trimmed, 1 g): stall speed with the trim elevon, elevon trim, L/D and sink over the
speed range, elevon for a 2 g pull-up, aileron for a roll rate pb/2V = 0.07 and the total throw.
Dynamic modes: linearised longitudinal and lateral equations with the inertia of all parts (masses
and positions of lib/estimate.scad, wing parts spread over their span, battery placed for the CG).

Glide modes use the glide path; the lateral modes are also given for level (powered) flight, where
the spiral is less stable.

usage: .venv/bin/python tools/vlm_wing.py [designs/wing1860_fin_motor.scad designs/wing1860_fin_motor_opt.scad ...]
       [--sm 8] (CG at this static margin from the VLM neutral point; default target_sm of the design)
       [--nc 12] chordwise panels  [--ns 48] span stations  [--plot out.png] spanwise cl / loading
"""
import argparse, hashlib, json, os, re, shutil, subprocess, sys
from fwrun import run          # subprocess.run that reports failed commands
import numpy as np
import aerosandbox as asb
import aerosandbox.numpy as anp

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TMP = os.path.join(os.environ.get("TMPDIR", "/tmp"), "vlm"); os.makedirs(TMP, exist_ok=True)
NXC = 41
CLS = [0.36, 0.40, 0.44, 0.48, 0.52, 0.56, 0.60]
G0, RHO = 9.81, 1.225

EXPORT = """
include <{design}>
part = "none";
XC = [for (i = [0:{n}]) 50*(1 - cos(180*i/{n}))];
function stn_w(s, sp) = let(c = chord(s), hx = (hinge_x_mm(s) - xle(s))/c, q = af_seg(s))
  [bw + s, xle(s), c, {tw}(s), [for (x = XC) fc(x, s)/100], hx, on_el(bw + s) ? 1 : on_fp(bw + s) ? 2 : 0, q[0], q[1],
   af_blend(s, function(i) airfoils[i][3]), wing_tf(min(s, S)), sp, [for (x = XC) yu(x, s)/100], [for (x = XC) yl(x, s)/100]];
// fuselage strip: the section cut at the base, camber relative to the X axis in units of the cut chord
function stn_b(y) = let(c = b_c(y), t0 = polar_root[0]/100, cv = b_xtv(y) - b_xle(y), ft = 100*c/cv, q = bt_q(y),
    su = function(x) lerp(lookup(x, BT[q[0]][3]), lookup(x, BT[q[0] + 1][3]), q[1]),
    sl = function(x) lerp(lookup(x, BT[q[0]][4]), lookup(x, BT[q[0] + 1][4]), q[1]))
  [y, b_xle(y), c, 0, [for (x = XC) b_fc(y, ft*x/100)*cv/c/100], 1, 0, 0, 0, b_cm(y), cd_tf(b_tr(y))/cd_tf(t0), 0,
   [for (x = XC) su(ft*x/100)*cv/c/100], [for (x = XC) sl(ft*x/100)*cv/c/100]];
ST = concat([for (j = [0:{nb}]) stn_b(j*bw/{nb})],
            [for (i = [0:{ns}]) let(u = i/{ns}, s = S*(0.6*u + 0.4*sin(90*u))) stn_w(min(s, S), 0)],
            [for (s = concat([for (j = [1:1:NWS - 1]) WSEC[j][0]], [EL_S0 - 3, EL_S0, EL_S1, EL_S1 + 3],
                             flaperon ? [FP_S0, FP_S0 + 3, FP_S1 - 3, FP_S1] : [])) stn_w(s, 1)]);
// winglet surfaces for the VLM (lib/winglet.scad): the twist pivot, the stub end's camber line, and along the path l from
// the tip station S: [l, path point [up, outboard s], bend angle, LE X, chord, twist (-> toe), blend weight to NACA 00xx]
WLL = winglet ? concat([WL_L0/2, WL_L0], [for (k = [1:6]) lerp(WL_L0, WL_L3, k/6)], [WL_L3 + winglet_h/2, WL_L4]) : [];
WLX = winglet ? [WL_FP, [for (x = XC) fc(x, WL_SE)/100], [for (l = WLL) [l, wl_p(l), wl_th(l), wl_xl(l), wl_c(l), wl_tw(l), wl_w(l)]]] : [];
// mass points [weight, x, y, z] per ITEMS entry (wing parts spread over their span by chord)
NI = len(ITEMS);
function wpts(a, b, el) = [for (k = [0:7], sg = [-1, 1]) let(s = a + (b - a)*(k + 0.5)/8)
  [chord(s), el ? hinge_x_mm(s) + 0.4*(xte(s) - hinge_x_mm(s)) : xle(s) + 0.45*chord(s), sg*(bw + s), wing_z]];
function sppts(i) = [for (k = [0:9], sg = [-1, 1]) let(s = -bw + (spar_end_s(i) + bw)*(k + 0.5)/10)
  [1, spar_pt_ac(i, max(0, s))[0], sg*(bw + s), wing_z]];
SVC = servo_mpt();
MP = [for (i = [0:NI - 1]) [ITEMS[i][0],
   i < NWS ? wpts(WSEC[i][0], WSEC[i][1], false)
 : i == NWS ? wpts(EL_S0, EL_S1, true) : i == NWS + 2 ? sppts(0) : i == NWS + 3 ? sppts(1)
 : (i == IT_SERVO[0] || i == IT_SERVO[1]) ? [[1, SVC[0], -SVC[1], wing_z], [1, SVC[0], SVC[1], wing_z]]
 : i == IT_HINGE ? [[1, ITEMS[i][1], -(bw + HINGE_MID_S), wing_z], [1, ITEMS[i][1], bw + HINGE_MID_S, wing_z]]
 : (i == IT_MOTOR[0] || i == IT_MOTOR[1]) ? [[1, ITEMS[i][1], 0, THR_Z]]
 : i == IT_WL ? [[1, WL_CG[0], -(bw + WL_CG[2]), wing_z + WL_CG[1]], [1, WL_CG[0], bw + WL_CG[2], wing_z + WL_CG[1]]]
 : [[1, ITEMS[i][1], 0, wing_z]]]];
echo(str("VLMJSON ", [ST, [for (a = airfoils) a[2]],
  [AREA, MAC, span, bw, AUW, cl_design, NP, CG_TGT, CG_BUILT, target_sm, cd_rough, CD_BASE, NU_AIR, sweep, dihedral,
   main_spar_pos, LL_CLA, LL_E, DE_TRIM, LD_TGT, ST_CLB, ST_CNB, ST_CNB_B, ST_CLP, ST_CLR, ST_CNR, ST_CNP, ST_CLDA,
   ST_CNDA, ST_CN_ROLL, ST_SPIRAL, ST_CMQ, LD_BUILT, DE_BUILT, CL_STALL, ETA_STALL, ll_e_trim(cl_design, CG_TGT),
   MX, M_EMPTY, battery_mass, ST_SIDE, tail_x - X_NOSE, elevon_throw, X_BATT_BUILT, wing_z, EL_S0, EL_S1, VT_S, VT_XAC, VT_ZAC, VT_A, motor ? 1 : 0,
   flaperon ? 1 : 0, FP_S0, FP_S1, winglet ? 1 : 0, FIN_S, FIN_XAC, FIN_ZAC, FIN_A, BAY[0], BAY[1]],
  MP, winglet ? WLX : [],
  v_tail ? [for (k = [0:8]) let(l = k == 0 ? 0 : k == 1 ? VEE_L1 : VEE_L1 + vt_h*sin(90*(k - 1)/7)) [vt_pt([vt_xl(l), 0, l]), vt_c(l), vt_dihedral, vt_inc]] : []]));
"""
SC = ["AREA", "MAC", "span", "bw", "AUW", "cl_design", "NP", "CG_TGT", "CG_BUILT", "target_sm", "cd_rough", "CD_BASE",
      "NU", "sweep", "dihedral", "spar_pos", "LL_CLA", "LL_E", "DE_TRIM", "LD_TGT", "CLB", "CNB", "CNB_B", "CLP", "CLR",
      "CNR", "CNP", "CLDA", "CNDA", "CN_ROLL", "SPIRAL", "CMQ", "LD_BUILT", "DE_BUILT", "CL_STALL", "ETA_STALL", "LL_ETR",
      "MX", "M_EMPTY", "m_batt", "SIDE", "body_len", "throw", "X_BATT_BUILT", "wing_z", "EL_S0", "EL_S1", "FIN_S", "FIN_XAC", "FIN_ZAC", "FIN_A", "motor",
      "flaperon", "FP_S0", "FP_S1", "WL_ON", "FIN_S1", "FIN_XAC1", "FIN_ZAC1", "FIN_A1", "BAY0", "BAY1"]


def export(design, ns=48, loaded=True):
    """loaded: the wing in 1 g flight (twist_fl: the built twist + the design's elastic_twist); False: as built (jig;
    the static-aeroelastic tools add their own elastic deformation)"""
    scad = os.path.join(TMP, re.sub(r"\W", "_", design) + ("" if loaded else "_jig") + f"_{os.getpid()}.scad"); echo = scad[:-5] + ".echo"
    open(scad, "w").write(EXPORT.format(design=os.path.join(ROOT, design), n=NXC - 1, ns=ns, nb=max(4, ns//6),
                                        tw="twist_fl" if loaded else "twist"))
    # the JS engine of the browser designer (web/cli.mjs: the same echo, ~20x faster) when Node.js is installed;
    # FW_ENGINE=openscad forces desktop OpenSCAD
    js = os.environ.get("FW_ENGINE", "js") == "js" and shutil.which("node")
    cmd = ["node", os.path.join(ROOT, "web", "cli.mjs"), scad, "-o", echo] if js else ["openscad", "-o", echo, scad]
    run(cmd, capture_output=True, cwd=ROOT)
    m = re.search(r"VLMJSON (\[.*\])\"", open(echo).read())
    if not m:
        sys.exit(f"export of {design} failed, see {echo}")
    st, pol, sc, mp, wl, vt = json.loads(m.group(1))
    for f in (scad, echo):
        if os.path.exists(f): os.remove(f)
    sc = dict(zip(SC, sc))
    # winglets as VLM surfaces: the equivalent vertical surface of the yaw terms is then the fin alone
    sc["WL"] = wl if sc.get("WL_ON") and wl else None
    sc["VT"] = vt or None                                      # V-tail panel stations [LE point, chord, dihedral, incidence] from the centre out
    if sc["WL"]:
        sc["FIN_S"], sc["FIN_XAC"], sc["FIN_ZAC"], sc["FIN_A"] = sc["FIN_S1"], sc["FIN_XAC1"], sc["FIN_ZAC1"], sc["FIN_A1"]
    if sc["VT"]: sc["FIN_S"] = 0.0                              # a V-tail is in the lattice: no strip terms for it
    # stations: sorted, generic ones near a breakpoint dropped
    sp = [r for r in st if r[11] == 1]
    gap = 0.45*(sc["span"]/2 - sc["bw"])/ns                   # generic stations this close to a breakpoint go
    st = sorted([r for r in st if r[11] == 1 or all(abs(r[0] - q[0]) > gap for q in sp)], key=lambda r: r[0])
    st = [r for i, r in enumerate(st) if i == 0 or r[0] - st[i - 1][0] > 0.05]
    return st, pol, sc, mp


# ---------------------------------------------------------------- polars (as lib/estimate.scad)
def pol_cd(P, re, cl):
    R, CL, CD = P[3], P[4], P[5]
    r = min(max(re, R[0]), R[-1]); j = max(0, min(len(R) - 2, sum(1 for x in R if x <= r) - 1))
    t = (np.log(r) - np.log(R[j]))/(np.log(R[j + 1]) - np.log(R[j]))
    f = lambda k: np.interp(cl, CL, CD[k])
    return (1 - t)*f(j) + t*f(j + 1)


def pol_clmax(P, re):
    return np.interp(re, P[3], P[6])


def sec(pol, i, t, fn, *a):
    return (1 - t)*fn(pol[int(i)], *a) + t*fn(pol[min(int(i) + 1, len(pol) - 1)], *a)


XS = (1 - np.cos(np.linspace(0, np.pi, NXC)))/2


def cm_thin(z):
    """thin-airfoil cm_c/4 of a camber line z(x) on the XC grid (x, z in chord fractions)"""
    th = np.linspace(1e-3, np.pi - 1e-3, 400); xs = (1 - np.cos(th))/2
    dz = np.interp(xs, XS, np.gradient(z, XS))
    A = lambda n: 2/np.pi*np.trapezoid(dz*np.cos(n*th), th)
    return np.pi/4*(A(2) - A(1))


def flap_theta(h):
    return np.arccos(np.clip(1 - 2*h, -1, 1))


def thin_dcl(h):            # lift per rad of flap (thin airfoil): 2 pi tau
    th = flap_theta(h); return 2*np.pi*(1 - (th - np.sin(th))/np.pi)


def thin_dcm(h):            # cm_c/4 per rad of flap (thin airfoil)
    th = flap_theta(h); return -0.5*np.sin(th)*(1 - np.cos(th))


# ---------------------------------------------------------------- elevon polars (NeuralFoil)
DEFL = np.array([-20, -15, -10, -7.5, -5, -2.5, 0, 2.5, 5, 7.5, 10, 15, 20.0])
RES = np.array([50e3, 80e3, 120e3, 180e3, 270e3])
ALPHA = np.arange(-14, 22.01, 0.25)
CLG = np.round(np.arange(-0.6, 1.601, 0.05), 3)
CL_REF = 0.35                                    # section cl (elevon 0) at which the lift / moment change is taken


def deflect(yu, yl, h, d):
    """section coordinates (Selig) with the part aft of x = h rotated by d deg (+ TE down) about the camber point"""
    zc = (np.interp(h, XS, yu) + np.interp(h, XS, yl))/2
    c, s = np.cos(np.radians(d)), np.sin(np.radians(d))
    def rot(x, y):
        a = x > h; x, y = x.copy(), y.copy()
        dx, dy = x[a] - h, y[a] - zc
        x[a], y[a] = h + dx*c + dy*s, zc - dx*s + dy*c
        return x, y
    xu, yu2 = rot(XS, np.array(yu)); xl, yl2 = rot(XS, np.array(yl))
    return np.concatenate([np.stack([xu[::-1], yu2[::-1]], 1), np.stack([xl[1:], yl2[1:]], 1)])


def nf_tables(yu, yl, h):
    """per Re: cd on CLG and cl_max for every deflection; lift / moment change at the cl_ref incidence"""
    out = dict(cd=np.zeros((len(DEFL), len(RES), len(CLG))), clmax=np.zeros((len(DEFL), len(RES))),
               dcl=np.zeros((len(DEFL), len(RES))), dcm=np.zeros((len(DEFL), len(RES))), conf=np.zeros((len(DEFL), len(RES))))
    raw = {}
    for i, d in enumerate(DEFL):
        af = asb.Airfoil(coordinates=deflect(yu, yl, h, d))
        for j, re_ in enumerate(RES):
            a = af.get_aero_from_neuralfoil(alpha=ALPHA, Re=re_, n_crit=9, model_size="xlarge")
            cl, cd, cm = np.asarray(a["CL"]), np.asarray(a["CD"]), np.asarray(a["CM"])
            k1 = int(np.argmax(cl)); k0 = int(np.argmin(cl[:k1 + 1]))
            clb, cdb = cl[k0:k1 + 1], cd[k0:k1 + 1]
            row = [cdb[0] + 0.2*(clb[0] - c)**2 + 0.05*(clb[0] - c) if c < clb[0] else
                   cdb[-1] + 0.5*(c - clb[-1]) + 2*(c - clb[-1])**2 if c > clb[-1] else np.interp(c, clb, cdb) for c in CLG]
            out["cd"][i, j] = row; out["clmax"][i, j] = cl[k1]
            out["conf"][i, j] = float(np.mean(np.asarray(a["analysis_confidence"])[k0:k1 + 1]))
            raw[i, j] = (cl, cm, clb, ALPHA[k0:k1 + 1])
    i0 = int(np.where(DEFL == 0)[0][0])
    for j in range(len(RES)):
        cl0, cm0, clb0, ab0 = raw[i0, j]
        a0 = np.interp(CL_REF, clb0, ab0)
        for i in range(len(DEFL)):
            cl, cm = raw[i, j][0], raw[i, j][1]
            out["dcl"][i, j] = np.interp(a0, ALPHA, cl) - CL_REF
            out["dcm"][i, j] = np.interp(a0, ALPHA, cm) - np.interp(a0, ALPHA, cm0)
    return {k: v.tolist() for k, v in out.items()}


class NoElevons:
    """stands in for ElevonPolars on a free-flying design: no strip has a control surface, nothing can be trimmed"""
    def eff(self, d): return d
    def real(self, de): return de


class ElevonPolars:
    """deflected-section polars of a control surface: flag 1 = elevon strips, 2 = flaperon strips"""
    def __init__(self, st, V, nu, nref=5, flag=1):
        el = [r for r in st if r[6] == flag]
        self.ref = [el[int(round(k))] for k in np.linspace(0, len(el) - 1, nref)]
        key = hashlib.md5(json.dumps([ALPHA[0], ALPHA[-1], list(DEFL), list(RES)] + [[r[0], r[2], r[5], r[12], r[13]] for r in self.ref]).encode()).hexdigest()[:12]
        fn = os.path.join(TMP, f"elevon_{key}.json")
        if os.path.exists(fn):
            T = json.load(open(fn))
        else:
            print(f"  elevon polars: NeuralFoil, {nref} stations x {len(DEFL)} deflections x {len(RES)} Re ...", flush=True)
            T = [nf_tables(r[12], r[13], r[5]) for r in self.ref]
            json.dump(T, open(fn, "w"))
        self.T = [{k: np.array(v) for k, v in t.items()} for t in T]
        self.y = np.array([r[0] for r in self.ref]); self.h = np.array([r[5] for r in self.ref])
        self.c = np.array([r[2] for r in self.ref])
        self.re_cruise = V*self.c/1000/nu
        # viscous / thin-airfoil lift change per station, at the cruise Re, then the chord-weighted mean
        eta = []
        for k, t in enumerate(self.T):
            dcl = np.array([self._re(t["dcl"][i], self.re_cruise[k]) for i in range(len(DEFL))])
            th = thin_dcl(self.h[k])*np.radians(DEFL)
            e = np.where(DEFL != 0, dcl/np.where(DEFL != 0, th, 1), np.nan)
            i0 = int(np.where(DEFL == 0)[0][0]); e[i0] = (e[i0 - 1] + e[i0 + 1])/2
            eta.append(e)
        self.eta_k = np.array(eta)
        self.eta = (self.eta_k*self.c[:, None]).sum(0)/self.c.sum()
        self.eff_grid = np.maximum.accumulate(self.eta*DEFL)    # VLM (thin-airfoil) deflection for each real one
        self.conf = min(float(t["conf"].min()) for t in self.T)

    @staticmethod
    def _re(v, re):
        return np.interp(np.log(re), np.log(RES), v)

    def eff(self, d):            # real -> VLM deflection (deg)
        return np.interp(d, DEFL, self.eff_grid, left=self.eff_grid[0] + (d - DEFL[0])*self.eta[0],
                         right=self.eff_grid[-1] + (d - DEFL[-1])*self.eta[-1])

    def real(self, de):          # VLM -> real deflection (deg)
        return np.interp(de, self.eff_grid, DEFL, left=DEFL[0] + (de - self.eff_grid[0])/self.eta[0],
                         right=DEFL[-1] + (de - self.eff_grid[-1])/self.eta[-1])

    def _d(self, k, key, d, re):
        t = self.T[k][key]; d = np.clip(d, DEFL[0], DEFL[-1])
        return np.interp(d, DEFL, [self._re(t[i], re) for i in range(len(DEFL))])

    def nearest(self, y):
        return int(np.argmin(np.abs(self.y - y)))

    def dcm(self, y, d):
        k = self.nearest(y); return self._d(k, "dcm", d, self.re_cruise[k])

    def cd_ratio(self, y, d, re, cl):
        k = self.nearest(y); t = self.T[k]["cd"]; dd = np.clip(d, DEFL[0], DEFL[-1])
        f = lambda i: self._re([np.interp(cl, CLG, t[i, j]) for j in range(len(RES))], re)
        i0 = int(np.where(DEFL == 0)[0][0])
        return np.interp(dd, DEFL, [f(i) for i in range(len(DEFL))])/f(i0)

    def clmax_ratio(self, y, d, re):
        k = self.nearest(y); i0 = int(np.where(DEFL == 0)[0][0])
        return self._d(k, "clmax", d, re)/self._re(self.T[k]["clmax"][i0], re)


# ---------------------------------------------------------------- geometry
THK = lambda x: 0.10*5*(0.2969*np.sqrt(x) - 0.126*x - 0.3516*x**2 + 0.2843*x**3 - 0.1036*x**4)   # NACA 0010 half


def airfoil(z, hinge, delta):
    """thin-surface airfoil from the camber line with a deflection delta (deg, + TE down) aft of hinge"""
    z = np.array(z, float)
    if delta and hinge < 1:
        zh = np.interp(hinge, XS, z)
        a = XS > hinge
        z[a] = zh + (z[a] - zh)*np.cos(np.radians(delta)) - (XS[a] - hinge)*np.sin(np.radians(delta))
    t = THK(XS)
    up = np.stack([XS[::-1], (z + t)[::-1]], 1); lo = np.stack([XS[1:], (z - t)[1:]], 1)
    return asb.Airfoil(coordinates=np.concatenate([up, lo]))


def airplane(st, sc, d_right=0.0, d_left=0.0, xcg=0.0, df=0.0):
    """full span, xsecs from the left tip to the right tip; d_*: elevon deflection (deg, + TE down); df: symmetric flaperon
    deflection (deg, + TE down);
    origin at the CG (AeroSandbox applies the rotation rates about the origin)"""
    p, bw, dh = sc["spar_pos"]/100, sc["bw"], np.radians(sc["dihedral"])
    xs = []
    for side, d in ((-1, d_left), (1, d_right)):
        rows = st if side > 0 else st[::-1]
        for r in rows:
            if side < 0 and r[0] == 0: continue
            y, xle, c, tw = r[0], r[1], r[2], r[3]
            ws = max(0.0, y - bw)
            xsp = xle + p*c                                   # washout about the main spar
            x0 = xsp - p*c*np.cos(np.radians(tw)); z0 = -p*c*np.sin(np.radians(tw)) + ws*np.tan(dh)
            af = airfoil(r[4], r[5], d if r[6] == 1 else df if r[6] == 2 else 0.0)
            xs.append(asb.WingXSec(xyz_le=[(x0 - xcg)/1000, side*y/1000, z0/1000], chord=c/1000, twist=-tw, airfoil=af))
    ys = [x.xyz_le[1] for x in xs]
    order = np.argsort(ys); xs = [xs[i] for i in order]
    if sc.get("WL"):                                          # winglets: the left one before the left tip, the right one after
        wr = winglet_xsecs(sc, xcg)
        xs = [asb.WingXSec(xyz_le=[q.xyz_le[0], -q.xyz_le[1], q.xyz_le[2]], chord=q.chord, twist=q.twist, airfoil=q.airfoil)
              for q in wr[::-1]] + xs + wr
    wings = [asb.Wing(xsecs=xs, symmetric=False)]
    if sc.get("VT"): wings.append(asb.Wing(xsecs=vtail_xsecs(sc, xcg), symmetric=False))
    return asb.Airplane(wings=wings,
                        s_ref=sc["AREA"]/1e6, c_ref=sc["MAC"]/1000, b_ref=sc["span"]/1000)


def vtail_xsecs(sc, xcg):
    """the V-tail from the left tip over the centre line to the right tip: flat symmetric sections at the panels' incidence, each
    leading edge where lib/vtail.scad has it (z from the wing plane, as the wing's sections)"""
    af = airfoil(np.zeros(NXC), 1.0, 0.0)
    q = lambda P, c, inc, s: asb.WingXSec(xyz_le=[(P[0] - xcg)/1000, s*P[1]/1000, (P[2] - sc["wing_z"])/1000], chord=c/1000, twist=inc, airfoil=af)
    R = [(r[0] if k else [r[0][0], 0.0, r[0][2]], r[1], r[3]) for k, r in enumerate(sc["VT"])]
    return [q(*r, -1) for r in R[:0:-1]] + [q(*r, 1) for r in R]


def winglet_xsecs(sc, xcg):
    """the right winglet's xsecs (stub, bend, winglet) from the export: each section in the plane normal to the path, its LE
    after the twist about the pivot (as the wing's washout about the spar), camber blending to the symmetric section"""
    fp, z_tip, rows = sc["WL"]
    fp = fp/100; bw, S = sc["bw"], rows[0][1][1] - rows[0][0]       # (path point outboard = S + l on the stub)
    dh = np.radians(sc["dihedral"])
    out = []
    for l, P, th, xl, c, tw, w in rows:
        t = np.radians(th)
        n = np.array([-np.sin(t), np.cos(t)])                     # section normal in (Y outboard, Z up)
        xpiv = xl + fp*c
        x0 = xpiv - fp*c*np.cos(np.radians(tw))
        yz = np.array([bw + P[1], P[0] + (P[1])*np.tan(dh)]) - fp*c*np.sin(np.radians(tw))*n
        af = airfoil([(1 - w)*z for z in z_tip], 1.0, 0.0)
        out.append(asb.WingXSec(xyz_le=[(x0 - xcg)/1000, yz[0]/1000, yz[1]/1000], chord=c/1000, twist=-tw, airfoil=af))
    return out


class Model:
    def __init__(self, design, nc, ns=48, flap=True, loaded=True):
        self.design = design
        self.st, self.pol, self.sc, self.mp = export(design, ns, loaded)
        self.nc = nc
        self.cache, self.lins = {}, {}
        sc = self.sc
        self.W = sc["AUW"]/1000*G0
        self.dcm_st = np.array([r[9] - cm_thin(r[4]) for r in self.st])
        self.free = not any(r[6] == 1 for r in self.st)
        self.el = NoElevons() if self.free else ElevonPolars(self.st, self.V(sc["cl_design"]), sc["NU"])
        self.fp = ElevonPolars(self.st, self.V(sc["cl_design"]), sc["NU"], flag=2) if sc.get("flaperon") and flap else None

    def V(self, CL, n=1.0):
        return np.sqrt(2*n*self.W/(RHO*self.sc["AREA"]/1e6*CL))

    def run(self, alpha, d_sym=0.0, d_a=0.0, beta=0.0, ph=0.0, qh=0.0, rh=0.0, xcg=None, df=0.0):
        """one VLM solution; deflections (elevon d_sym, d_a; flaperon df) are VLM (effective) deflections in deg"""
        sc = self.sc; V = 10.0; b = sc["span"]/1000; c = sc["MAC"]/1000
        xcg = xcg or sc["CG_TGT"]
        key = (round(alpha, 6), round(d_sym, 6), round(d_a, 6), beta, ph, qh, rh, round(xcg, 4), round(df, 6))
        if key in self.cache: return self.cache[key]
        ap = airplane(self.st, sc, d_sym - d_a, d_sym + d_a, xcg, df)
        op = asb.OperatingPoint(velocity=V, alpha=alpha, beta=beta, p=ph*2*V/b, q=qh*2*V/c, r=rh*2*V/b)
        vlm = asb.VortexLatticeMethod(ap, op, xyz_ref=[0, 0, 0], spanwise_resolution=1,
                                      chordwise_resolution=self.nc, chordwise_spacing_function=anp.cosspace)
        r = vlm.run()
        na = len(vlm.areas)//self.nc
        nv = 2*(len(sc["VT"]) - 1) if sc.get("VT") else 0             # the V-tail's strips, after the wing's
        nw = len(sc["WL"][2]) if sc.get("WL") else 0               # winglet strips at each end of the strip list
        mn = slice(nw, na - nv - nw)                                    # the wing's own strips (what the strip tools use)
        Fa = vlm.forces_geometry.reshape(na, self.nc, 3).sum(1); F = Fa[mn]
        n = na - nv - 2*nw
        d = vlm.steady_freestream_direction; ez = np.array([0, 0, 1.0])
        ld = ez - ez.dot(d)*d; ld /= np.linalg.norm(ld)
        ctr = vlm.vortex_centers.reshape(na, self.nc, 3).mean(1)[mn]
        A = vlm.areas.reshape(na, self.nc).sum(1)[mn]
        q = 0.5*RHO*V*V
        if nv:                                                     # the tail's lift (of the aircraft's CL) and its highest normal force coefficient
            At = vlm.areas.reshape(na, self.nc).sum(1)[na - nv:]; Ft = Fa[na - nv:]
            r["CL_VT"] = float(Ft.sum(0).dot(ld)/(q*sc["AREA"]/1e6)); r["CN_VT"] = float(np.max(np.linalg.norm(Ft - np.outer(Ft.dot(d), d), axis=1)/(q*At)))
        r["strip_y"] = ctr[:, 1]*1000; r["strip_A"] = A*1e6; r["strip_cl"] = F.dot(ld)/(q*A)
        # strip circulation / V and the Trefftz-plane downwash matrix (planar wake, trailing legs at the strip edges)
        Gf = vlm.vortex_strengths.reshape(na, self.nc).sum(1)/V
        r["G"] = Gf[mn]; r["Gf"] = Gf
        # Trefftz plane over every strip, winglets included (non-planar): the trailing legs at each strip's TE ends as
        # 2D point vortices, the normal wash at its midpoint
        a = vlm.left_vortex_vertices.reshape(na, self.nc, 3)[:, -1, 1:3]; b = vlm.right_vortex_vertices.reshape(na, self.nc, 3)[:, -1, 1:3]
        pm = (a + b)/2; ds = np.linalg.norm(b - a, axis=1); tg = (b - a)/ds[:, None]; nv = np.c_[-tg[:, 1], tg[:, 0]]
        def wash(q):                                               # unit vortex at q -> normal wash at every midpoint
            d = pm[:, None, :] - q[None, :, :]; r2 = (d**2).sum(2)
            return (-d[..., 1]*nv[:, None, 0] + d[..., 0]*nv[:, None, 1])/(2*np.pi*r2)
        r["Wt"] = wash(a) - wash(b)
        r["dy"] = ds
        r["CDI_T"] = np.sum(Gf*(r["Wt"] @ Gf)*ds)/(sc["AREA"]/1e6)
        self.cache[key] = r
        return r

    # ---- linear model about one CG: unit responses to alpha, elevon (VLM deg), pitch rate
    def lin(self, xcg):
        k = round(xcg, 4)
        if k in self.lins: return self.lins[k]
        R0, Ra, Rd, Rq = self.run(2.0, xcg=xcg), self.run(6.0, xcg=xcg), self.run(2.0, 4.0, xcg=xcg), self.run(2.0, qh=0.02, xcg=xcg)
        f = ["CL", "Cm", "strip_cl", "G", "Gf"]
        L = dict(R0=R0, base={x: np.asarray(R0[x]) for x in f},
                 da={x: (np.asarray(Ra[x]) - R0[x])/4 for x in f}, dd={x: (np.asarray(Rd[x]) - R0[x])/4 for x in f},
                 dq={x: (np.asarray(Rq[x]) - R0[x])/0.02 for x in f})
        if self.fp:                                          # flaperon unit response
            Rf = self.run(2.0, xcg=xcg, df=4.0)
            L["df"] = {x: (np.asarray(Rf[x]) - R0[x])/4 for x in f}
        # strip data (geometry only)
        sc, st = self.sc, self.st
        y = np.abs(R0["strip_y"]); Y = np.array([q[0] for q in st])
        i = np.interp(y, Y, [q[7] for q in st]); ii = np.floor(i + 1e-9)
        t = np.where(i - ii > 1e-6, 1.0, np.interp(y, Y, [q[8] for q in st]))
        body = y < sc["bw"]
        L["s"] = dict(y=y, A=R0["strip_A"], c=np.interp(y, Y, [q[2] for q in st]), ii=np.where(body, 0, ii), t=np.where(body, 0, t),
                      kb=np.interp(y, Y, [q[10] for q in st]), dcm=np.interp(y, Y, self.dcm_st),
                      h=np.interp(y, Y, [q[5] for q in st]), side=np.sign(R0["strip_y"]),
                      el=(y >= sc["bw"] + sc["EL_S0"]) & (y <= sc["bw"] + sc["EL_S1"]) & (not self.free),
                      fp=(y >= sc["bw"] + sc.get("FP_S0", 0)) & (y <= sc["bw"] + sc.get("FP_S1", 0)) if sc.get("flaperon") else np.zeros(len(y), bool))
        s = L["s"]; S, M = sc["AREA"], sc["MAC"]
        L["DCM0"] = np.sum(s["dcm"]*s["c"]*s["A"])/(S*M)
        self.lins[k] = L
        return L

    def state(self, L, al, de, qh=0.0, df=0.0):
        X = {x: L["base"][x] + (al - 2.0)*L["da"][x] + de*L["dd"][x] + qh*L["dq"][x] + (df*L["df"][x] if df else 0)
             for x in L["base"]}
        R0 = L["R0"]
        X["CDI"] = float(np.sum(X["Gf"]*(R0["Wt"] @ X["Gf"])*R0["dy"])/(self.sc["AREA"]/1e6))
        return X

    def dcm_el(self, L, d_real, d_vlm, surf="el"):
        """cm correction of the elevon (surf "el") or flaperon ("fp") strips: NeuralFoil cm change - thin-airfoil cm
        change in the VLM"""
        s = L["s"]; e = s[surf]; P = self.el if surf == "el" else self.fp
        if not e.any() or P is None or (surf == "fp" and d_real == 0 and d_vlm == 0): return 0.0
        dc = np.array([P.dcm(y, d_real) for y in s["y"][e]]) - thin_dcm(s["h"][e])*np.radians(d_vlm)
        return float(np.sum(dc*s["c"][e]*s["A"][e])/(self.sc["AREA"]*self.sc["MAC"]))

    def trim(self, CL, xcg, qh=0.0, df_real=0.0):
        """root incidence and elevon for CL and Cm = 0 (flaperon fixed at df_real deg): (alpha, VLM deflection, real
        deflection, state). Superposition of the unit solutions, then two corrections with a direct VLM solution
        (non-linear at high alpha / deflection); the returned state is the direct solution."""
        L = self.lin(xcg); de = 0.0; off = np.zeros(2)
        dfv = float(self.fp.eff(df_real)) if (self.fp and df_real) else 0.0
        dcm_f = self.dcm_el(L, df_real, dfv, "fp") if dfv else 0.0
        J = np.array([[L["da"]["CL"], L["dd"]["CL"]], [L["da"]["Cm"], L["dd"]["Cm"]]])
        for k in range(3):
            for _ in range(8):
                X0 = self.state(L, 2.0, 0.0, qh, dfv)
                dcm = L["DCM0"] + self.dcm_el(L, self.el.real(de), de) + dcm_f
                x = np.linalg.solve(J, [CL - X0["CL"] - off[0], -dcm - X0["Cm"] - off[1]])
                al, de_n = 2.0 + x[0], x[1]
                if abs(de_n - de) < 1e-4: de = de_n; break
                de = de_n
            R = self.run(al, de, qh=qh, xcg=xcg, df=dfv); X = self.state(L, al, de, qh, dfv)
            off = off + np.array([R["CL"] - X["CL"], R["Cm"] - X["Cm"]])
            if abs(R["CL"] - CL) < 1e-3 and abs(R["Cm"] + dcm) < 2e-4: break
        X = dict(CL=float(R["CL"]), Cm=float(R["Cm"]), strip_cl=R["strip_cl"], G=R["G"], CDI=float(R["CDI_T"]))
        return al, de, float(self.el.real(de)), X

    def strips(self, L, X, V, d_real, d_a=0.0, df_real=0.0):
        """profile drag (elevon strips with the deflected polars), cl / cl_max per strip"""
        sc = self.sc; s = L["s"]; cl = X["strip_cl"]
        re = V*s["c"]/1000/sc["NU"]
        cd = np.array([s["kb"][k]*sec(self.pol, s["ii"][k], s["t"][k], pol_cd, re[k], cl[k]) for k in range(len(cl))])
        clmax = np.array([sec(self.pol, s["ii"][k], s["t"][k], pol_clmax, re[k]) for k in range(len(cl))])
        for k in np.where(s["el"])[0]:
            d = d_real - s["side"][k]*d_a                      # right elevon d - da, left d + da
            cd[k] *= self.el.cd_ratio(s["y"][k], d, re[k], cl[k])
            clmax[k] *= self.el.clmax_ratio(s["y"][k], d, re[k])
        if self.fp and df_real:
            for k in np.where(s["fp"])[0]:
                cd[k] *= self.fp.cd_ratio(s["y"][k], df_real, re[k], cl[k])
                clmax[k] *= self.fp.clmax_ratio(s["y"][k], df_real, re[k])
        S, b = sc["AREA"], sc["span"]
        return dict(cd=cd, clmax=clmax, re=re, CDP=sc["cd_rough"]*np.sum(cd*s["A"])/S,
                    CN_P=sc["cd_rough"]*np.sum(cd*s["A"]*s["y"]*s["side"])/(S*b),      # yaw from profile drag (+ nose right)
                    CNR_P=-sc["cd_rough"]*np.sum(cd*s["A"]*s["y"]**2)*4/(S*b*b))

    def perf(self, CL, xcg, V=None, n=1.0, qh=0.0, df=0.0):
        V = V or self.V(CL, n)
        al, de, dr, X = self.trim(CL, xcg, qh, df)
        L = self.lin(xcg); s = self.strips(L, X, V, dr, df_real=df)
        CD = X["CDI"] + s["CDP"] + self.sc["CD_BASE"]
        AR = self.sc["span"]**2/self.sc["AREA"]
        return dict(CL=float(X["CL"]), alpha=al, de=dr, de_vlm=de, CDI=X["CDI"], CDP=s["CDP"], CD=CD, LD=X["CL"]/CD,
                    e=X["CL"]**2/(np.pi*AR*X["CDI"]), X=X, s=s, L=L, V=V, stall=float(np.max(X["strip_cl"]/s["clmax"])),
                    eta_st=float(L["s"]["y"][np.argmax(X["strip_cl"]/s["clmax"])]/(self.sc["span"]/2)))

    def np_x(self, xcg):
        L = self.lin(xcg)
        return xcg - L["da"]["Cm"]/L["da"]["CL"]*self.sc["MAC"], L["da"]["CL"]*180/np.pi

    def e_untrimmed(self, CL, xcg):
        L = self.lin(xcg); al = 2.0 + (CL - L["base"]["CL"])/L["da"]["CL"]
        X = self.state(L, al, 0.0)
        return X["CL"]**2/(np.pi*self.sc["span"]**2/self.sc["AREA"]*X["CDI"])


def derivs(m, CL, xcg):
    """stability-axis derivatives (as the estimate): AeroSandbox gives body-axis rates and moments.
    Elevon derivatives per rad of real deflection (viscous effectiveness of the elevon polars)."""
    al, de, dr, X0 = m.trim(CL, xcg)
    ca, sa = np.cos(np.radians(al)), np.sin(np.radians(al))
    h, hb, hd = 0.02, 1.0, 2.0
    run = lambda **k: m.run(al, de, xcg=xcg, **k)
    R0 = run()
    st = lambda R: (R["Cl"]*ca + R["Cn"]*sa, -R["Cl"]*sa + R["Cn"]*ca)           # (Cl, Cn) stability axes
    d = lambda R, k, dx: (st(R)[k] - st(R0)[k])/dx
    Rb, Rda = run(beta=hb), run(d_a=hd)
    Rp, Rr = run(ph=h*ca, rh=h*sa), run(ph=-h*sa, rh=h*ca)                         # p_s, r_s
    L = m.lin(xcg); V = m.V(CL)
    s = m.strips(L, X0, V, dr)
    # elevon: real aileron deflection for the VLM step hd, profile-drag yaw of +-2 deg real aileron
    k_a = (m.el.real(de + hd) - m.el.real(de - hd))/(2*hd)        # real deg per VLM deg
    ds = [m.strips(L, X0, V, dr, d_a=x)["CN_P"] for x in (-2.0, 2.0)]
    D = dict(CLB=d(Rb, 0, np.radians(hb)), CNB_W=d(Rb, 1, np.radians(hb)), CLP=d(Rp, 0, h), CNP=d(Rp, 1, h),
             CLR=d(Rr, 0, h), CNR_I=d(Rr, 1, h), CMQ=float(L["dq"]["Cm"]), CLQ=float(L["dq"]["CL"]),
             CLDA=d(Rda, 0, np.radians(hd))/k_a, CLDA_V=d(Rda, 0, np.radians(hd)), CNDA_I=d(Rda, 1, np.radians(hd))/k_a,
             CNDA_P=(ds[1] - ds[0])/np.radians(4.0),
             CYB=(Rb["CY"] - R0["CY"])/np.radians(hb), CYP=(Rp["CY"] - R0["CY"])/h, CYR=(Rr["CY"] - R0["CY"])/h,
             alpha=al, de=dr)
    return complete(m, D, xcg, s)


def complete(m, D, xcg, s):
    """add the fuselage, the vertical surfaces and the profile-drag yaw terms to the wing's inviscid derivatives D
    (stability axes; also used with AVL's wing derivatives by tools/avl_check.py)"""
    # fuselage side force: low-aspect-ratio plate of the side area
    sc = m.sc; Lb = sc["body_len"]
    D["CYB_B"] = -np.pi/2*(sc["SIDE"]/Lb**2)*sc["SIDE"]/sc["AREA"]
    D["CYB"] += D["CYB_B"]
    # vertical surfaces (pod fin and / or winglets, as one equivalent surface: VT_* of lib/estimate.scad exported as
    # FIN_*): isolated-surface strip terms about the CG (sidewash factor 1); their profile drag is in CD_BASE
    Sf, lf, zf, af = sc["FIN_S"], sc["FIN_XAC"] - xcg, sc["FIN_ZAC"] - sc["wing_z"], sc["FIN_A"]
    S, b = sc["AREA"], sc["span"]
    D["CNB_F"] = af*Sf*lf/(S*b)
    D["CYB"] += -af*Sf/S
    D["CYR"] += 2*af*Sf*lf/(S*b)
    D["CLB"] += -af*Sf*zf/(S*b)
    D["CLR"] += 2*af*Sf*lf*zf/(S*b*b)
    D["CNR_F"] = -2*af*Sf*lf*lf/(S*b*b)
    D["CNDA"] = D["CNDA_I"] + D["CNDA_P"]
    D["CNB"] = D["CNB_W"] + sc["CNB_B"] + D["CNB_F"]
    D["CNR"] = D["CNR_I"] + s["CNR_P"] + D["CNR_F"]
    D["PHAT"] = -D["CLDA"]/D["CLP"]
    D["CN_ROLL"] = D["CNDA"] + D["CNP"]*D["PHAT"]
    D["SPIRAL"] = D["CLB"]*D["CNR"] - D["CNB"]*D["CLR"]
    return D


def stall_untrimmed(m, xcg):
    """elevon 0 (as the estimate): lowest CL at which a strip reaches cl_max, and its eta"""
    L = m.lin(xcg)
    for CL in np.arange(0.3, 1.6, 0.02):
        al = 2.0 + (CL - L["base"]["CL"])/L["da"]["CL"]
        X = m.state(L, al, 0.0); s = m.strips(L, X, m.V(CL), 0.0)
        k = X["strip_cl"]/s["clmax"]
        if k.max() >= 1:
            return CL, L["s"]["y"][int(np.argmax(k))]/(m.sc["span"]/2)
    return 1.6, float("nan")


# ---------------------------------------------------------------- flight envelope / elevon range
def el_limit(sc):
    """the elevon deflection the trim may use (deg): the mechanical throw, at most the range of the elevon polars"""
    return min(float(sc["throw"]), float(DEFL[-1]))


def flies(P, CL, lim):
    """what keeps the wing from flying the trimmed state P at CL: "" (nothing), "stall" (a strip at its cl_max) or "elevon"
    (more than +-lim deg, or no trim at all: the solution did not converge and its figures mean nothing)"""
    if not (np.isfinite(P["de"]) and abs(P["CL"] - CL) < 0.01 and abs(P["de"]) <= lim and abs(P["alpha"]) < 30): return "elevon"
    return "" if P["stall"] < 1 else "stall"


def highest_cl(check, lo=0.1, hi=1.6, step=0.05):
    """the highest CL up to which check(CL) finds nothing in the way, and what ends it: a scan upward (beyond the first limit the
    linear trim diverges and may look sound again), then a bisection"""
    gov = check(lo)
    if gov: return lo, gov
    while True:
        if lo + step > hi: return lo, ""
        gov = check(lo + step)
        if gov: break
        lo += step
    top = lo + step
    while top - lo > 0.004:
        mid = (lo + top)/2; g = check(mid)
        if g: top, gov = mid, g
        else: lo = mid
    return lo, gov


def trimmed_limit(m, xcg):
    """the highest CL the wing flies trimmed in 1 g flight, and what ends it"""
    lim = el_limit(m.sc)
    return highest_cl(lambda CL: flies(m.perf(CL, xcg), CL, lim))


def envelope(m, xcg, D):
    sc = m.sc; lim = el_limit(sc)
    clmax, gov = trimmed_limit(m, xcg)                     # trimmed stall, or the elevon's end before it
    vs = m.V(clmax)
    Vs = sorted(set([round(vs, 1), round(1.15*vs, 1), round(1.3*vs, 1)] + [v for v in [10, 12, 14, 17, 20, 25] if v > 1.3*vs]))
    rows = []
    c, b = sc["MAC"]/1000, sc["span"]/1000
    for V in Vs:
        CL = min(clmax, 2*m.W/(RHO*V*V*sc["AREA"]/1e6))    # (the first speed is rounded)
        P = m.perf(CL, xcg, V=V)
        # 2 g pull-up at the same speed: CL x 2 and the pitch rate g/V
        P2 = m.perf(2*CL, xcg, V=V, n=2, qh=G0/V*c/(2*V))
        # aileron (real, about the trim) for pb/2V = 0.07, and the roll rate at +-10 deg
        def phat(da):                                     # steady roll rate pb/2V for a real aileron da about the trim
            dv = (m.el.eff(P["de"] + da) - m.el.eff(P["de"] - da))/2
            return -D["CLDA_V"]*np.radians(dv)/D["CLP"]
        das = np.linspace(0, 25, 51); ph = np.array([phat(x) for x in das])
        da07 = float(np.interp(0.07, ph, das)) if ph[-1] >= 0.07 else float("nan")
        why2 = flies(P2, 2*CL, lim)
        if why2 and 2*CL > clmax: why2 = gov or why2                 # (what comes first on the way up to that CL)
        rows.append(dict(V=V, CL=CL, alpha=P["alpha"], de=P["de"], LD=P["LD"], sink=V/P["LD"],
                         de2=float("nan") if why2 else P2["de"], why2=why2, da07=da07,
                         pmax=np.degrees(phat(10.0)*2*V/b), stall=P["stall"]))
    return vs, clmax, rows


# ---------------------------------------------------------------- dynamic modes
def inertia(m, xcg, alpha):
    """mass [kg], CG z, inertia [kg m^2] in stability axes (Ixx, Iyy, Izz, Ixz) with the battery placed for xcg"""
    sc = m.sc
    pts = []
    for mass, P in m.mp:
        w = np.array([p[0] for p in P], float); w = w/w.sum()*mass
        pts += [[wi, p[1], p[2], p[3]] for wi, p in zip(w, P)]
    xb = (xcg*sc["AUW"] - sc["MX"])/sc["m_batt"]
    pts.append([sc["m_batt"], xb, 0, sc["wing_z"]])
    P = np.array(pts); M = P[:, 0].sum()
    xc, zc = (P[:, 0]*P[:, 1]).sum()/M, (P[:, 0]*P[:, 3]).sum()/M
    xb_, yb_, zb_ = -(P[:, 1] - xc)/1000, P[:, 2]/1000, -(P[:, 3] - zc)/1000       # body axes (x fwd, z down)
    a = np.radians(alpha)
    xs, zs = xb_*np.cos(a) + zb_*np.sin(a), -xb_*np.sin(a) + zb_*np.cos(a)       # stability axes
    mk = P[:, 0]/1000
    I = dict(m=M/1000, xcg=xc, xb=xb, Ixx=np.sum(mk*(yb_**2 + zs**2)), Iyy=np.sum(mk*(xs**2 + zs**2)),
             Izz=np.sum(mk*(xs**2 + yb_**2)), Ixz=np.sum(mk*xs*zs))
    return I


def modes(m, xcg, CL, D, level=False):
    sc = m.sc; P = m.perf(CL, xcg); V = P["V"]
    I = inertia(m, xcg, P["alpha"])
    S, c, b = sc["AREA"]/1e6, sc["MAC"]/1000, sc["span"]/1000
    q = 0.5*RHO*V*V; mass = I["m"]
    L = m.lin(xcg)
    CLa = float(L["da"]["CL"])*180/np.pi; Cma = float(L["da"]["Cm"])*180/np.pi
    Pp, Pm = m.perf(CL + 0.02, xcg), m.perf(CL - 0.02, xcg)
    CDa = (Pp["CD"] - Pm["CD"])/0.04*CLa
    CD = P["CD"]; th0 = 0.0 if level else -np.arctan(CD/CL)
    # longitudinal [u, alpha, q, theta]
    Xu, Xa = -RHO*V*S*CD/mass, q*S*(CL - CDa)/mass
    Zu, Za, Zq = -RHO*V*S*CL/mass, -q*S*(CLa + CD)/mass, -q*S*c*D["CLQ"]/(2*V*mass)
    Ma, Mq = q*S*c*Cma/I["Iyy"], q*S*c*c*D["CMQ"]/(2*V*I["Iyy"])
    Alon = np.array([[Xu, Xa, 0, -G0*np.cos(th0)],
                     [Zu/V, Za/V, 1 + Zq/V, -G0*np.sin(th0)/V],
                     [0, Ma, Mq, 0],
                     [0, 0, 1, 0]])
    # lateral [beta, p, r, phi]
    Yb, Yp, Yr = q*S*D["CYB"]/mass, q*S*b*D["CYP"]/(2*V*mass), q*S*b*D["CYR"]/(2*V*mass)
    LN = np.array([[q*S*b*D["CLB"], q*S*b*b*D["CLP"]/(2*V), q*S*b*b*D["CLR"]/(2*V)],
                   [q*S*b*D["CNB"], q*S*b*b*D["CNP"]/(2*V), q*S*b*b*D["CNR"]/(2*V)]])
    Iinv = np.linalg.inv(np.array([[I["Ixx"], -I["Ixz"]], [-I["Ixz"], I["Izz"]]]))
    lp, np_ = Iinv @ LN
    Alat = np.array([[Yb/V, Yp/V, Yr/V - 1, G0*np.cos(th0)/V],
                     [lp[0], lp[1], lp[2], 0],
                     [np_[0], np_[1], np_[2], 0],
                     [0, 1, np.tan(th0), 0]])
    def classify(ev, names_c, names_r):
        out = []
        cpx = sorted([e for e in ev if e.imag > 1e-6], key=lambda e: abs(e))
        rl = sorted([e.real for e in ev if abs(e.imag) <= 1e-6])
        for nm, e in zip(names_c(len(cpx)), cpx):
            wn = abs(e); out.append((nm, e, wn, -e.real/wn, 2*np.pi/e.imag))
        for nm, e in zip(names_r(rl), rl):
            out.append((nm, complex(e, 0), abs(e), None, None))
        return out
    lon = classify(np.linalg.eigvals(Alon), lambda n: ["phugoid", "short period"][:n] if n == 2 else ["phugoid"],
                   lambda r: (["pitch (fast)", "pitch (slow)", "phugoid (fast)", "phugoid (slow)"] if len(r) == 4 else
                              ["short period (fast)", "short period (slow)"]))
    lat = classify(np.linalg.eigvals(Alat), lambda n: ["Dutch roll"],
                   lambda r: ["roll", "spiral"] if len(r) == 2 else ["roll", "spiral", "?", "?"][:len(r)])
    return dict(V=V, I=I, lon=lon, lat=lat, P=P)


def fmt_mode(nm, e, wn, z, T):
    if z is None:
        t = np.log(2)/abs(e.real)
        return f"  {nm:22} {e.real:+8.3f}          {'time to double' if e.real > 0 else 'time to half':>15} {t:6.2f} s"
    return (f"  {nm:22} {e.real:+8.3f} {e.imag:+7.3f}i  wn {wn:6.2f} rad/s  zeta {z:+6.3f}  period {T:6.2f} s"
            f"  {'t_half' if e.real < 0 else 't_double'} {np.log(2)/abs(e.real):6.2f} s")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("designs", nargs="*", default=["designs/wing1860_fin_motor.scad", "designs/wing1860_fin_motor_opt.scad"])
    ap.add_argument("--sm", type=float, default=None)
    ap.add_argument("--nc", type=int, default=12)
    ap.add_argument("--ns", type=int, default=48)
    ap.add_argument("--plot", default=None)
    ap.add_argument("--no-flap", action="store_true", help="skip the flaperon polars and study (flaperons fixed at 0)")
    a = ap.parse_args()
    import design_io; [design_io.need_controls(d) for d in a.designs]  # noqa: E702
    plots = []
    for d in a.designs:
        m = Model(d, a.nc, a.ns, flap=not a.no_flap); sc = m.sc
        sm = a.sm if a.sm is not None else sc["target_sm"]
        xnp, cla = m.np_x(sc["CG_TGT"])
        xnp, cla = m.np_x(xnp - sm/100*sc["MAC"])                # neutral point about a nearby reference
        cg = xnp - sm/100*sc["MAC"]
        P = m.perf(sc["cl_design"], cg)
        best = max((m.perf(c, cg) for c in CLS), key=lambda p: p["LD"] if abs(p["de"]) <= 6 else -1)
        Pb = m.perf(sc["cl_design"], sc["CG_BUILT"])
        D = derivs(m, sc["cl_design"], cg)
        e0 = m.e_untrimmed(sc["cl_design"], cg)
        cst, est = stall_untrimmed(m, cg)
        plots.append((d, P, sc))
        print(f"\n=== {d}: {len(m.st)} stations/side, {a.nc} chordwise panels "
              f"({2*(len(m.st) - 1)*a.nc} panels), V {m.V(sc['cl_design']):.2f} m/s at CL {sc['cl_design']}")
        llsm = (sc["NP"] - sc["CG_TGT"])/sc["MAC"]*100
        T = [("neutral point X (mm)", f"{sc['NP']:.1f}", f"{xnp:.1f}"),
             ("lift slope CL_alpha (/rad)", f"{sc['LL_CLA']:.3f}", f"{cla:.3f}"),
             (f"CG for SM {sm:g} % (mm)", f"{sc['CG_TGT']:.1f}", f"{cg:.1f}"),
             (f"span efficiency e, elevon 0 (CL {sc['cl_design']})", f"{sc['LL_E']:.3f}", f"{e0:.3f}"),
             (f"span efficiency e, trimmed at the CG", f"{sc['LL_ETR']:.3f}", f"{P['e']:.3f}"),
             ("elevon trim (deg, + TE down)", f"{sc['DE_TRIM']:+.2f}", f"{P['de']:+.2f}"),
             ("CDi Trefftz / CDp incl. base", "", f"{P['CDI']:.4f} / {P['CDP'] + sc['CD_BASE']:.4f}"),
             (f"trimmed L/D at CL {sc['cl_design']}", f"{sc['LD_TGT']:.2f}", f"{P['LD']:.2f}"),
             ("best trimmed L/D (CL)", "", f"{best['LD']:.2f} ({best['CL']:.2f}, trim {best['de']:+.1f})"),
             ("as built: SM % / trim / L/D", f"{(sc['NP'] - sc['CG_BUILT'])/sc['MAC']*100:.1f} / {sc['DE_BUILT']:+.2f} / {sc['LD_BUILT']:.2f}",
              f"{(xnp - sc['CG_BUILT'])/sc['MAC']*100:.1f} / {Pb['de']:+.2f} / {Pb['LD']:.2f}"),
             ("Cl_beta roll (/rad, - stable)", f"{sc['CLB']:.4f}", f"{D['CLB']:.4f}"),
             ("Cl_p roll damping", f"{sc['CLP']:.4f}", f"{D['CLP']:.4f}"),
             ("Cl_r", f"{sc['CLR']:.4f}", f"{D['CLR']:.4f}"),
             ("Cn_beta yaw (+ stable; wing+body+fin)", f"{sc['CNB']:.4f}", f"{D['CNB']:.4f} ({D['CNB_W']:+.4f} wing, {D['CNB_F']:+.4f} fin)"),
             ("Cn_r yaw damping", f"{sc['CNR']:.4f}", f"{D['CNR']:.4f}"),
             ("Cn_p", f"{sc['CNP']:.4f}", f"{D['CNP']:.4f}"),
             ("Cl_da elevon roll (/rad)", f"{sc['CLDA']:.4f}", f"{D['CLDA']:.4f}"),
             ("Cn_da elevon yaw (/rad; induced + drag)", f"{sc['CNDA']:.4f}", f"{D['CNDA']:.4f} ({D['CNDA_I']:+.4f} {D['CNDA_P']:+.4f})"),
             ("yaw in a steady roll (+ proverse)", f"{sc['CN_ROLL']:.4f}", f"{D['CN_ROLL']:.4f}"),
             ("spiral Clb*Cnr - Cnb*Clr (x1e6, + stable)", f"{sc['SPIRAL']*1e6:.1f}", f"{D['SPIRAL']*1e6:.1f}"),
             ("Cm_q pitch damping", f"{sc['CMQ']:.3f}", f"{D['CMQ']:.3f}"),
             ("stall: CL / eta (elevon 0)", f"{sc['CL_STALL']:.2f} / {sc['ETA_STALL']:.2f}", f"{cst:.2f} / {est:.2f}")]
        print(f"{'':46}{'lifting line':>22}{'VLM':>28}")
        for n, l, v in T:
            print(f"{n:46}{l:>22}{v:>28}")
        print(f"(lifting line at its own NP: SM {llsm:.1f} %; VLM CG placed for SM {sm:g} % on the VLM NP)")

        # ---- elevon polars
        E = m.el
        print(f"\nelevon polars (NeuralFoil, sections at eta {', '.join(f'{y/(sc['span']/2):.2f}' for y in E.y)}, hinge at "
              f"{', '.join(f'{h*100:.0f}' for h in E.h)} % chord; min. confidence {E.conf:.2f}); at the cruise Re, section cl {CL_REF}:")
        print(f"  {'deflection':>10}" + "".join(f"{x:+7.1f}" for x in DEFL))
        k = len(E.ref)//2; re = E.re_cruise[k]
        print(f"  {'dcl':>10}" + "".join(f"{E._d(k, 'dcl', x, re):+7.3f}" for x in DEFL) + "   (mid station)")
        print(f"  {'thin':>10}" + "".join(f"{thin_dcl(E.h[k])*np.radians(x):+7.3f}" for x in DEFL))
        print(f"  {'eta':>10}" + "".join(f"{x:7.2f}" for x in E.eta) + "   (viscous / thin airfoil, mean)")
        print(f"  {'dcm':>10}" + "".join(f"{E._d(k, 'dcm', x, re):+7.3f}" for x in DEFL))
        print(f"  {'cd/cd0':>10}" + "".join(f"{E.cd_ratio(E.y[k], x, re, 0.4):7.2f}" for x in DEFL) + "   (at cl 0.4)")
        print(f"  {'clmax/0':>10}" + "".join(f"{E.clmax_ratio(E.y[k], x, re):7.2f}" for x in DEFL))

        # ---- flight envelope and elevon range
        for lbl, x in ((f"CG for SM {sm:g} %", cg), (f"as built (SM {(xnp - sc['CG_BUILT'])/sc['MAC']*100:.1f} %)", sc["CG_BUILT"])):
            vs, clm, rows = envelope(m, x, D)
            by_el = trimmed_limit(m, x)[1] == "elevon"
            print(f"\nflight envelope, {lbl}, CG X {x:.1f}: trimmed stall CL {clm:.2f} -> {vs:.1f} m/s"
                  + (f" (elevon limited: the up-elevon ends at {el_limit(sc):g} deg before the wing stalls)" if by_el else ""))
            print(f"  {'V m/s':>6}{'CL':>6}{'alpha':>7}{'trim':>7}{'L/D':>7}{'sink':>7}{'2g pull':>9}{'ail pb/2V .07':>15}{'max |d|':>9}{'roll@10':>9}")
            amax = []
            for r in rows:
                tot = np.nanmax([abs(r["de"]) + r["da07"], abs(r["de2"])])
                amax.append(tot)
                d2 = f"{r['de2']:+9.1f}" if np.isfinite(r["de2"]) else f"{r['why2']:>9}"
                print(f"  {r['V']:6.1f}{r['CL']:6.2f}{r['alpha']:7.1f} {r['de']:+6.1f} {r['LD']:6.1f} {r['sink']:6.2f} "
                      f"{d2.strip():>8}{r['da07']:15.1f}{tot:9.1f}{r['pmax']:9.0f}")
            de_all = [r["de"] for r in rows] + [r["de2"] for r in rows if np.isfinite(r["de2"])]
            print(f"  elevator (trim + 2 g) {min(de_all):+.1f} .. {max(de_all):+.1f} deg; aileron for pb/2V 0.07 up to "
                  f"{np.nanmax([r['da07'] for r in rows]):.1f} deg; total up to {np.nanmax(amax):.1f} deg "
                  f"(mechanical throw +-{sc['throw']:g}, polars +-{DEFL[-1]:g}); roll@10 in deg/s; sink in m/s")

        # ---- flaperons as camber flaps: trimmed L/D over CL for each setting, the best setting per CL
        if m.fp:
            FD = [-6, -4, -2, 0, 2, 4, 6, 8, 10]
            CLF = [0.15, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9]
            print(f"\nflaperons (camber flaps, both sides together; s {sc['FP_S0']:.0f} .. {sc['FP_S1']:.0f}): trimmed L/D at the CG for SM {sm:g} %"
                  f" (elevon trims; '-' = elevon beyond +-10 deg or a strip stalls)")
            print(f"  {'CL':>5}{'V m/s':>7}" + "".join(f"{d:+7.0f}" for d in FD) + f"{'best':>7}{'L/D':>7}{'gain':>7}{'trim':>7}")
            best_rows = []
            for c in CLF:
                row = []
                for d in FD:
                    try:
                        q = m.perf(c, cg, df=d)
                        row.append(q if abs(q["de"]) <= 10 and q["stall"] < 1 else None)
                    except Exception:
                        row.append(None)
                ok = [(d, q) for d, q in zip(FD, row) if q]
                b = max(ok, key=lambda t: t[1]["LD"]) if ok else (None, None)
                z = row[FD.index(0)]
                best_rows.append((c, b[0], b[1]["LD"] if b[1] else np.nan, z["LD"] if z else np.nan))
                print(f"  {c:5.2f}{m.V(c):7.1f}" + "".join(f"{q['LD']:7.2f}" if q else f"{'-':>7}" for q in row)
                      + (f"{b[0]:+7.0f}{b[1]['LD']:7.2f}{(b[1]['LD']/z['LD'] - 1)*100 if z else np.nan:+6.1f}%{b[1]['de']:+7.1f}" if b[1] else ""))
            ok = [r for r in best_rows if np.isfinite(r[2])]
            if ok:
                top = max(ok, key=lambda r: r[2])
                print(f"  best trimmed L/D {top[2]:.2f} at CL {top[0]:.2f} with the flaperons at {top[1]:+.0f} deg "
                      f"(flaperons 0: best {np.nanmax([r[3] for r in best_rows]):.2f}); speed range: reflex (-) fast, camber (+) slow / thermals")

        # ---- dynamic modes
        for lbl, x, CLm in ((f"SM {sm:g} %", cg, sc["cl_design"]), (f"SM {sm:g} %", cg, 0.20), (f"SM {sm:g} %", cg, 0.70),
                            ("as built", sc["CG_BUILT"], sc["cl_design"])):
            Dm = derivs(m, CLm, x)
            M = modes(m, x, CLm, Dm); I = M["I"]
            print(f"\ndynamic modes, {lbl}, CL {CLm:.2f} ({M['V']:.1f} m/s): mass {I['m']*1000:.0f} g, battery X {I['xb']:.0f}, "
                  f"Ixx {I['Ixx']*1e3:.1f}, Iyy {I['Iyy']*1e3:.1f}, Izz {I['Izz']*1e3:.1f}, Ixz {I['Ixz']*1e3:+.2f} g m^2")
            for t in M["lon"] + M["lat"]:
                print(fmt_mode(*t))
            Ml = {t[0]: t for t in modes(m, x, CLm, Dm, level=True)["lat"]}
            sp, dr = Ml.get("spiral"), Ml.get("Dutch roll")
            if sp and dr and sc.get("motor", 1):           # (a glider has no level flight)
                print(f"  level flight (powered): spiral {'time to double' if sp[1].real > 0 else 'time to half'} "
                      f"{np.log(2)/abs(sp[1].real):.1f} s, Dutch roll zeta {dr[3]:+.3f}")
        print("  guide (MIL-F-8785C level 1, indicative for models): short period zeta 0.35..1.3; phugoid zeta > 0.04; "
              "Dutch roll zeta > 0.08, wn > 0.4; roll time constant < 1.4 s; spiral time to double > 12 s")
    if a.plot:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(11, 4))
        for d, P, sc in plots:
            X, s, L = P["X"], P["s"], P["L"]; y = L["R0"]["strip_y"]; k = y > 0; o = np.argsort(y[k])
            eta = y[k][o]/(sc["span"]/2)
            ax[0].plot(eta, X["strip_cl"][k][o], label=os.path.basename(d))
            ax[1].plot(eta, (X["strip_cl"]*L["s"]["c"])[k][o]/(sc["cl_design"]*sc["MAC"]), label=os.path.basename(d))
        e = np.linspace(0, 1, 200); bell = (1 - e*e)**1.5
        bell *= np.trapezoid(ax[1].lines[0].get_ydata(), ax[1].lines[0].get_xdata())/np.trapezoid(bell, e)
        ax[1].plot(e, bell, "k:", label="Prandtl bell, same lift")
        ax[0].set(xlabel="eta", ylabel="cl (trimmed)", title="section lift coefficient")
        ax[1].set(xlabel="eta", ylabel="cl c / (CL MAC)", title="span loading")
        for x in ax: x.grid(alpha=.3); x.legend()
        fig.tight_layout(); fig.savefig(a.plot, dpi=110)
        print(f"plot -> {a.plot}")


if __name__ == "__main__":
    main()
