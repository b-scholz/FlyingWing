#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
# The default lattice is a port of parts of AVL 3.40 (amake.f, aero.f, sgutil.f: geometry, chordwise spacing, normals,
# forces), Copyright (C) 2002 Mark Drela, Harold Youngren, GNU GPL version 2 or later.
"""Lateral (sideslip / roll-rate / yaw-rate / aileron) wing derivatives from our own vortex lattice, so the Dutch roll
is judged without AVL (tools/optimize_vlm.py --dr-model py, tools/vlm_eval.py --lat).

Why not the AeroSandbox VLM: it puts force only on the bound (1/4-chord) legs. In sideslip the side-wash across the
chordwise vorticity inside the surface is lost, and with it about half of Cl_beta and Cn_beta of a swept wing (the
dihedral effect of sweep); its Dutch roll comes out too damped (wing1000_fin_motor_bodyservo: zeta 0.083 against AVL's 0.051).

Default model (legs="avl"): AVL 3.40's vortex lattice in numpy (amake.f / aero.f), on the airplane of
vlm_wing.airplane() (twist, camber, deflected elevons, winglets): one strip per section interval, flat strips from the
section leading edges along +x, AVL's cosine chordwise spacing, incidence and camber slope only in the control-point
normals (ANG = AINC - atan(slope), chord-weighted to the strip centre); horseshoe legs along +x; forces rho G (V x l)
on the bound legs with the freestream + rotation + induced velocity, and on the parts of the trailing legs ahead of the
strip's TE with the freestream + rotation (AVL's LTRFORCE). It reproduces AVL to < 1 % on every design
(docs/lateral-vlm-validation.md, make lat-validate), in ~0.5 s per derivative set.
legs="surface": the cambered AeroSandbox mesh with the trailing legs along the panel edges to the TE (forces with the
full local velocity), for comparison.

  python3 tools/vlm_lat.py designs/wing1000_fin_motor_bodyservo.scad [more designs] [--cl 0.44] [--md out.md]   # lattice / AeroSandbox / AVL
"""
import argparse
import os
import sys

import numpy as np
import aerosandbox as asb
import aerosandbox.numpy as anp

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlm_wing as VW  # noqa: E402

RHO = VW.RHO
FOUR_PI = 4*np.pi


def _seg_vel(X, A, B, eps=1e-10):
    """induced velocity at points X (M,3) of unit-strength straight segments A->B (S,3): (M,S,3)"""
    r1 = X[:, None, :] - A[None]; r2 = X[:, None, :] - B[None]
    c = np.cross(r1, r2); c2 = (c*c).sum(-1)
    n1 = np.linalg.norm(r1, axis=-1); n2 = np.linalg.norm(r2, axis=-1)
    r0 = B - A; L2 = (r0*r0).sum(-1)
    ok = (c2 > eps*L2[None]) & (n1 > 1e-12) & (n2 > 1e-12)
    k = np.where(ok, ((r0[None]*r1).sum(-1)/np.where(n1 > 0, n1, 1) - (r0[None]*r2).sum(-1)/np.where(n2 > 0, n2, 1))
                 / np.where(ok, c2, 1), 0.0)
    return c*k[..., None]/FOUR_PI


def _semi_vel(X, A, d, eps=1e-10):
    """induced velocity at X of unit semi-infinite vortices from A to infinity along the unit vector d: (M,S,3)"""
    r = X[:, None, :] - A[None]
    c = np.cross(np.broadcast_to(d, r.shape), r); c2 = (c*c).sum(-1)
    n = np.linalg.norm(r, axis=-1)
    ok = (c2 > eps) & (n > 1e-12)
    k = np.where(ok, (1 + (r*d).sum(-1)/np.where(n > 0, n, 1))/np.where(ok, c2, 1), 0.0)
    return c*k[..., None]/FOUR_PI


def _cspace(nc):
    """AVL's cosine chordwise spacing (CSPACER, Cspace 1, CLAF 1): bound vortex and control point chord fractions"""
    d = np.pi/(4*nc + 2); th = (4*np.arange(1, nc + 1) - 3)*d
    return 0.5*(1 - np.cos(th + d)), 0.5*(1 - np.cos(th + 3*d))


def _slope(af, x, h=2e-3):
    """camber-line slope of an airfoil at chord fractions x (the airfoil's x range scaled to 1, as AVL's NORMIT)"""
    c = af.coordinates; x0, x1 = c[:, 0].min(), 0.5*(c[0, 0] + c[-1, 0]); L = x1 - x0
    xa = np.clip(x, h, 1 - h)
    f = lambda u: af.local_camber(x0 + u*L)/L
    return (f(xa + h) - f(xa - h))/(2*h)


def _avl_geom(ap, nc):
    """AVL's lattice of the airplane's (one-strip-per-interval) wing and V-tail: flat strips from the section LEs along +x, the
    incidence and camber only in the control-point normals (amake.f: ANG = AINC - atan(SLOPEC), chord-weighted
    interpolation to the strip centre)"""
    xv, xc = _cspace(nc)
    Lv, Rv, TL, TR, C, Nn = [], [], [], [], [], []
    ex = np.array([1.0, 0, 0])
    for a, b in [q for w in ap.wings for q in zip(w.xsecs[:-1], w.xsecs[1:])]:            # (the wing, then a V-tail)
        la, lb = np.asarray(a.xyz_le, float), np.asarray(b.xyz_le, float)
        ca, cb = a.chord, b.chord; cc = 0.5*(ca + cb); lc = 0.5*(la + lb)
        ta, tb = np.radians(a.twist), np.radians(b.twist)
        ainc = np.arctan2(ca*np.sin(ta) + cb*np.sin(tb), ca*np.cos(ta) + cb*np.cos(tb))
        sl = 0.5*(ca/cc*_slope(a.airfoil, xc) + cb/cc*_slope(b.airfoil, xc))
        d = lb - la; es = np.array([0, -d[2], d[1]])/np.hypot(d[1], d[2])
        r1 = la[None] + xv[:, None]*ca*ex; r2 = lb[None] + xv[:, None]*cb*ex
        eb = (r2 - r1)/np.linalg.norm(r2 - r1, axis=1)[:, None]
        ang = ainc - np.arctan(sl)
        ec = np.c_[np.cos(ang), -np.sin(ang)*es[1], -np.sin(ang)*es[2]]
        n = np.cross(ec, eb); n /= np.linalg.norm(n, axis=1)[:, None]
        Lv.append(r1); Rv.append(r2); C.append(lc[None] + xc[:, None]*cc*ex); Nn.append(n)
        TL.append(la + ca*ex); TR.append(lb + cb*ex)
    return (np.concatenate(Lv), np.concatenate(Rv), np.array(TL), np.array(TR), np.concatenate(C), np.concatenate(Nn))


class Lattice:
    """vortex lattice of an AeroSandbox airplane (the wing and a V-tail, mesh as the AeroSandbox VLM)"""

    def __init__(self, ap, nc, legs="avl"):
        P0, P1, P2, P3 = [], [], [], []
        for w in ap.wings:
            pts, fc = w.mesh_thin_surface(method="quad", chordwise_resolution=nc, chordwise_spacing_function=anp.cosspace,
                                          add_camber=True)
            for L, i in zip((P0, P1, P2, P3), range(4)): L.append(pts[fc[:, i]])
        FL, BL, BR, FR = (np.concatenate(x) for x in (P0, P1, P2, P3))
        N = len(FL); ns = N//nc
        self.N, self.nc, self.ns = N, nc, ns
        d1, d2 = FR - BL, FL - BR
        cr = np.cross(d1, d2); self.nrm = cr/np.linalg.norm(cr, axis=1)[:, None]
        self.area = np.linalg.norm(cr, axis=1)/2
        self.col = 0.5*(0.25*FL + 0.75*BL) + 0.5*(0.25*FR + 0.75*BR)
        sh = lambda a: a.reshape(ns, nc, 3)
        Lv, Rv = sh(0.75*FL + 0.25*BL), sh(0.75*FR + 0.25*BR)          # bound vertices per strip / chord index
        TL, TR = sh(BL)[:, -1], sh(BR)[:, -1]                           # trailing-edge points
        # segments: bound (ns*nc), left edges (ns*nc, downstream), right edges (ns*nc, downstream), wakes (2*ns)
        self.wd = np.array([1.0, 0, 0])
        M = ns*nc
        self.legs = legs
        if legs == "surface":
            # segments: bound, left edges (downstream), right edges (downstream); wakes from the TE points
            nxt = lambda V, T: np.concatenate([V[:, 1:], T[:, None]], axis=1)
            A = np.concatenate([Lv.reshape(-1, 3), Lv.reshape(-1, 3), Rv.reshape(-1, 3)])
            B = np.concatenate([Rv.reshape(-1, 3), nxt(Lv, TL).reshape(-1, 3), nxt(Rv, TR).reshape(-1, 3)])
            self.W = np.concatenate([TL, TR])
            T = np.zeros((len(A), N)); Tw = np.zeros((2*ns, N))
            for s in range(ns):
                for k in range(nc):
                    j = s*nc + k
                    T[j, j] = 1.0
                    T[M + s*nc + k: M + s*nc + nc, j] = -1.0              # left edge, traversed upstream
                    T[2*M + s*nc + k: 2*M + s*nc + nc, j] = 1.0           # right edge, traversed downstream
                    Tw[s, j] = -1.0; Tw[ns + s, j] = 1.0
            self.l = B - A
        else:
            # AVL: horseshoe legs straight along +x from the bound vertices; the parts ahead of the strip's TE carry
            # force from the freestream + rotation only
            if legs == "avl":                                          # AVL's own geometry (see _avl_geom)
                Lv, Rv, TL, TR, self.col, self.nrm = _avl_geom(ap, nc)
                Lv, Rv = sh(Lv), sh(Rv)
            A, B = Lv.reshape(-1, 3), Rv.reshape(-1, 3)
            self.W = np.concatenate([A, B])
            T = np.eye(N); Tw = np.concatenate([-np.eye(N), np.eye(N)])
            xte_l = np.repeat(TL[:, 0], nc); xte_r = np.repeat(TR[:, 0], nc)
            self.tl = np.concatenate([A, B]); self.tl_g = np.concatenate([-np.eye(N), np.eye(N)])
            dx = np.concatenate([xte_l - A[:, 0], xte_r - B[:, 0]])
            self.tl_l = np.c_[dx, 0*dx, 0*dx]                              # leg vectors (downstream)
            self.tl_mid = self.tl + 0.5*self.tl_l
            self.l = B - A
        self.A, self.B, self.T, self.Tw = A, B, T, Tw
        self.mid = 0.5*(A + B)
        self.AIC = self._influence(self.col, self.nrm)

    def _vel_mat(self, X):
        """(M,3,N) velocity at X per unit horseshoe strength"""
        out = np.empty((len(X), 3, self.N))
        for i in range(0, len(X), 200):
            x = X[i:i + 200]
            v = _seg_vel(x, self.A, self.B); w = _semi_vel(x, self.W, self.wd)
            k = len(x)
            if self.legs == "surface":
                out[i:i + k] = ((v.transpose(0, 2, 1).reshape(-1, v.shape[1]) @ self.T)
                                + (w.transpose(0, 2, 1).reshape(-1, w.shape[1]) @ self.Tw)).reshape(k, 3, self.N)
            else:                                                      # T = I, Tw = [-I; I]
                out[i:i + k] = (v + w[:, self.N:] - w[:, :self.N]).transpose(0, 2, 1)
        return out

    def _influence(self, X, n):
        V = self._vel_mat(X)
        return np.einsum("mcn,mc->mn", V, n)

    def solve(self, op):
        """circulation and the geometry-axis force / moment (about the origin) for an AeroSandbox OperatingPoint"""
        vinf = np.asarray(op.compute_freestream_velocity_geometry_axes())
        rot = lambda P: np.stack(op.compute_rotation_velocity_geometry_axes(P), axis=-1) \
            if isinstance(op.compute_rotation_velocity_geometry_axes(P), (list, tuple)) \
            else np.asarray(op.compute_rotation_velocity_geometry_axes(P))
        Vc = vinf[None] + rot(self.col)
        G = np.linalg.solve(self.AIC, -(Vc*self.nrm).sum(1))
        Gs = self.T @ G
        if not hasattr(self, "_Vm"): self._Vm = self._vel_mat(self.mid)
        Vm = vinf[None] + rot(self.mid) + self._Vm @ G
        f = RHO*Gs[:, None]*np.cross(Vm, self.l)
        F = f.sum(0); Mo = np.cross(self.mid, f).sum(0)
        if self.legs != "surface":
            g = self.tl_g @ G
            ft = RHO*g[:, None]*np.cross(vinf[None] + rot(self.tl_mid), self.tl_l)
            F = F + ft.sum(0); Mo = Mo + np.cross(self.tl_mid, ft).sum(0)
        return G, F, Mo


class LatModel:
    """our lattice for a vlm_wing.Model: run() returns CL, CY, Cl, Cm, Cn (as vlm_wing.Model.run / AeroSandbox)"""

    def __init__(self, m, legs="avl"):
        self.m = m; self.lat = {}; self.cache = {}; self.legs = legs

    def run(self, alpha, d_sym=0.0, d_a=0.0, beta=0.0, ph=0.0, qh=0.0, rh=0.0, xcg=None):
        m = self.m; sc = m.sc; V = 10.0; b = sc["span"]/1000; c = sc["MAC"]/1000
        xcg = xcg or sc["CG_TGT"]
        key = (round(alpha, 6), round(d_sym, 6), round(d_a, 6), beta, ph, qh, rh, round(xcg, 4))
        if key in self.cache: return self.cache[key]
        gk = (round(d_sym, 6), round(d_a, 6), round(xcg, 4))
        if gk not in self.lat:
            self.lat[gk] = Lattice(VW.airplane(m.st, sc, d_sym - d_a, d_sym + d_a, xcg), m.nc, self.legs)
        lt = self.lat[gk]
        op = asb.OperatingPoint(velocity=V, alpha=alpha, beta=beta, p=ph*2*V/b, q=qh*2*V/c, r=rh*2*V/b)
        G, F, Mo = lt.solve(op)
        Fb = op.convert_axes(*F, from_axes="geometry", to_axes="body")
        Fw = op.convert_axes(*Fb, from_axes="body", to_axes="wind")
        Mb = op.convert_axes(*Mo, from_axes="geometry", to_axes="body")
        q = 0.5*RHO*V*V; S = sc["AREA"]/1e6
        r = dict(CL=-Fw[2]/(q*S), CD=-Fw[0]/(q*S), CY=Fb[1]/(q*S), Cl=Mb[0]/(q*S*b), Cm=Mb[1]/(q*S*c), Cn=Mb[2]/(q*S*b))
        r = {k: float(v) for k, v in r.items()}
        self.cache[key] = r
        return r


def derivs(m, CL, xcg, L=None, legs="avl"):
    """vlm_wing.derivs with the lateral wing derivatives (beta, p, r, aileron) of our lattice; longitudinal (Cm_q,
    CL_q), the trim and the strip terms from the AeroSandbox model"""
    al, de, dr, X0 = m.trim(CL, xcg)
    ca, sa = np.cos(np.radians(al)), np.sin(np.radians(al))
    h, hb, hd = 0.02, 1.0, 2.0
    lm = L or LatModel(m, legs)
    run = lambda **k: lm.run(al, de, xcg=xcg, **k)
    R0 = run()
    st = lambda R: (R["Cl"]*ca + R["Cn"]*sa, -R["Cl"]*sa + R["Cn"]*ca)
    d = lambda R, k, dx: (st(R)[k] - st(R0)[k])/dx
    Rb, Rda = run(beta=hb), run(d_a=hd)
    Rp, Rr = run(ph=h*ca, rh=h*sa), run(ph=-h*sa, rh=h*ca)
    Lm = m.lin(xcg); V = m.V(CL)
    s = m.strips(Lm, X0, V, dr)
    k_a = (m.el.real(de + hd) - m.el.real(de - hd))/(2*hd)
    ds = [m.strips(Lm, X0, V, dr, d_a=x)["CN_P"] for x in (-2.0, 2.0)]
    D = dict(CLB=d(Rb, 0, np.radians(hb)), CNB_W=d(Rb, 1, np.radians(hb)), CLP=d(Rp, 0, h), CNP=d(Rp, 1, h),
             CLR=d(Rr, 0, h), CNR_I=d(Rr, 1, h), CMQ=float(Lm["dq"]["Cm"]), CLQ=float(Lm["dq"]["CL"]),
             CLDA=d(Rda, 0, np.radians(hd))/k_a, CLDA_V=d(Rda, 0, np.radians(hd)), CNDA_I=d(Rda, 1, np.radians(hd))/k_a,
             CNDA_P=(ds[1] - ds[0])/np.radians(4.0),
             CYB=(Rb["CY"] - R0["CY"])/np.radians(hb), CYP=(Rp["CY"] - R0["CY"])/h, CYR=(Rr["CY"] - R0["CY"])/h,
             alpha=al, de=dr)
    D = {k: float(v) for k, v in D.items()}
    return VW.complete(m, D, xcg, s)


KEYS = ["CLB", "CNB_W", "CLP", "CNP", "CLR", "CNR_I", "CYB", "CLDA_V", "CNDA_I"]
MODES = ["dr_zeta", "dr_wn", "dr_zwn", "spiral_s", "roll_tau"]
SRC = dict(py="our lattice (AVL model)", surf="our lattice (surface legs, cambered mesh)", asb="AeroSandbox VLM", avl="AVL")


def compare(design, CL=None, nc=12, ns=48, avl=None, sources=("py", "surf", "asb", "avl")):
    """{source: (derivatives, lateral summary)} at CL (default cl_design) and the CG target"""
    import avl_check as AC
    m = VW.Model(design, nc, ns, flap=False); sc = m.sc
    xcg = sc["CG_TGT"]; CL = CL or sc["cl_design"]
    out = {}
    for k in sources:
        if k == "py": D = derivs(m, CL, xcg)
        elif k == "surf": D = derivs(m, CL, xcg, legs="surface")
        elif k == "asb": D = VW.derivs(m, CL, xcg)
        else:
            exe = AC.find_avl(avl)
            if not exe: continue
            D, _ = AC.avl_derivs(m, CL, xcg, exe)
        out[k] = (D, AC.lat_summary(VW.modes(m, xcg, CL, D)))
    return out, CL


def table(name, r, CL):
    src = list(r)
    L = [f"### {name} (CL {CL:.3f})", "", "| | " + " | ".join(SRC[s] for s in src) + " |", "|---" * (len(src) + 1) + "|"]
    for k in KEYS: L.append(f"| {k} | " + " | ".join(f"{r[s][0][k]:.4f}" for s in src) + " |")
    for k in MODES: L.append(f"| {k} | " + " | ".join(f"{r[s][1][k]:.4f}" for s in src) + " |")
    return L


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("designs", nargs="+"); ap.add_argument("--cl", type=float); ap.add_argument("--nc", type=int, default=12)
    ap.add_argument("--ns", type=int, default=48); ap.add_argument("--avl")
    ap.add_argument("--sources", default="py,surf,asb,avl")
    ap.add_argument("--md", help="write the tables and a summary (markdown) here")
    a = ap.parse_args()
    L, summ = [], []
    for d in a.designs:
        name = os.path.splitext(os.path.basename(d))[0]
        r, CL = compare(d, a.cl, a.nc, a.ns, a.avl, a.sources.split(","))
        T = table(name, r, CL); print("\n".join(T) + "\n", flush=True); L += T + [""]
        if "avl" in r and "py" in r:
            zp, za = r["py"][1]["dr_zeta"], r["avl"][1]["dr_zeta"]
            summ.append(f"| {name} | {r['py'][0]['CLB']:.4f} / {r['avl'][0]['CLB']:.4f} | {r['py'][0]['CNB_W']:.4f} / "
                        f"{r['avl'][0]['CNB_W']:.4f} | {zp:.4f} / {za:.4f} | {r['asb'][1]['dr_zeta'] if 'asb' in r else float('nan'):.4f} |")
    if summ:
        S = ["| design | Cl_beta py / AVL | Cn_beta wing py / AVL | Dutch roll zeta py / AVL | zeta AeroSandbox |",
             "|---|---|---|---|---|"] + summ
        print("\n".join(S))
        L = ["## Lateral derivatives: our lattice vs AVL", "", f"nc {a.nc}, ns {a.ns}; each design at its cl_design, CG target.",
             ""] + S + [""] + L
    if a.md:
        open(a.md, "w").write("\n".join(L) + "\n")


if __name__ == "__main__":
    main()
