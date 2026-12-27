#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Tumbling and the discrete-gust response (called by tools/flight_checks.py, sections of flight.md).

Tumbling (pitch autorotation, the classic tailless-aircraft hazard after a whip stall or a tail slide): the aircraft
as a rigid body in the pitch plane (u, w, q, theta; power off), quasi-steady strip aerodynamics over the full
+-180 deg range of each strip's local angle of attack:
  * attached flow: the VLM's strip lift slopes and zero-lift angles (twist, camber, trimmed elevon), the strip's
    angle of attack taken at its 3/4-chord point (so the pitch rate's lift is in it), the force at the quarter chord;
    calibrated to the VLM's neutral point and trimmed pitching moment, so the strip model is the VLM there;
  * separated flow: a flat plate (normal force CN = CD90 sin a, CD90 = 1.11 + 0.018 AR, Viterna) with its centre of
    pressure moving from the quarter chord to mid chord at 90 deg and to 3/4 chord in reverse flow, blended with the
    attached values round each strip's cl_max;
  * rotational damping of each strip rotating about its mid chord (flat plate, quadratic in the pitch rate).
Entries: a pitch-up at the stall (the smallest nose-up pitch rate that ends in a sustained tumble) and a tail slide;
over the CG range.

Gust (1-cos vertical gust, gradient distance H, design gust U as tools/fem_wing.py): the free flexible aircraft of
tools/aeroelastic.py (symmetric: plunge + pitch + the FEM wing reduced to its masters + the elevon on its hinges and
drive), its in-vacuo modes (rigid + 12 elastic) with structural damping zeta_s (2 %, ASSUMED) on the elastic ones;
Theodorsen strips on the VLM's local lift slopes: the non-circulatory forces (apparent mass, their damping) directly,
the circulatory ones through Wagner's function (R. T. Jones' two terms, two lag states per strip), the gust's lift through
Kussner's function from the moment the gust reaches each strip's leading edge (the swept wing's tips last). Integrated exactly (matrix
exponential, zero-order hold). Results over the speed and the gust length (the worst, "tuned" gust): the load factor at
the CG, the wing's root bending moment (dynamic, flexible) against the 1 g value, pitch; and the same for the rigid
aircraft and the static Pratt formula of the FEM's V-n diagram.
"""
import math
import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm

import vlm_wing as VW
import aeroelastic as AE

G0, RHO = 9.81, 1.225


# ================================================================ tumbling
class Tumble:
    def __init__(self, m, xcg, CL_trim=None):
        sc = m.sc; self.m = m; self.xcg = xcg
        L = m.lin(xcg); s = L["s"]
        CL = CL_trim or sc["cl_design"]
        al, de, dr, X = m.trim(CL, xcg)
        V = float(m.V(CL))
        st = m.st; Yst = np.array([q[0] for q in st])
        y = s["y"]
        self.A = s["A"]/1e6; self.c = s["c"]/1000
        xle = np.interp(y, Yst, [q[1] for q in st])/1000
        a = L["da"]["strip_cl"]*180/math.pi                                 # per rad
        a = np.where(np.abs(a) < 0.05, 0.05, a)
        cl2 = L["base"]["strip_cl"] + de*L["dd"]["strip_cl"]               # alpha 2 deg, trimmed elevon
        self.a = a
        self.a0 = math.radians(2.0) - cl2/a                                 # zero-lift angle (body axis)
        self.clmax = m.strips(L, X, V, dr)["clmax"]
        self.cd0 = 0.012
        AR = sc["span"]**2/sc["AREA"]
        self.cd90 = 1.11 + 0.018*AR
        x_cg = xcg/1000
        self.dx34 = -(xle + 0.75*self.c - x_cg)                             # body x (forward) of the 3/4-chord point
        self.dxq = -(xle + 0.25*self.c - x_cg)
        self.dxm = -(xle + 0.5*self.c - x_cg)
        self.S, self.cm = sc["AREA"]/1e6, sc["MAC"]/1000
        # calibration: the force point shift that gives the VLM's Cm_alpha, and the moment offset for its trim
        cma_vlm = float(L["da"]["Cm"])*180/math.pi
        cla = float(np.sum(a*self.A))
        cma_strip = float(np.sum(a*self.A*self.dxq))/(self.S*self.cm)
        self.shift = (cma_vlm - cma_strip)*self.S*self.cm/cla               # + = forward
        self.dxq = self.dxq + self.shift
        Cm_vlm = float(X["Cm"]) + L["DCM0"] + m.dcm_el(L, dr, de)           # ~0 when trimmed
        Cm_strip = float(np.sum(a*(math.radians(al) - self.a0)*self.A*self.dxq))/(self.S*self.cm)
        self.cm_cal = (Cm_vlm - Cm_strip)*self.S*self.cm/float(np.sum(self.A*self.c))
        self.al_trim, self.V_trim, self.de = al, V, dr
        I = VW.inertia(m, xcg, al)
        self.mass, self.Iyy = I["m"], I["Iyy"]
        self.cmq_vlm = float(L["dq"]["Cm"])
        self.vs = float(m.V(min(0.95*float(np.max(self.clmax)), 1.4)))

    C_R = math.pi             # rotational circulation of a separated plate (Andersen, Pesavento & Wang 2005)

    def forces(self, u, w, q):
        """body-axis X (fwd), Z (down) and pitching moment (nose up) about the CG. Attached part: the strip's angle at its
        3/4-chord point, force at the quarter chord; separated part (APW plate): angle and force at mid chord, the
        rotational circulation C_R c^2 q / 2, the centre of pressure moving with the angle; blended by the attached cl
        against cl_max"""
        def kin(dx):
            vx = u + 0*dx; vz = w - q*dx
            V2 = vx*vx + vz*vz + 1e-9
            return vx, vz, V2, np.sqrt(V2), np.arctan2(vz, vx)
        def wrap(a):
            return (a + math.pi) % (2*math.pi) - math.pi
        # attached
        vx, vz, V2, Vl, al = kin(self.dx34); al = wrap(al)
        fwd = np.abs(al) <= math.pi/2
        cla = self.a*(al - self.a0)
        sg = np.where(fwd, 1/(1 + np.exp((np.abs(cla) - self.clmax)/0.08)), 0.0)
        qd = 0.5*RHO*V2*self.A
        cd = self.cd0 + 0.02*cla*cla
        Fxa = qd*(cla*vz - cd*vx)/Vl; Fza = qd*(-cla*vx - cd*vz)/Vl
        Ma = -self.dxq*Fza + qd*self.c*self.cm_cal
        # separated
        vx, vz, V2, Vl, am = kin(self.dxm); am = wrap(am)
        sa, ca = np.sin(am), np.cos(am)
        cl_s = self.cd90*sa*ca + self.C_R*self.c*q/Vl
        cd_s = self.cd0 + self.cd90*sa*sa
        qd = 0.5*RHO*V2*self.A
        Fxs = qd*(cl_s*vz - cd_s*vx)/Vl; Fzs = qd*(-cl_s*vx - cd_s*vz)/Vl
        cn = self.cd90*sa
        xcp = np.where(np.abs(am) <= math.pi/2, 0.25 + 0.25*np.abs(sa), 0.75 - 0.25*np.abs(sa))
        Ms = -self.dxm*Fzs + qd*self.c*(-cn*np.sign(ca + 1e-12)*0 - cn*(xcp - 0.5))
        Fx = sg*Fxa + (1 - sg)*Fxs; Fz = sg*Fza + (1 - sg)*Fzs; M = sg*Ma + (1 - sg)*Ms
        M = float(np.sum(M)) + float(np.sum(-RHO*self.cd90*(self.A/self.c)*q*abs(q)*self.c**4/64))
        return float(Fx.sum()), float(Fz.sum()), M

    def rhs(self, t, s):
        u, w, q, th = s
        X, Z, M = self.forces(u, w, q)
        return [X/self.mass - q*w - G0*math.sin(th), Z/self.mass + q*u + G0*math.cos(th), M/self.Iyy, q]

    def sim(self, s0, T=8.0):
        r = solve_ivp(self.rhs, (0, T), s0, max_step=0.004, rtol=1e-6, atol=1e-8)
        th = r.y[3]; t = r.t
        rot = (th[-1] - th[0])/(2*math.pi)
        late = t > T - 2.5
        late_rot = (th[late][-1] - th[late][0])/(2*math.pi) if late.sum() > 2 else 0.0
        tumble = abs(rot) >= 2 and abs(late_rot) >= 1.5            # still turning >= 0.6 rev/s at the end
        return dict(t=t, y=r.y, rot=rot, tumble=tumble, late=late_rot)

    def pitch_up(self, q0_deg, T=8.0):
        V = 1.05*self.vs; a = math.radians(min(self.al_trim + 6, 20))
        return self.sim([V*math.cos(a), V*math.sin(a), math.radians(q0_deg), a], T)

    def tail_slide(self, T=8.0):
        return self.sim([-3.0, 0.0, 0.0, math.radians(85)], T)

    def threshold(self, qmax=1500.0):
        """smallest nose-up pitch rate at the stall that ends in a sustained tumble (deg/s; inf: none up to qmax)"""
        if not self.pitch_up(qmax)["tumble"]:
            return float("inf")
        lo, hi = 0.0, qmax
        if self.pitch_up(0.0)["tumble"]:
            return 0.0
        for _ in range(9):
            mid = (lo + hi)/2
            lo, hi = (lo, mid) if self.pitch_up(mid)["tumble"] else (mid, hi)
        return hi


def tumbling(m, CG, quick=False):
    """over the CG positions of the flight checks' envelope: threshold pitch rate and the tail slide"""
    sc = m.sc; c = sc["MAC"]
    pts = [("forward limit", CG["fwd"]), ("target", CG["tgt"]), ("as built", CG["built"]), ("aft limit", CG["aft"]),
           ("neutral point − 2 % MAC", CG["np"] - 0.02*c)]
    rows = []
    for nm, x in pts:
        T = Tumble(m, x)
        thr = T.threshold(1000.0 if quick else 1500.0)
        ts = T.tail_slide()
        rows.append(dict(name=nm, x=x, sm=(CG["np"] - x)/c*100, thr=thr, slide=ts["tumble"], slide_rot=ts["rot"], Iyy=T.Iyy,
                         shift=T.shift*1000))
    # time histories at the as-built CG: the threshold entry and a strong one
    T = Tumble(m, CG["built"])
    hist = dict(slide=T.tail_slide())
    thr = [r for r in rows if r["name"] == "as built"][0]["thr"]
    q_show = min(1500.0, thr*1.15) if math.isfinite(thr) else 1500.0
    hist["pitch"] = T.pitch_up(q_show); hist["q_show"] = q_show
    # static Cm over 360 deg at the as-built CG (no rotation): its shape decides
    al = np.radians(np.linspace(-180, 180, 361)); cm = []
    for a_ in al:
        X, Z, M = T.forces(10*math.cos(a_), 10*math.sin(a_), 0.0)
        cm.append(M/(0.5*RHO*100*T.S*T.cm))
    hist["cm360"] = (np.degrees(al), np.array(cm))
    return dict(rows=rows, hist=hist, cd90=T.cd90, cmq_vlm=T.cmq_vlm)


# ================================================================ gust
def qs_strip(st, V, C=1.0):
    """strip matrices with a constant Theodorsen C (1: quasi-steady, 0: the non-circulatory part alone):
    A(s) = A0 + s A1 + s^2 A2 (per unit span)"""
    orig = AE.theo_C
    AE.theo_C = lambda k: complex(C)
    try:
        f = lambda w: AE.strip_matrix(st["b"], st["a"], st["c"], V, w, st["f"], st["eta"], st["flap"])
        A0 = f(0.0).real; A1c, A2c = f(1.0), f(2.0)
    finally:
        AE.theo_C = orig
    A2 = (A1c.real - A2c.real)/3.0
    A1 = A1c.imag
    return A0, A1, A2


# Wagner's function (R. T. Jones): the circulatory lift after a step in the downwash Q, s = V t / b travelled in semichords
WAGNER = ((0.165, 0.0455), (0.335, 0.3))


def circ_split(st, V):
    """the strip's non-circulatory matrices and its circulatory part as a rank-1 product: forces c (Q0 x + Q1 x')"""
    n0, n1, n2 = qs_strip(st, V, 0.0)
    f0, f1, _ = qs_strip(st, V, 1.0)
    C0, C1 = f0 - n0, f1 - n1
    U, sv, Vt = np.linalg.svd(np.hstack([C0, C1]))
    c = U[:, 0]
    return n0, n1, n2, c, C0.T @ c, C1.T @ c


def kussner(u, t, b, V):
    """Kussner's lift build-up of the gust angle u(t) for semichord b: 1 - 0.5 e^(-0.13 s) - 0.5 e^(-s), s = V t / b"""
    out = np.zeros_like(u); y1 = y2 = 0.0
    l1, l2 = 0.13*V/b, V/b
    dt = t[1] - t[0]
    e1, e2 = math.exp(-l1*dt), math.exp(-l2*dt)
    for k in range(len(u)):
        y1 = e1*y1 + (1 - e1)*u[k]; y2 = e2*y2 + (1 - e2)*u[k]
        out[k] = 0.5*y1 + 0.5*y2
    return out


class Gust:
    """the free flexible aircraft (or its rigid modes) in a gust: modal structure (in-vacuo modes, structural damping
    zeta_s on the elastic ones), the non-circulatory strip forces (apparent mass and damping), the circulatory ones
    through Wagner's function (two lag states per strip) and the gust's through Kussner's"""
    def __init__(self, model, D, zeta_s=0.02, wagner=True):
        self.md, self.D = model, D
        self.N = model.N; self.nW = model.nW
        self.zeta_s, self.wagner = zeta_s, wagner
        self.sm = D.s[model.masters]/1000                         # arms of the masters from the root face (m)
        wn, Phi = model.modes(14)
        self.Phi_f, self.wn = Phi, wn
        e = np.zeros((self.N, 2)); e[self.N - 2, 0] = 1; e[self.N - 1, 1] = 1
        self.Phi_r = e

    def mats(self, V):
        md = self.md; N = self.N
        N0 = np.zeros((N, N)); N1 = np.zeros((N, N)); N2 = np.zeros((N, N))
        cg, q0, q1, bs, Bg = [], [], [], [], []
        for st in md.strips:
            n0, n1, n2, c, a0, a1 = circ_split(st, V)
            R = st["rows"]; dy = st["dy"]
            N0 += dy*R.T @ n0 @ R; N1 += dy*R.T @ n1 @ R; N2 += dy*R.T @ n2 @ R
            cg.append(dy*R.T @ c); q0.append(R.T @ a0); q1.append(R.T @ a1); bs.append(st["b"])
            f0 = qs_strip(st, V, 1.0)[0]
            xle = st["xr"] - st["b"]*(st["a"] + 1)
            Bg.append((dy*R.T @ f0[:, 1], xle, st["b"]))         # generalised force per unit gust angle (circulatory)
        return dict(N0=N0, N1=N1, N2=N2, cg=np.array(cg).T, q0=np.array(q0), q1=np.array(q1), b=np.array(bs), Bg=Bg)

    def system(self, V, Phi, mt, flex):
        md = self.md
        n = Phi.shape[1]; ns = len(mt["b"])
        Mr = Phi.T @ (md.M - mt["N2"]) @ Phi; Mi = np.linalg.inv(Mr)
        Kr = Phi.T @ (md.K - mt["N0"]) @ Phi
        Cr = -Phi.T @ mt["N1"] @ Phi
        if flex and self.zeta_s > 0:                               # structural damping of the elastic modes
            w = self.wn[:n]
            Cr = Cr + np.diag(np.where(w > 1.0, 2*self.zeta_s*w, 0.0))
        G = Phi.T @ mt["cg"]                                       # n x ns: modal force per unit circulatory Q
        Q0, Q1 = mt["q0"] @ Phi, mt["q1"] @ Phi                    # ns x n
        if not self.wagner:                                        # quasi-steady: the circulatory force follows Q
            Kq, Cq = Kr - G @ Q0, Cr - G @ Q1
            A = np.block([[np.zeros((n, n)), np.eye(n)], [-Mi @ Kq, -Mi @ Cq]])
            out = lambda X, P: Mi @ (P - Kq @ X[:n] - Cq @ X[n:2*n])
            return A, np.vstack([np.zeros((n, n)), Mi]), out
        k0 = 1 - sum(a for a, _ in WAGNER)
        bet = [bk*V/mt["b"] for _, bk in WAGNER]                 # lag rates per strip
        Kq, Cq = Kr - k0*G @ Q0, Cr - k0*G @ Q1
        L = [G*(ak*be)[None, :] for (ak, _), be in zip(WAGNER, bet)]
        A = np.zeros((2*n + 2*ns, 2*n + 2*ns))
        A[:n, n:2*n] = np.eye(n)
        A[n:2*n, :n] = -Mi @ Kq; A[n:2*n, n:2*n] = -Mi @ Cq
        for k in range(2):
            o = 2*n + k*ns
            A[n:2*n, o:o + ns] = Mi @ L[k]
            A[o:o + ns, :n] = Q0; A[o:o + ns, n:2*n] = Q1; A[o:o + ns, o:o + ns] = -np.diag(bet[k])
        B = np.zeros((2*n + 2*ns, n)); B[n:2*n] = Mi
        def out(X, P):
            f = P - Kq @ X[:n] - Cq @ X[n:2*n] + sum(L[k] @ X[2*n + k*ns:2*n + (k + 1)*ns] for k in range(2))
            return Mi @ f
        return A, B, out

    def run(self, V, U, H, flex=True, dt=None, mats=None):
        md = self.md; N = self.N
        mt = mats or self.mats(V)
        Bg = mt["Bg"]
        Phi = self.Phi_f if flex else self.Phi_r
        A, B, accel = self.system(V, Phi, mt, flex)
        n = Phi.shape[1]; m = A.shape[0]
        x0 = min(b[1] for b in Bg)
        Tend = (2*H + (max(b[1] for b in Bg) - x0))/V + 1.2
        dt = dt or min(0.002, H/V/40)
        t = np.arange(0, Tend, dt)
        Fg = np.zeros((len(t), N))
        for g, xle, b in Bg:
            xg = V*t - (xle - x0)                                    # gust penetration at the strip's LE
            wg = np.where((xg > 0) & (xg < 2*H), U/2*(1 - np.cos(math.pi*xg/H)), 0.0)
            Fg += np.outer(kussner(wg/V, t, b, V), g)
        P = Fg @ Phi                                                 # modal forces
        Mx = np.zeros((m + n, m + n)); Mx[:m, :m] = A*dt; Mx[:m, m:] = B*dt
        E = expm(Mx); Ad, Bd = E[:m, :m], E[:m, m:]
        z = np.zeros(m); Z = np.zeros((len(t), m))
        for k in range(len(t)):
            Z[k] = z; z = Ad @ z + Bd @ P[k]
        qdd = np.array([accel(Z[k], P[k]) for k in range(len(t))])
        x = Z[:, :n] @ Phi.T; xdd = qdd @ Phi.T
        dn = xdd[:, N - 2]/G0                                        # plunge (up) acceleration / g
        th = np.degrees(x[:, N - 1])
        rbm = (x @ md.K[:self.nW].T) @ self.sm if flex else np.zeros(len(t))
        return dict(t=t, dn=dn, th=th, rbm=rbm)


def root_moment_1g(sae, model, D, V, trim_flex, xcg):
    """the wing's root bending moment (N m, one side) in trimmed 1 g flight at V on the clamped flexible model, and its
    increment per g of an angle-of-attack step at a fixed elevon (as a gust: the angle-of-attack loading less the
    inertia relief of the load factor it gives)"""
    sm = D.s[model.masters]/1000
    al, dr, _, x = trim_flex(sae.m, sae, V, 1.0, xcg, flex=True)
    a0, d0 = math.radians(al), math.radians(dr)
    L0, _, x0, _ = sae.loads(V, a0, d0, 1.0, True)
    M0 = float((model.K[:model.nW] @ x0) @ sm)
    da = math.radians(1.0)
    L1, _, _, _ = sae.loads(V, a0 + da, d0, 1.0, True)
    W = D.W
    dn = 2*(L1 - L0)/W                                           # both wings' extra lift / weight (the body's is small)
    _, _, x1, _ = sae.loads(V, a0 + da, d0, 1.0 + dn, True)
    M1 = float((model.K[:model.nW] @ x1) @ sm)
    return M0, (M1 - M0)/dn


def gust_study(D, m, sym_model, clamp_model, sae, trim_flex, a, env, quick=False):
    sc = D.sc; S = sc["AREA"]/1e6; W = D.W; c = sc["MAC"]/1000
    U = a.gust
    G = Gust(sym_model, D, zeta_s=getattr(a, "zeta_s", 0.02))
    V0 = float(m.V(sc["cl_design"]))
    Vs = sorted(set([round(V0, 1), round(env["va"], 1), round((V0 + a.vd)/2, 1), a.vd]))
    Hs = [3, 6, 12.5, 25] if not quick else [6, 12.5]
    L = m.lin(sc["CG"]); CLa = float(L["da"]["CL"])*180/math.pi
    mu = 2*(W/S)/(RHO*c*CLa*G0); Kg = 0.88*mu/(5.3 + mu)
    rows, best = [], None
    for V in Vs:
        M1, dMdn = root_moment_1g(sae, clamp_model, D, V, trim_flex, sc["CG"])
        mats = G.mats(V)
        r = dict(V=V, pratt=RHO*V*CLa*U*Kg/(2*W/S), M1=M1, dMdn=dMdn)
        worst = dict(dn_f=0, dn_r=0, rbm=0, th=0, H=None)
        for Hc in Hs:
            H = Hc*c
            fr = G.run(V, U, H, True, mats=mats); rr = G.run(V, U, H, False, mats=mats)
            dn_f, dn_r = float(np.max(np.abs(fr["dn"]))), float(np.max(np.abs(rr["dn"])))
            rbm = float(np.max(np.abs(fr["rbm"])))
            if rbm > worst["rbm"]:
                worst.update(rbm=rbm, H=Hc, hist=(fr, rr))
            worst["dn_f"] = max(worst["dn_f"], dn_f); worst["dn_r"] = max(worst["dn_r"], dn_r)
            worst["th"] = max(worst["th"], float(np.max(np.abs(fr["th"]))))
        # the load factor that gives this root bending in a steady pull at V (what the FEM's limit load factor compares to)
        r.update(worst); r["n_rbm"] = 1 + worst["rbm"]/abs(dMdn) if dMdn else float("nan")
        rows.append(r)
    return dict(rows=rows, U=U, Kg=Kg, CLa=CLa, Hs=Hs)
