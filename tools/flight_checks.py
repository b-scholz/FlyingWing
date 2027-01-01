#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Flight checks from the VLM and the FEM: trim on the flexible wing, servo torque, the CG envelope, stall progression,
roll (adverse yaw, aileron differential) and, for gliders, the circling polar.

  1  Static aeroelastic trim. The FEM wing (clamped at the fuselage, the aeroelastic model of tools/aeroelastic.py:
     wing bending and torsion, the elevon on its hinges and its drive) deforms under the steady strip loads
     (zero-lift loading and section moments of the VLM, the angle-of-attack loading, the elevon command at the servo,
     the wing's weight x n), and the deformation changes the loads (steady strip aerodynamics, scaled to the VLM's local
     lift slope). The elastic increments of CL and Cm, linear in alpha, elevon and n, are added to the VLM's trim
     equations: trim angle, elevon and the stick-fixed neutral point over the speed, the elevon left for a 2 g pull at
     V_D, the root bending moment against the rigid wing at the limit load (what the FEM's lifting-line loads assume).
  2  Servo torque. Hinge moments of each control surface from the VLM's pressures aft of the hinge (the checked
     manoeuvre of tools/aeroelastic.py: the angle of attack of n = 1 plus the deflection, viscous effectiveness),
     at V_A with full throw and at V_D: the torque the servo needs (x --torque-margin), the deflection the
     assumed servo reaches at V_D before it stalls, and its blow-back at V_D.
  3  CG envelope. Forward limit: the trimmed elevon at the stall leaves the roll control for pb/2V = 0.07 within the
     usable throw. Aft limit: static margin >= --sm-min (rigid, and on the flexible wing's neutral point at V_D) and
     short-period damping >= 0.35 (MIL-F-8785C level 1). Given as CG X and the battery position for each limit.
  4  Stall progression. Section cl / cl_max over the span with the trimmed elevon (cl_max of the deflected-elevon
     polars) up to the first section's stall, straight and in a 45 deg turn (the rotation's local speeds and the
     aileron that holds the bank).
  5  Roll. Yaw in a steady roll (VLM: induced yaw, roll-rate yaw, profile drag of the deflected elevons) against the
     aileron differential (down-going / up-going deflection): the differential at which adverse yaw vanishes.
  6  Circling polar (gliders): sink rate over the turn radius for bank angles 15..55 deg (trimmed polar with the
     pitch rate of the turn).
  7  Tumbling (tools/flight_dyn.py): pitch-plane simulation of the rigid aircraft with quasi-steady strip aerodynamics
     over +-180 deg (the VLM attached, a separated flat plate with rotational circulation beyond the stall): the nose-up
     pitch rate at the stall that starts a sustained tumble, and a tail slide, over the CG range.
  8  Gust response (tools/flight_dyn.py): a 1-cos vertical gust on the free flexible aircraft (the aeroelastic model's
     plunge, pitch, wing and elevon modes, quasi-steady strips, Kussner lift build-up, gust penetration along the swept
     span) over the speed and the gust length: the load factor at the fuselage and the wing's root bending moment against
     the static (Pratt) gust lines of the FEM's V-n diagram and its structural limits.

Writes output/<design>/report/flight.md (+ flight_*.png, flight.json).

usage: .venv/bin/python tools/flight_checks.py designs/wing1000_fin.scad [--vd 25 --nlim 5 --sm-min 4]
"""
import argparse, json, math, os, sys
import numpy as np
from scipy.linalg import solve

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fem_wing as F                                          # noqa: E402
import vlm_wing as VW                                         # noqa: E402
import aeroelastic as AE                                      # noqa: E402
import flight_dyn as FD                                       # noqa: E402

ROOT = F.ROOT
G0, RHO = 9.81, 1.225
PAL = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]


def style(ax):
    ax.grid(alpha=.25); ax.spines[["top", "right"]].set_visible(False)


# ---------------------------------------------------------------- 1 static aeroelastic trim
class StaticAE:
    """elastic increments of the steady loads on the clamped flexible wing (one side; x2 for the aircraft)"""
    def __init__(self, D, m, model, xcg):
        self.D, self.m, self.cl, self.xcg = D, m, model, xcg
        sc = D.sc
        L = m.lin(xcg); self.L = L
        y = L["R0"]["strip_y"]; k = y > 0; o = np.argsort(y[k])
        yv = y[k][o]
        cla = (L["da"]["strip_cl"][k][o])*180/math.pi                 # per rad
        cl0 = (L["base"]["strip_cl"] - 2.0*L["da"]["strip_cl"])[k][o]  # alpha 0, elevon 0
        s = D.s; cm = np.array([r["cm"] for r in D.st])
        self.st = []
        for stp in model.strips:
            yy = stp["y"]*1000
            ks = int(np.argmin(abs(sc["bw"] + s - yy)))
            a0 = float(np.interp(yy, yv, cl0))/max(1e-6, float(np.interp(yy, yv, cla)))
            self.st.append(dict(stp, a0=a0, cm=float(cm[ks]), c_m=D.st[ks]["c"]/1000))
        sd = model.sdofs[0]
        self.drive = sd["off"] + sd["n"] + sd["idr"]; self.kdr = sd["k_drive"]
        self.flap = [(sd["off"] + sd["n"], sd["n"])]                   # elevon rotation DOFs (rigid command)
        self.tipR = model.nW + model.nW - 1                            # last master's torsion DOF (RX, + nose down)

    def _As(self, st, V):
        return AE.strip_matrix(st["b"], st["a"], st["c"], V, 0.0, st["f"], st["eta"], st["flap"]).real*st["dy"]

    def loads(self, V, alpha, delta, n, flex=True):
        """alpha (rad, root incidence of the strip model), delta (rad, elevon command), n: (lift N, pitching moment
        about the CG N m, nose up; one side), the DOF vector, per-strip lift (N/m)"""
        mdl = self.cl; N = mdl.N
        q = 0.5*RHO*V*V
        f = np.zeros(N); A0 = np.zeros((N, N))
        ur = []
        for st in self.st:
            As = self._As(st, V); R = st["rows"]
            u = np.array([0.0, alpha + st["a0"], 0.0, 0.0])
            ur.append((As, R, u))
            f += R.T @ (As @ u)
            f += R[1]*q*st["c_m"]**2*st["cm"]*st["dy"]               # section moment (nose up)
            A0 += R.T @ As @ R
        f += mdl.Rz.T @ (-n*G0*mdl.mv)                               # weight x n
        if flex:
            f[self.drive] += self.kdr*delta
            x = solve(mdl.K - A0, f)
        else:
            x = np.zeros(N)
            for o, nn in self.flap:
                x[o:o + nn] = delta
        Lt, Mt, ls = 0.0, 0.0, []
        for (As, R, u), st in zip(ur, self.st):
            g = As @ (u + R @ x)
            l = -g[0]; Ma = g[1] + q*st["c_m"]**2*st["cm"]*st["dy"]
            Lt += l; Mt += Ma - l*(st["xr"] - self.xcg/1000)
            ls.append(l/st["dy"])
        return Lt, Mt, x, np.array(ls)

    def incr(self, V, alpha, delta, n):
        """elastic increments (flexible - rigid) of CL and Cm of the aircraft"""
        sc = self.D.sc; q = 0.5*RHO*V*V; S = sc["AREA"]/1e6; c = sc["MAC"]/1000
        L1, M1, x, _ = self.loads(V, alpha, delta, n, True)
        L0, M0, _, _ = self.loads(V, alpha, delta, n, False)
        return 2*(L1 - L0)/(q*S), 2*(M1 - M0)/(q*S*c), x


def trim_flex(m, sae, V, n, xcg, flex=True, qh=0.0):
    """trim (CL = n W / q S, Cm = 0) with the VLM plus the elastic increments: (alpha deg, elevon real deg, dCm/dCL
    at fixed elevon, the DOF vector)"""
    sc = m.sc; L = m.lin(xcg); q = 0.5*RHO*V*V; S = sc["AREA"]/1e6
    CLt = n*m.W/(q*S)
    def res(al, dr):
        dv = float(m.el.eff(dr))
        CL = L["base"]["CL"] + (al - 2)*L["da"]["CL"] + dv*L["dd"]["CL"] + qh*L["dq"]["CL"]
        Cm = L["base"]["Cm"] + (al - 2)*L["da"]["Cm"] + dv*L["dd"]["Cm"] + qh*L["dq"]["Cm"] + L["DCM0"] + m.dcm_el(L, dr, dv)
        x = None
        if flex:
            dCL, dCm, x = sae.incr(V, math.radians(al), math.radians(dr), n)
            CL += dCL; Cm += dCm
        return np.array([CL - CLt, Cm]), x
    al, dr = 2.0 + (CLt - L["base"]["CL"])/L["da"]["CL"], 0.0
    for _ in range(12):
        r0, x = res(al, dr)
        J = np.column_stack([(res(al + 0.1, dr)[0] - r0)/0.1, (res(al, dr + 0.2)[0] - r0)/0.2])
        d = np.linalg.solve(J, -r0)
        al, dr = al + d[0], dr + d[1]
        if abs(d[0]) < 1e-4 and abs(d[1]) < 1e-4:
            break
    r0, x = res(al, dr)
    J = np.column_stack([(res(al + 0.1, dr)[0] - r0)/0.1, (res(al, dr + 0.2)[0] - r0)/0.2])
    dcm_dcl = J[1, 0]/J[0, 0]
    return al, dr, dcm_dcl, x


def static_trim(D, m, model, a, env):
    sc = D.sc; xcg = sc["CG"]; c = sc["MAC"]
    sae = StaticAE(D, m, model, xcg)
    V0 = m.V(sc["cl_design"])
    Vs = sorted(set([round(V0, 1)] + [v for v in (12, 15, 18, 21, a.vd) if v > V0 + 0.5]))
    rows = []
    for V in Vs:
        ar, dr_, kr, _ = trim_flex(m, sae, V, 1.0, xcg, flex=False)
        af, df, kf, x = trim_flex(m, sae, V, 1.0, xcg, flex=True)
        tw = -math.degrees(x[sae.tipR]) if x is not None else 0.0
        rows.append(dict(V=V, a_r=ar, d_r=dr_, a_f=af, d_f=df, np_r=xcg - kr*c, np_f=xcg - kf*c, tip_tw=tw,
                         sm_r=-kr*100, sm_f=-kf*100))
    # 2 g pull at V_D and the root bending at the limit load at V_D
    vd = a.vd; qh = G0/vd*(sc["MAC"]/1000)/(2*vd)
    _, d2r, _, _ = trim_flex(m, sae, vd, 2.0, xcg, flex=False, qh=qh)
    _, d2f, _, _ = trim_flex(m, sae, vd, 2.0, xcg, flex=True, qh=qh)
    al, dr, _, _ = trim_flex(m, sae, vd, a.nlim, xcg, flex=True)
    _, _, _, lf = sae.loads(vd, math.radians(al), math.radians(dr), a.nlim, True)
    alr, drr, _, _ = trim_flex(m, sae, vd, a.nlim, xcg, flex=False)
    _, _, _, lr = sae.loads(vd, math.radians(alr), math.radians(drr), a.nlim, False)
    ys = np.array([st["y"] for st in sae.st]); dys = np.array([st["dy"] for st in sae.st]); arm = ys - sc["bw"]/1000
    rbm = lambda l: float(np.sum(l*dys*arm))
    ratio = rbm(lf)/rbm(lr) if abs(rbm(lr)) > 1e-9 else 1.0
    return dict(rows=rows, d2_r=d2r, d2_f=d2f, rbm_ratio=ratio, y=ys, l_flex=lf, l_rigid=lr, n=a.nlim)


# ---------------------------------------------------------------- 2 servo torque
def servo_torque(D, m, surfs, a, env):
    sc = D.sc; out = []
    th = min(sc["throw"], 20.0)
    for S in surfs:
        cases = []
        for tag, V, d in (("V_A, full throw", env["va"], th), ("V_D, 10°", a.vd, 10.0), ("V_D, full throw", a.vd, th),
                          ("V_D, −full throw", a.vd, -th)):
            s, w, N, Mh, _ = AE.cs_loads(m, D, S.surf, V, d, sc["CG"])
            H = float(np.sum(Mh*w))                                  # N mm, + TE down, one side
            cases.append(dict(case=tag, V=V, d=d, H=H))
        # hinge moment over the deflection at V_D (linear fit through 0 / 10 / full) -> where the servo stalls
        s0, w0, _, M0, _ = AE.cs_loads(m, D, S.surf, a.vd, 0.0, sc["CG"]); H0 = float(np.sum(M0*w0))
        slope = (cases[2]["H"] - H0)/th
        T = a.servo_torque*1000
        d_stall = min(th, (T - abs(H0))/max(abs(slope), 1e-9)) if abs(slope) > 0 else th
        k_t = S.k_t                                                  # N mm / rad at the surface
        blow = math.degrees(abs(cases[1]["H"])/k_t)
        need = max(abs(c["H"]) for c in cases)*a.torque_margin/1000
        out.append(dict(surf=S.surf, cases=cases, H0=H0, need=need, d_stall=d_stall, blow=blow, k_t=k_t, fs=S.fs))
    return out


# ---------------------------------------------------------------- 3 CG envelope
def cg_envelope(m, a, D0, sae_np_shift):
    sc = m.sc; c = sc["MAC"]
    xnp, _ = m.np_x(sc["CG_TGT"]); xnp, _ = m.np_x(xnp - 0.1*c)
    th = min(sc["throw"], 20.0)
    # roll reserve (aileron for pb/2V 0.07 near the stall), from the target CG
    Dd = VW.derivs(m, sc["cl_design"], sc["CG_TGT"])
    vs, clmax, rows = VW.envelope(m, sc["CG_TGT"], Dd)
    da = float(np.nanmax([r["da07"] for r in rows[:2]]))
    def fwd_res(x):
        P = m.perf(0.97*clmax, x)
        if VW.flies(P, 0.97*clmax, 90) == "elevon": return -1.0        # (no trim there)
        return P["de"] + th - da                                     # >= 0: the up-elevon left for roll
    lo, hi = xnp - 0.45*c, xnp
    if fwd_res(lo) >= 0:
        xf = lo
    else:
        for _ in range(14):
            mid = (lo + hi)/2
            lo, hi = (lo, mid) if fwd_res(mid) >= 0 else (mid, hi)
        xf = hi
    # aft: static margin and short-period damping
    x_sm = xnp - a.sm_min/100*c
    x_sm_f = x_sm + sae_np_shift                                     # the flexible NP at V_D (shift < 0: forward)
    def zsp(x):
        D = VW.derivs(m, sc["cl_design"], x); M = VW.modes(m, x, sc["cl_design"], D)
        sp = [t for t in M["lon"] if t[0] == "short period"]
        return sp[0][3] if sp else 1.0
    lo, hi = xnp - 0.30*c, xnp - 0.005*c
    if zsp(hi) >= 0.35:
        x_z = hi
    else:
        for _ in range(10):
            mid = (lo + hi)/2
            lo, hi = (mid, hi) if zsp(mid) >= 0.35 else (lo, mid)
        x_z = lo
    xa = min(x_sm, x_sm_f, x_z)
    gov = "static margin" if xa == x_sm else "static margin on the flexible wing at V_D" if xa == x_sm_f else "short-period damping"
    batt = lambda x: (x*sc["AUW"] - sc["MX"])/sc["m_batt"]
    return dict(np=xnp, fwd=xf, aft=xa, aft_gov=gov, x_sm=x_sm, x_sm_f=x_sm_f, x_zeta=x_z, da=da, clmax=clmax, vs=vs, throw=th,
                tgt=sc["CG_TGT"], built=sc["CG_BUILT"], b_fwd=batt(xf), b_aft=batt(xa), b_tgt=batt(sc["CG_TGT"]),
                b_built=sc["X_BATT_BUILT"], sm_fwd=(xnp - xf)/c*100, sm_aft=(xnp - xa)/c*100, mac=c)


# ---------------------------------------------------------------- 4 stall progression
def stall_ratio(m, xcg, CL, V=None, bank=0.0):
    """cl / cl_max per strip (local speed in a turn), the strip y (mm, + right), the trim"""
    sc = m.sc; L = m.lin(xcg); b, c = sc["span"]/1000, sc["MAC"]/1000
    n = 1/math.cos(math.radians(bank))
    V = V or m.V(CL, n)
    if bank == 0:
        P = m.perf(CL, xcg, V=V)
        return P["X"]["strip_cl"]/P["s"]["clmax"], L["R0"]["strip_y"], P, 0.0
    Om = G0*math.tan(math.radians(bank))/V
    qh = Om*math.sin(math.radians(bank))*c/(2*V); rh = Om*math.cos(math.radians(bank))*b/(2*V)
    al, de, dr, X = m.trim(CL, xcg, qh)
    da = 0.0
    for _ in range(3):                                               # aileron for Cl = 0 (VLM deg)
        R0 = m.run(al, de, d_a=da, qh=qh, rh=rh, xcg=xcg); R1 = m.run(al, de, d_a=da + 1.0, qh=qh, rh=rh, xcg=xcg)
        dcl = R1["Cl"] - R0["Cl"]
        if abs(dcl) < 1e-9: break
        da = da - R0["Cl"]/dcl
    R = m.run(al, de, d_a=da, qh=qh, rh=rh, xcg=xcg)
    y = R["strip_y"]/1000
    vl = 1 - rh*2*y/b                                                # local speed / V (turn to the right: the left wing is outside)
    cl = R["strip_cl"]/vl**2
    da_real = float(m.el.real(de + da) - m.el.real(de - da))/2
    s = m.strips(L, dict(strip_cl=cl), V, dr, d_a=da_real)
    return cl/s["clmax"], R["strip_y"], dict(alpha=al, de=dr, da=da_real, V=V), da_real


def stall_prog(m, xcg):
    sc = m.sc; hs = sc["span"]/2
    def onset(bank):
        lim = VW.el_limit(sc)
        def check(CL):
            r, _, P, _ = stall_ratio(m, xcg, CL, bank=bank)
            return "elevon" if not (np.isfinite(P["de"]) and abs(P["de"]) <= lim and abs(P["alpha"]) < 30) else "stall" if np.max(r) >= 1 else ""
        return VW.highest_cl(check)
    out = {}
    for bank in (0.0, 45.0):
        CLs, gov = onset(bank)
        r, y, P, da = stall_ratio(m, xcg, CLs, bank=bank)
        k = int(np.argmax(r)); eta = np.abs(y)/hs
        tip = float(np.max(r[np.abs(eta) > 0.75])) if (np.abs(eta) > 0.75).any() else float("nan")
        curves = []
        for f in ((0.6, 0.8, 0.9, 1.0) if bank == 0 else (1.0,)):
            rr, yy, _, _ = stall_ratio(m, xcg, f*CLs, bank=bank)
            curves.append((f, yy/hs, rr))
        out[bank] = dict(gov=gov, CL=CLs, eta=float(eta[k]), side="right" if y[k] > 0 else "left", tip=tip, V=P["V"], curves=curves,
                         de=P["de"], da=da)
    return out


# ---------------------------------------------------------------- 5 adverse yaw / differential
def roll_yaw(m, xcg, CL, u=5.0):
    """yaw in a steady roll for an up-going deflection u (real deg) and down-going k u, k = 1 .. 0"""
    sc = m.sc; al, de, dr, X0 = m.trim(CL, xcg); V = m.V(CL); L = m.lin(xcg)
    ca, sa = math.cos(math.radians(al)), math.sin(math.radians(al))
    st = lambda R: (R["Cl"]*ca + R["Cn"]*sa, -R["Cl"]*sa + R["Cn"]*ca)
    D = VW.derivs(m, CL, xcg)
    R0 = m.run(al, de, xcg=xcg); s0 = m.strips(L, X0, V, dr)
    rows = []
    for k in (1.0, 0.8, 0.6, 0.5, 0.4, 0.3, 0.2, 0.0):
        eR, eL = float(m.el.eff(dr - u)), float(m.el.eff(dr + k*u))  # right up, left down
        R = m.run(al, (eR + eL)/2, d_a=(eL - eR)/2, xcg=xcg)
        Xd = dict(strip_cl=R["strip_cl"])
        s = m.strips(L, Xd, V, dr + (k*u - u)/2, d_a=(u + k*u)/2)
        Cl, Cn = st(R)[0] - st(R0)[0], st(R)[1] - st(R0)[1]
        Cn += s["CN_P"] - s0["CN_P"]
        ph = -Cl/D["CLP"]
        Cnr = Cn + D["CNP"]*ph
        rows.append(dict(k=k, Cl=Cl, Cn=Cn, phat=ph, Cn_roll=Cnr))
    return dict(CL=CL, V=V, rows=rows, D=D)


# ---------------------------------------------------------------- 6 circling polar
def circling(m, xcg, clmax):
    sc = m.sc; c = sc["MAC"]/1000; out = []
    for bank in (15, 25, 35, 45, 55):
        ph = math.radians(bank); n = 1/math.cos(ph); pts = []
        for CL in np.linspace(0.35, 0.95*clmax, 8):
            V = m.V(CL, n); qh = G0*math.sin(ph)*math.tan(ph)/V*c/(2*V)
            try:
                P = m.perf(CL, xcg, V=V, n=n, qh=qh)
            except Exception:
                continue
            if VW.flies(P, CL, VW.el_limit(sc)):
                continue
            w = V*P["CD"]/P["CL"]/math.cos(ph)
            R = V*V/(G0*math.tan(ph))
            pts.append((R, w, V, CL))
        out.append(dict(bank=bank, pts=pts))
    return out


# ---------------------------------------------------------------- report
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design"); ap.add_argument("--out", default=None)
    ap.add_argument("--nlim", type=float, default=5.0); ap.add_argument("--nneg", type=float, default=2.5)
    ap.add_argument("--sf", type=float, default=1.5); ap.add_argument("--vd", type=float, default=25.0)
    ap.add_argument("--clmin", type=float, default=-0.35)
    ap.add_argument("--servo-torque", type=float, default=0.2, help="servo torque (N m, ASSUMED) as tools/aeroelastic.py")
    ap.add_argument("--servo-deg", type=float, default=3.0)
    ap.add_argument("--torque-margin", type=float, default=1.5, help="servo torque needed = hinge moment x this")
    ap.add_argument("--sm-min", type=float, default=4.0, help="smallest static margin (%% MAC) for the aft CG limit")
    ap.add_argument("--gust", type=float, default=5.0, help="design gust (m/s, 1-cos peak) as tools/fem_wing.py")
    ap.add_argument("--zeta-s", type=float, default=0.02, help="structural damping ratio of the elastic modes (gust response, ASSUMED)")
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    import design_io; design_io.need_controls(a.design)  # noqa: E702
    name = os.path.splitext(os.path.basename(a.design))[0]
    a.out = a.out or os.path.join(ROOT, "output", name, "report"); os.makedirs(a.out, exist_ok=True)
    rep = os.path.join(ROOT, "output", name, "report")
    D = F.Design(a.design, argparse.Namespace(**dict(vars(a), out=rep))); sc = D.sc
    env = F.envelope(D, a)
    m = VW.Model(a.design, 12, 40, loaded=False)          # as built: the elastic deformation is computed here
    AEx = AE.export_ae(a.design)
    surfs = [AE.Surface(D, AEx, "el", a)] + ([AE.Surface(D, AEx, "fp", a)] if sc.get("flaperon") else [])
    hs = {S.surf: sorted(S.hs) for S in surfs}
    model = AE.Aeroelastic(D, m, surfs, hs, a, mode="clamp", rods=AE.rods_of(D))
    glider = not m.sc.get("motor", 1)
    print(f"{name}: static aeroelastic trim ...", flush=True)
    T = static_trim(D, m, model, a, env)
    r_vd = T["rows"][-1]
    print(f"  V_D: elevon {r_vd['d_r']:+.1f} (rigid) -> {r_vd['d_f']:+.1f} (flexible), NP {r_vd['np_r']:.1f} -> {r_vd['np_f']:.1f}, "
          f"tip twist {r_vd['tip_tw']:+.2f} deg; root bending at +{a.nlim:g} g: x {T['rbm_ratio']:.3f}", flush=True)
    print("  servo torque ...", flush=True)
    SV = servo_torque(D, m, surfs, a, env)
    for s in SV:
        print(f"  {s['surf']}: needs {s['need']:.3f} N m; stalls the {a.servo_torque:g} N m servo at {s['d_stall']:.1f} deg at V_D", flush=True)
    print("  CG envelope ...", flush=True)
    CG = cg_envelope(m, a, D, r_vd["np_f"] - r_vd["np_r"])
    print(f"  CG {CG['fwd']:.1f} .. {CG['aft']:.1f} (NP {CG['np']:.1f}; target {CG['tgt']:.1f}, built {CG['built']:.1f})", flush=True)
    print("  stall progression ...", flush=True)
    ST = stall_prog(m, m.sc["CG_TGT"])
    print(f"  stall onset eta {ST[0.0]['eta']:.2f} (tip at {ST[0.0]['tip']:.2f} of cl_max); 45 deg turn: eta {ST[45.0]['eta']:.2f} {ST[45.0]['side']}", flush=True)
    print("  roll / adverse yaw ...", flush=True)
    RY = [roll_yaw(m, m.sc["CG_TGT"], sc["cl_design"]), roll_yaw(m, m.sc["CG_TGT"], min(0.8*CG["clmax"], 0.9))]
    CI = circling(m, m.sc["CG_TGT"], CG["clmax"]) if glider else None
    print("  tumbling ...", flush=True)
    TU = FD.tumbling(m, CG, a.quick)
    for r in TU["rows"]:
        print(f"  {r['name']}: X {r['x']:.1f}, tumble from {r['thr']:.0f} deg/s, tail slide {'tumbles' if r['slide'] else 'recovers'}", flush=True)
    print("  gust response ...", flush=True)
    sym = AE.Aeroelastic(D, m, surfs, hs, a, mode="sym", rods=AE.rods_of(D))
    GU = FD.gust_study(D, m, sym, model, StaticAE(D, m, model, sc["CG"]), trim_flex, a, env, a.quick)
    for r in GU["rows"]:
        print(f"  V {r['V']:.1f}: dn Pratt {r['pratt']:.2f}, rigid {r['dn_r']:.2f}, flexible {r['dn_f']:.2f}; root bending as in a {r['n_rbm']:.2f} g pull", flush=True)
    write(a, D, m, env, T, SV, CG, ST, RY, CI, glider, TU, GU)


def zero_cross(rows, key):
    for r0, r1 in zip(rows[:-1], rows[1:]):
        if r0[key] < 0 <= r1[key]:
            t = -r0[key]/(r1[key] - r0[key]); return r0["k"] + t*(r1["k"] - r0["k"])
    return None


def write(a, D, m, env, T, SV, CG, ST, RY, CI, glider, TU=None, GU=None):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    sc = D.sc; name = D.name; out = a.out; c = sc["MAC"]
    rows = T["rows"]; vd = a.vd
    # ---- figures
    fig, ax = plt.subplots(1, 3, figsize=(13, 3.8))
    V = [r["V"] for r in rows]
    ax[0].plot(V, [r["d_r"] for r in rows], color=PAL[0], lw=2, marker="o", ms=4, label="rigid wing")
    ax[0].plot(V, [r["d_f"] for r in rows], color=PAL[1], lw=2, marker="o", ms=4, label="flexible wing")
    ax[0].set(xlabel="V (m/s)", ylabel="elevon trim (°, + TE down)", title="Elevon trim, n = 1"); ax[0].legend(fontsize=8)
    ax[1].plot(V, [r["sm_r"] for r in rows], color=PAL[0], lw=2, marker="o", ms=4, label="rigid wing")
    ax[1].plot(V, [r["sm_f"] for r in rows], color=PAL[1], lw=2, marker="o", ms=4, label="flexible wing")
    ax[1].set(xlabel="V (m/s)", ylabel="static margin (% MAC)", title=f"Static margin at the built CG"); ax[1].legend(fontsize=8)
    o = np.argsort(T["y"])
    ax[2].plot(T["y"][o]*1000, T["l_rigid"][o], color=PAL[0], lw=2, label="rigid wing")
    ax[2].plot(T["y"][o]*1000, T["l_flex"][o], color=PAL[1], lw=2, label="flexible wing")
    ax[2].set(xlabel="y (mm)", ylabel="lift (N/m)", title=f"Span loading at +{a.nlim:g} g, V_D {vd:g} m/s"); ax[2].legend(fontsize=8)
    for x in ax: style(x)
    fig.tight_layout(); fig.savefig(os.path.join(out, "flight_trim.png"), dpi=120); plt.close(fig)
    fig, ax = plt.subplots(1, 2, figsize=(12, 3.8), sharey=True)
    for i, (f, eta, r) in enumerate(ST[0.0]["curves"]):
        k = eta > 0; oo = np.argsort(eta[k])
        ax[0].plot(eta[k][oo], r[k][oo], color=PAL[i], lw=2, label=f"CL {f*ST[0.0]['CL']:.2f}")
    ax[0].axhline(1, color="#66727f", lw=1, ls="--")
    ax[0].set(xlabel="η (half span)", ylabel="cl / cl_max", title="Straight flight, trimmed"); ax[0].legend(fontsize=8)
    _, eta, r = ST[45.0]["curves"][0]
    for j, (sel, lab) in enumerate(((eta > 0, "inner wing (right)"), (eta < 0, "outer wing (left)"))):
        oo = np.argsort(np.abs(eta[sel]))
        ax[1].plot(np.abs(eta[sel])[oo], r[sel][oo], color=PAL[j], lw=2, label=lab)
    ax[1].axhline(1, color="#66727f", lw=1, ls="--")
    ax[1].set(xlabel="η (half span)", title=f"45° turn to the right, CL {ST[45.0]['CL']:.2f}"); ax[1].legend(fontsize=8)
    for x in ax: style(x)
    fig.tight_layout(); fig.savefig(os.path.join(out, "flight_stall.png"), dpi=120); plt.close(fig)
    fig, ax = plt.subplots(figsize=(6.5, 3.8))
    for i, R in enumerate(RY):
        ax.plot([r["k"] for r in R["rows"]], [r["Cn_roll"]*1e3 for r in R["rows"]], color=PAL[i], lw=2, marker="o", ms=4,
                label=f"CL {R['CL']:.2f} ({R['V']:.1f} m/s)")
    ax.axhline(0, color="#66727f", lw=1)
    ax.invert_xaxis()
    ax.set(xlabel="down-going / up-going deflection", ylabel="yaw in a steady roll (Cn × 1000, + proverse)",
           title="Aileron differential, 5° up-going"); ax.legend(fontsize=8); style(ax)
    fig.tight_layout(); fig.savefig(os.path.join(out, "flight_roll.png"), dpi=120); plt.close(fig)
    if CI:
        fig, ax = plt.subplots(figsize=(7, 4.2))
        for i, b in enumerate(CI):
            p = sorted(b["pts"])
            if p:
                ax.plot([q[0] for q in p], [q[1] for q in p], color=PAL[i], lw=2, marker="o", ms=4, label=f"bank {b['bank']}°")
        ax.set(xlabel="turn radius (m)", ylabel="sink rate (m/s)", title="Circling polar (trimmed)", xlim=(0, 120))
        ax.invert_yaxis(); ax.legend(fontsize=8); style(ax)
        fig.tight_layout(); fig.savefig(os.path.join(out, "flight_circling.png"), dpi=120); plt.close(fig)

    fj = os.path.join(out, "fem.json")
    FEMJ = json.load(open(fj)) if os.path.exists(fj) else None
    if TU:
        fig, ax = plt.subplots(1, 3, figsize=(13, 3.8))
        al, cm = TU["hist"]["cm360"]
        ax[0].plot(al, cm, color=PAL[0], lw=2); ax[0].axhline(0, color="#66727f", lw=1)
        ax[0].set(xlabel="α (°)", ylabel="Cm about the CG (as built)", title="Pitching moment over ±180° (no rotation)")
        for i, (key, lab) in enumerate((("slide", "tail slide"), ("pitch", f"pitch-up {TU['hist']['q_show']:.0f}°/s at the stall"))):
            h = TU["hist"][key]
            ax[1].plot(h["t"], (h["y"][3] - h["y"][3][0])/(2*math.pi), color=PAL[i], lw=2, label=lab)
        ax[1].set(xlabel="t (s)", ylabel="pitch rotation (revolutions)", title="As built: time histories"); ax[1].legend(fontsize=8)
        xs = [r["sm"] for r in TU["rows"]]; th = [min(r["thr"], 1600) for r in TU["rows"]]
        ax[2].plot(xs, th, color=PAL[1], lw=2, marker="o", ms=5)
        for r in TU["rows"]:
            ax[2].annotate(r["name"], (r["sm"], min(r["thr"], 1600)), fontsize=7, xytext=(3, 3), textcoords="offset points")
        ax[2].axhline(1500, color="#66727f", lw=1, ls=":")
        ax[2].invert_xaxis()
        ax[2].set(xlabel="static margin (% MAC)", ylabel="pitch rate that starts a tumble (°/s)", title="Tumble threshold (top: none up to 1500°/s)",
                  ylim=(0, 1700))
        for x in ax: style(x)
        fig.tight_layout(); fig.savefig(os.path.join(out, "flight_tumble.png"), dpi=120); plt.close(fig)
    if GU:
        fig, ax = plt.subplots(1, 2, figsize=(12, 4))
        g = max(GU["rows"], key=lambda r: r["V"]); fr, rr = g["hist"]
        ax[0].plot(rr["t"], 1 + rr["dn"], color=PAL[0], lw=2, label="load factor, rigid")
        ax[0].plot(fr["t"], 1 + fr["dn"], color=PAL[1], lw=2, label="load factor at the fuselage, flexible")
        ax[0].plot(fr["t"], 1 + fr["rbm"]/abs(g["dMdn"]), color=PAL[2], lw=2, ls="--", label="root bending as an equivalent load factor, flexible")
        ax[0].set(xlabel="t (s)", ylabel="n", title=f"{GU['U']:g} m/s gust, H {g['H']:g} MAC, at {g['V']:g} m/s"); ax[0].legend(fontsize=8)
        Vv = [r["V"] for r in GU["rows"]]
        ax[1].plot(Vv, [1 + r["pratt"] for r in GU["rows"]], color=PAL[0], lw=2, ls=":", label="static (Pratt), the FEM's gust line")
        ax[1].plot(Vv, [1 + r["dn_r"] for r in GU["rows"]], color=PAL[0], lw=2, marker="o", ms=4, label="dynamic, rigid")
        ax[1].plot(Vv, [1 + r["dn_f"] for r in GU["rows"]], color=PAL[1], lw=2, marker="o", ms=4, label="dynamic, flexible (fuselage)")
        ax[1].plot(Vv, [r["n_rbm"] for r in GU["rows"]], color=PAL[2], lw=2, marker="s", ms=4, label="root bending, flexible (equivalent n)")
        ax[1].plot(Vv, [1 - r["dn_f"] for r in GU["rows"]], color=PAL[1], lw=1, ls="--")
        ax[1].plot(Vv, [1 - r["pratt"] for r in GU["rows"]], color=PAL[0], lw=1, ls=":")
        if FEMJ:
            ax[1].axhline(FEMJ["n_pos"], color="#ec4647", lw=1.2, label=f"structural limit +{FEMJ['n_pos']:.1f} / −{FEMJ['n_neg']:.1f} g (FEM)")
            ax[1].axhline(-FEMJ["n_neg"], color="#ec4647", lw=1.2)
        ax[1].set(xlabel="V (m/s)", ylabel="n", title=f"Gust lines, {GU['U']:g} m/s (worst gust length)"); ax[1].legend(fontsize=7)
        for x in ax: style(x)
        fig.tight_layout(); fig.savefig(os.path.join(out, "flight_gust.png"), dpi=120); plt.close(fig)

    # ---- markdown
    r1, rD = rows[0], rows[-1]
    L = [f"# {name}: flight checks", "",
         f"Generated by `tools/flight_checks.py` (VLM + the FEM wing of the [aeroelastic model](aeroelastic.md)). Back to the [design report](README.md).", "",
         "## Summary", "", "| check | result | judgement |", "|---|---|---|"]
    # tuck: the flexible wing needs more nose-up (TE-up) elevon at speed, or its static margin is gone
    dd = rD["d_f"] - rD["d_r"]
    tuck = rD["sm_f"] < a.sm_min or dd < -2
    judge = ("**the wing tucks at speed**" if dd < -2 else f"**static margin below {a.sm_min:g} % at V_D**" if rD["sm_f"] < a.sm_min
             else "the elevon loses effectiveness at speed (more deflection for the same trim); no tuck" if dd > 2 else "small: no tuck")
    L.append(f"| trim on the flexible wing at V_D {vd:g} m/s | elevon {rD['d_r']:+.1f}° → {rD['d_f']:+.1f}°, static margin {rD['sm_r']:.1f} → "
             f"{rD['sm_f']:.1f} %, tip twist {rD['tip_tw']:+.2f}° | {judge} |")
    th = CG["throw"]
    left2 = th - abs(T["d2_f"])
    L.append(f"| 2 g pull-up at V_D | elevon {T['d2_r']:+.1f}° rigid, {T['d2_f']:+.1f}° flexible (usable ±{th:g}°) | "
             + ("ok" if left2 > 5 else "**little elevon left**") + " |")
    L.append(f"| root bending at +{a.nlim:g} g, V_D: flexible / rigid | × {T['rbm_ratio']:.3f} | "
             + ("the FEM's rigid loads are conservative" if T["rbm_ratio"] <= 1.02 else f"**the FEM understates it by {(T['rbm_ratio'] - 1)*100:.0f} %**") + " |")
    for s in SV:
        nm = "elevon" if s["surf"] == "el" else "flaperon"
        ok = s["need"] <= a.servo_torque
        L.append(f"| {nm} servo torque (hinge moment × {a.torque_margin:g}) | {s['need']:.3f} N m; the assumed {a.servo_torque:g} N m servo reaches "
                 f"{s['d_stall']:.0f}° at V_D | " + ("ok" if ok else "**a stronger servo**") + " |")
    L.append(f"| CG range | X {CG['fwd']:.0f} … {CG['aft']:.0f} mm (SM {CG['sm_fwd']:.0f} … {CG['sm_aft']:.0f} %); target {CG['tgt']:.0f}, as built "
             f"{CG['built']:.0f} | " + ("as built inside" if CG["fwd"] <= CG["built"] <= CG["aft"] else "**as built outside**") + " |")
    s0, s45 = ST[0.0], ST[45.0]
    L.append(f"| stall onset (trimmed) | η {s0['eta']:.2f} at CL {s0['CL']:.2f}; the outer wing (η > 0.75) at {s0['tip']*100:.0f} % of its cl_max | "
             + ("**the up-elevon ends first**: too nose-heavy" if s0["gov"] == "elevon" else "root first: benign" if s0["eta"] < 0.6 and s0["tip"] < 0.95 else "**tip stall**: more washout or a less cambered tip") + " |")
    L.append(f"| stall onset, 45° turn | η {s45['eta']:.2f} of the {('inner' if s45['side'] == 'right' else 'outer')} wing at CL {s45['CL']:.2f} "
             f"({s45['V']:.1f} m/s) | " + ("the up-elevon ends first" if s45["gov"] == "elevon" else "benign" if s45["eta"] < 0.6 else "**the inner tip stalls first: spin entry**") + " |")
    k0 = [zero_cross(R["rows"], "Cn_roll") for R in RY]
    L.append(f"| adverse yaw in a roll | Cn {RY[0]['rows'][0]['Cn_roll']*1e3:+.2f} ×10⁻³ (cruise), {RY[1]['rows'][0]['Cn_roll']*1e3:+.2f} (slow) without differential | "
             + (f"vanishes with **{(1 - min(x for x in k0 if x is not None))*100:.0f} % differential**" if any(x is not None for x in k0) and RY[0]["rows"][0]["Cn_roll"] < 0
                else "proverse already" if RY[0]["rows"][0]["Cn_roll"] >= 0 else "differential alone does not cancel it") + " |")
    if CI:
        best = min(((q[1], q[0], b["bank"], q[2]) for b in CI for q in b["pts"]), default=None)
        r40 = []
        for b in CI:
            p = sorted(b["pts"])
            if p and p[0][0] <= 40 <= p[-1][0]:
                r40.append((float(np.interp(40, [q[0] for q in p], [q[1] for q in p])), b["bank"]))
        L.append(f"| circling | min sink {best[0]:.2f} m/s at {best[2]}° bank, radius {best[1]:.0f} m | "
                 + (f"in a 40 m thermal: {min(r40)[0]:.2f} m/s at {min(r40)[1]}°" if r40 else "") + " |")
    if TU:
        rb = [r for r in TU["rows"] if r["name"] == "as built"][0]
        tumbles = rb["slide"] or rb["thr"] < 600
        L.append(f"| tumbling (as built) | " + (f"a pitch-up at the stall tumbles from {rb['thr']:.0f}°/s" if math.isfinite(rb["thr"]) else
                 "no sustained tumble from a pitch-up at the stall up to 1500°/s") + f"; a tail slide {'tumbles' if rb['slide'] else 'recovers'} | "
                 + ("**tumble-prone**: move the CG forward" if tumbles else "tumble-resistant") + " |")
    if GU:
        gD = max(GU["rows"], key=lambda r: r["V"])
        lim = FEMJ["n_pos"] if FEMJ else a.nlim
        L.append(f"| {GU['U']:g} m/s gust at V_D (dynamic, flexible) | fuselage n {1 + gD['dn_f']:.1f} (rigid {1 + gD['dn_r']:.1f}, static Pratt "
                 f"{1 + gD['pratt']:.1f}); root bending as in a {gD['n_rbm']:.1f} g pull | "
                 + (f"**beyond the structural limit +{lim:.1f} g**: lower V_NE in turbulence" if gD["n_rbm"] > lim else "within the structural limit") + " |")
    L += ["", "## 1 Trim on the flexible wing", "", "![trim](flight_trim.png)", "",
          f"The FEM wing (shell effective) with the elevon on its hinges and the servo's stiffness deforms under the loads of each trimmed state; "
          f"the deformation changes the loads (steady strip aerodynamics scaled to the VLM's local lift slope). CG as built (X {sc['CG']:.1f}).", "",
          "| V (m/s) | α rigid / flex (°) | elevon rigid / flex (°) | NP rigid / flex (X mm) | static margin rigid / flex (%) | tip twist (°, + nose up) |",
          "|---:|---|---|---|---|---:|"]
    for r in rows:
        L.append(f"| {r['V']:.1f} | {r['a_r']:.2f} / {r['a_f']:.2f} | {r['d_r']:+.2f} / {r['d_f']:+.2f} | {r['np_r']:.1f} / {r['np_f']:.1f} | "
                 f"{r['sm_r']:.1f} / {r['sm_f']:.1f} | {r['tip_tw']:+.2f} |")
    L += ["", f"* A swept wing bending upward twists its tips nose-down: the tips (behind the CG) lose lift as the load grows, so the "
          f"neutral point moves forward with speed (here {rD['np_f'] - rD['np_r']:+.1f} mm at V_D) and the static margin shrinks. The elevon "
          "also twists the wing against itself (a TE-down elevon twists the wing nose-down, and the lift that twist removes opposes the "
          "elevon's own): at speed it needs more deflection for the same moment. **Tuck** is when the flexible wing needs more nose-up (TE-up) elevon at speed, or its "
          f"static margin is gone: here the trim moves {rD['d_f'] - rD['d_r']:+.1f}° and the margin is {rD['sm_f']:.1f} % at V_D.",
          f"* 2 g pull-up at V_D: elevon {T['d2_r']:+.1f}° (rigid) / {T['d2_f']:+.1f}° (flexible) of the usable ±{th:g}°.",
          f"* Root bending moment at +{a.nlim:g} g at V_D: flexible / rigid × {T['rbm_ratio']:.3f} (the FEM's limits use the rigid loading).", ""]
    L += ["## 2 Servo torque", "",
          f"Hinge moment of one surface from the VLM pressures aft of the hinge (the checked manoeuvre: α for n = 1 plus the deflection, viscous "
          f"effectiveness of the elevon polars). Servo ASSUMED {a.servo_torque:g} N m with {a.servo_deg:g}° of give at that torque "
          f"(`--servo-torque`, `--servo-deg`; a 1:1 linkage).", "",
          "| surface | case | V (m/s) | deflection (°) | hinge moment (N mm, + TE down) |", "|---|---|---:|---:|---:|"]
    for s in SV:
        for cc in s["cases"]:
            L.append(f"| {'elevon' if s['surf'] == 'el' else 'flaperon'} | {cc['case']} | {cc['V']:.1f} | {cc['d']:+g} | {cc['H']:+.0f} |")
    L += [""]
    for s in SV:
        nm = "Elevon" if s["surf"] == "el" else "Flaperon"
        L.append(f"* **{nm}**: needs **{s['need']:.3f} N m** ({a.torque_margin:g} × the largest hinge moment"
                 + (", at its inboard end" if s["fs"] else "") + f"). The assumed servo stalls at {s['d_stall']:.0f}° at V_D; "
                 f"blow-back at V_D with 10°: {s['blow']:.1f}° (servo + linkage stiffness {s['k_t']/1000:.2f} N m/rad).")
    L += ["", "Choose a servo by torque **and** by stiffness: the flutter analysis assumes a play-free, metal-gear servo (freeplay lowers the "
          "flutter speed, see [aeroelastics](aeroelastic.md)).", ""]
    L += ["## 3 CG envelope", "",
          "| limit | CG X (mm) | static margin (% MAC) | battery X (mm) | governed by |", "|---|---:|---:|---:|---|",
          f"| forward | {CG['fwd']:.1f} | {CG['sm_fwd']:.1f} | {CG['b_fwd']:.0f} | trimmed elevon at the stall (CL {0.97*CG['clmax']:.2f}) + {CG['da']:.0f}° "
          f"for roll within ±{th:g}° |",
          f"| target | {CG['tgt']:.1f} | {(CG['np'] - CG['tgt'])/c*100:.1f} | {CG['b_tgt']:.0f} | design (`target_sm`) |",
          f"| as built | {CG['built']:.1f} | {(CG['np'] - CG['built'])/c*100:.1f} | {CG['b_built']:.0f} | battery bay |",
          f"| aft | {CG['aft']:.1f} | {CG['sm_aft']:.1f} | {CG['b_aft']:.0f} | {CG['aft_gov']} |", "",
          f"VLM neutral point X {CG['np']:.1f} (rigid). Aft-limit candidates: static margin {a.sm_min:g} % → X {CG['x_sm']:.1f}; the same on the flexible "
          f"wing's NP at V_D → X {CG['x_sm_f']:.1f}; short-period damping 0.35 → X {CG['x_zeta']:.1f}. X is measured from the wing's root leading edge.", "",
          f"**Balance between X {CG['fwd']:.0f} and {CG['aft']:.0f} mm** (a {CG['aft'] - CG['fwd']:.0f} mm range); start at the target {CG['tgt']:.0f} "
          "and move aft only after test glides.", ""]
    L += ["## 4 Stall progression", "", "![stall](flight_stall.png)", "",
          f"Trimmed (elevon for Cm = 0, its cl_max from the deflected-elevon polars), CG at the target. Straight flight: the first section stalls "
          f"at η {s0['eta']:.2f} at CL {s0['CL']:.2f} ({m.V(s0['CL']):.1f} m/s, elevon {s0['de']:+.1f}°); the outer wing then uses "
          f"{s0['tip']*100:.0f} % of its cl_max. In a 45° turn to the right (n 1.41; the inner wing is slower, the aileron holds the bank: "
          f"{s45['da']:+.1f}°) the first stall is at η {s45['eta']:.2f} of the {('inner' if s45['side'] == 'right' else 'outer')} wing, CL {s45['CL']:.2f}.", "",
          "A root-first stall keeps roll control and drops the nose; a tip-first stall drops a wing. In a turn the inner tip is the critical one "
          "(slower, and its aileron is down).", ""]
    L += ["## 5 Roll: adverse yaw and aileron differential", "", "![roll](flight_roll.png)", "",
          "Yaw in a steady roll (5° up-going elevon on the right, the down-going one at k × 5°): induced yaw of the deflected elevons, yaw from "
          "the roll rate (Cn_p × the steady pb/2V) and the profile drag of the deflected elevons. Negative = adverse (the nose swings out of the turn).", "",
          "| k (down / up) | " + " | ".join(f"Cn × 10³ at CL {R['CL']:.2f}" for R in RY) + " | pb/2V at CL " + f"{RY[0]['CL']:.2f} |",
          "|---:|" + "---:|"*len(RY) + "---:|"]
    for i in range(len(RY[0]["rows"])):
        L.append(f"| {RY[0]['rows'][i]['k']:.1f} | " + " | ".join(f"{R['rows'][i]['Cn_roll']*1e3:+.2f}" for R in RY) + f" | {RY[0]['rows'][i]['phat']:.3f} |")
    kk = [x for x in k0 if x is not None]
    L += ["", ("* Adverse yaw vanishes at k = " + ", ".join(f"{x:.2f}" for x in kk) + f": set **{(1 - min(kk))*100:.0f} % aileron differential** "
               "(the down-going elevon moves that much less) in the transmitter's mixer or the flight controller's servo mixer. Differential "
               "costs some roll rate (pb/2V column)." if kk else
               "* Differential alone does not cancel the adverse yaw here: winglets / fins with rudders, or a yaw damper in the flight controller."
               if RY[0]["rows"][0]["Cn_roll"] < 0 else "* The yaw is proverse without differential: none needed."), ""]
    if CI:
        L += ["## 6 Circling polar", "", "![circling](flight_circling.png)", "",
              "Sink rate in a steady turn (trimmed polar at n = 1/cos φ with the turn's pitch rate; the aileron's drag is not included) over the "
              "turn radius.", "", "| bank (°) | min sink (m/s) | at radius (m) | V (m/s) | CL |", "|---:|---:|---:|---:|---:|"]
        for b in CI:
            if b["pts"]:
                q = min(b["pts"], key=lambda q: q[1])
                L.append(f"| {b['bank']} | {q[1]:.2f} | {q[0]:.0f} | {q[2]:.1f} | {q[3]:.2f} |")
        L += ["", "Thermals are 30–100 m across: the bank that gives the lowest sink at the radius the core needs is the one to fly.", ""]
    nsec = 7 if CI else 6
    if TU:
        L += [f"## {nsec} Tumbling", "", "![tumble](flight_tumble.png)", "",
              "A tailless aircraft can **tumble**: after a whip stall, a tail slide or a sharp pitch-up it rotates end over end and keeps "
              "rotating, the aerodynamic moment feeding the rotation (autorotation). The aircraft as a rigid body in the pitch plane (power off), "
              "each VLM strip with its own local flow over ±180°: attached, the VLM's lift slope and zero-lift angle at the strip's 3/4-chord "
              "point (calibrated to the VLM's neutral point and trim); separated, a flat plate (CN = CD90 sin α, CD90 "
              f"{TU['cd90']:.2f}) with the centre of pressure moving with α and the rotational circulation of a rotating plate (Andersen, "
              "Pesavento & Wang 2005: the term that drives tumbling plates); the strips' rotational damping. Pitch inertia from the VLM's mass "
              "model with the battery placed for each CG.", "",
              "| CG | X (mm) | static margin (% MAC) | Iyy (g m²) | pitch-up at the stall: tumbles from | tail slide |", "|---|---:|---:|---:|---:|---|"]
        for r in TU["rows"]:
            L.append(f"| {r['name']} | {r['x']:.1f} | {r['sm']:.1f} | {r['Iyy']*1e3:.1f} | "
                     + (f"{r['thr']:.0f}°/s" if math.isfinite(r["thr"]) else "no tumble ≤ 1500°/s") + f" | {'**tumbles**' if r['slide'] else 'recovers'} |")
        L += ["", "* The threshold is the nose-up pitch rate at 1.05 × the stall speed (α trim + 6°) above which the aircraft ends in a "
              "sustained tumble (still turning ≥ 0.6 rev/s after 8 s); a stick-fixed (trimmed elevon), power-off entry. Tail slide: falling "
              "backwards at 3 m/s, nose 85° up.",
              f"* The model reproduces the tumbling of falling plates; the swept wing's own pitch damping (its strips far ahead of and behind "
              f"the CG) and a forward CG resist it. Strip-model Cm_q vs the VLM: the calibration matches the static moments exactly; the pitch "
              f"damping of the strip model is ~20 % below the VLM's ({TU['cmq_vlm']:.2f}): conservative.",
              "* Not modelled: dynamic stall (lags in separation and reattachment, which can feed a tumble), the motor's thrust and gyro, "
              "lateral coupling. A flight test at altitude with the CG at the aft limit (whip stall, tail slide) remains the proof.", ""]
        nsec += 1
    if GU:
        L += [f"## {nsec} Gust response", "", "![gust](flight_gust.png)", "",
              f"A 1-cos vertical gust (peak {GU['U']:g} m/s, gradient distance H, i.e. 2H long) flown through at speed V. The free flexible "
              "aircraft of the [aeroelastic model](aeroelastic.md): plunge and pitch, the FEM wing (bending and torsion at its masters) and "
              "the elevon on its hinges and drive; its 14 lowest in-vacuo modes, " + f"{a.zeta_s*100:g} % structural damping on the elastic ones "
              "(ASSUMED). Theodorsen strips on the VLM's local lift slopes: the non-circulatory forces (apparent mass) directly, the circulatory "
              "ones building up through Wagner's function, the gust's lift through Küssner's from the moment the gust reaches each strip's "
              "leading edge (the swept wing's tips last). Elevon stick-fixed. Each speed with "
              f"H = {', '.join(f'{h:g}' for h in GU['Hs'])} MAC; the table gives the worst (tuned) gust.", "",
              "| V (m/s) | static Δn (Pratt, K_g " + f"{GU['Kg']:.2f}) | dynamic Δn, rigid | dynamic Δn at the fuselage, flexible | root bending 1 g / per g (N m) | "
              "root bending peak as a load factor | pitch (°) | worst H (MAC) |", "|---:|---:|---:|---:|---:|---:|---:|---:|"]
        for r in GU["rows"]:
            L.append(f"| {r['V']:.1f} | {r['pratt']:.2f} | {r['dn_r']:.2f} | {r['dn_f']:.2f} | {r['M1']:.2f} / {r['dMdn']:.2f} | {r['n_rbm']:.2f} | {r['th']:.1f} | {r['H']:g} |")
        gD = max(GU["rows"], key=lambda r: r["V"])
        L += ["", f"* At V_D {gD['V']:g} m/s the root bending peaks as in a steady **{gD['n_rbm']:.1f} g** pull at that speed (1 + the peak increment / "
              f"the root moment per g: the load factor the wing structure sees), against the static gust line's 1 + {gD['pratt']:.1f}"
              + (f" and the FEM's structural limit +{FEMJ['n_pos']:.1f} g" if FEMJ else "") + ". This replaces the static gust lines of the "
              "FEM's V-n diagram: the Pratt formula assumes a rigid aircraft that only plunges.",
              "* The light wing loading makes the aircraft follow the gust: after the gust it moves upward through still air and the load "
              "factor swings negative almost as far as it went positive (both signs count). Short gusts excite the wing's first bending mode; "
              "the flexible wing then swings beyond the rigid aircraft's response.",
              "* The lift lag (Wagner) takes away some of the aerodynamic damping a quasi-steady model would give; the structural damping "
              "adds a little: together they change the peaks by a few % (on wing1860_fin_motor at 25 m/s: root bending 12.2 → 12.1 g). "
              "Still not modelled: compressibility (negligible here), 3D unsteady wake effects beyond the VLM's lift slopes, gust "
              "alleviation by the flight controller.", ""]
    L += ["## Method and assumptions", "",
          "* The flexible wing: clamped at the fuselage (the fuselage rigid); the trim corrections are the strip model's elastic increments, "
          "linear in α, elevon and n, added to the VLM's own trim equations. Servo stiffness as tools/aeroelastic.py.",
          "* Hinge moments: VLM pressures (inviscid) on the panels aft of the hinge with the viscous effective deflection; a real hinge gap and "
          "the TPU's own stiffness add a little.",
          f"* CG: the usable throw is ±{th:g}° (the mechanical throw, at most the ±20° of the elevon polars); the roll reserve is the aileron for "
          "pb/2V = 0.07 near the stall.",
          "* Stall: the first strip at its cl_max (NeuralFoil polars of the blended sections, the deflected-elevon polars on the elevons); "
          "linear VLM loading up to it (no post-stall).", ""]
    open(os.path.join(out, "flight.md"), "w").write("\n".join(L) + "\n")
    fails = []
    if tuck: fails.append("tuck at V_D" if rD["d_f"] - rD["d_r"] < -2 else f"static margin {rD['sm_f']:.1f} % on the flexible wing at V_D")
    if T["rbm_ratio"] > 1.05: fails.append(f"flexible root bending x {T['rbm_ratio']:.2f}")
    for s in SV:
        if s["need"] > a.servo_torque: fails.append(f"{'elevon' if s['surf'] == 'el' else 'flaperon'} servo needs {s['need']:.2f} N m")
    if not (CG["fwd"] <= CG["built"] <= CG["aft"]): fails.append("CG as built outside the envelope")
    if s0["eta"] >= 0.6 or s0["tip"] >= 0.95: fails.append("tip stall")
    if TU:
        rb = [r for r in TU["rows"] if r["name"] == "as built"][0]
        if rb["slide"] or rb["thr"] < 600: fails.append("tumble-prone as built")
    if GU and FEMJ:
        gD = max(GU["rows"], key=lambda r: r["V"])
        if gD["n_rbm"] > FEMJ["n_pos"]: fails.append(f"{GU['U']:g} m/s gust at V_D: root bending as in a {gD['n_rbm']:.1f} g pull > structural limit")
    json.dump(dict(design=name, vd=vd, trim_vd=dict(d_r=rD["d_r"], d_f=rD["d_f"], sm_r=rD["sm_r"], sm_f=rD["sm_f"], np_shift=rD["np_f"] - rD["np_r"],
                                                     tip_tw=rD["tip_tw"]), d2=[T["d2_r"], T["d2_f"]], rbm_ratio=T["rbm_ratio"],
                   servo=[dict(surf=s["surf"], need=s["need"], d_stall=s["d_stall"], blow=s["blow"]) for s in SV],
                   cg=dict(fwd=CG["fwd"], aft=CG["aft"], gov=CG["aft_gov"], tgt=CG["tgt"], built=CG["built"], np=CG["np"],
                           b_fwd=CG["b_fwd"], b_aft=CG["b_aft"]),
                   stall=dict(eta=s0["eta"], CL=s0["CL"], tip=s0["tip"], eta45=s45["eta"], side45=s45["side"]),
                   differential=[None if x is None else 1 - x for x in k0], cn_roll=[R["rows"][0]["Cn_roll"] for R in RY],
                   circling=[dict(bank=b["bank"], min_sink=min(q[1] for q in b["pts"]), radius=min(b["pts"], key=lambda q: q[1])[0])
                             for b in CI if b["pts"]] if CI else None, fails=fails, servo_torque=a.servo_torque,
                   tumble=[dict(name=r["name"], x=r["x"], sm=r["sm"], thr=r["thr"] if math.isfinite(r["thr"]) else None, slide=r["slide"])
                           for r in TU["rows"]] if TU else None,
                   gust=dict(U=GU["U"], rows=[dict(V=r["V"], pratt=r["pratt"], dn_r=r["dn_r"], dn_f=r["dn_f"], n_rbm=r["n_rbm"], H=r["H"])
                                             for r in GU["rows"]]) if GU else None),
              open(os.path.join(out, "flight.json"), "w"), indent=1, default=float)
    print(f"flight -> {out}/flight.md (+ flight_*.png, flight.json)" + (f"; {', '.join(fails)}" if fails else ""))


if __name__ == "__main__":
    main()
