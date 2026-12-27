#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Motor, propeller and battery selection for a powered design (not for gliders).

Every motor of tools/data/motors.csv (or --motors file.csv) with every folding propeller (diameter x pitch) on the
design's battery (or --cells 2,3,4) is flown through the design's speed range:

  * propeller: blade-element momentum theory (BEMT, 2 blades, Prandtl tip loss, no swirl) of a generic folding
    blade (chord distribution of common folding blades, constant geometric pitch, a cambered thin section with
    low-Reynolds drag and post-stall); thrust and power coefficients CT(J), CP(J) at the operating Reynolds number,
    an installation factor for the pusher behind the fuselage (--install). The section is calibrated to the measured
    CT, CP of 40 Aero-Naut CAM folding props (UIUC Propeller Data Site)
  * motor: the three-constant model (kV, winding resistance Rm, no-load current I0); battery: loaded cell voltage
    and internal resistance (from the capacity); ESC resistance; full throttle: motor torque = propeller torque
  * aircraft: the design's trimmed drag polar (lifting line, as built; data.json of `make diagrams`) at the new
    take-off mass. The mass follows the choice: motor + folding prop (+ spinner/adapter) + ESC (sized for the
    current) + battery (cells x capacity), and the CG: the motor sits at the tail, so a heavier one moves the CG
    aft; the battery moves forward in its bay as far as it can, the rest is nose ballast (counted in the mass)
  * per combination: static thrust, thrust-to-weight, best climb rate and its speed, level top speed, currents
    (static: the motor / battery / ESC limit), loiter (minimum battery current) and cruise current, endurance
    and range on the usable capacity, propeller rpm (tip-speed limit of folding props)
  * requirements (options): static T/W >= --tw (hand launch), climb >= --climb, level top speed between
    --vtop-min (x cruise speed) and the dive speed V_D (the speed the structure and flutter were checked to:
    level flight must not exceed it), current within motor and battery (--c-rating), the prop diameter within the
    clearance to the wing's trailing edge (the engine's report check, prop_d over the range), rpm limit
  * choice: among the combinations that meet every requirement, the longest endurance (loiter); also the best
    climber and the lightest. The design's own setup is evaluated alike (it replaces the report's linear
    thrust assumption).

Writes output/<design>/report/propulsion.md (+ propulsion*.png, propulsion.json). --apply writes the chosen motor_kv,
motor_mass, prop_d, prop_pitch, static_thrust, battery_cells, battery_mass (if the cells change), motor_bolts,
motor_bolt_d, motor_shaft_d, esc_mass into the design file.

usage: .venv/bin/python tools/propulsion.py designs/wing1860_fin_motor.scad [--out output/<name>/report]
       [--tw 0.6 --climb 3 --vtop-min 1.6 --vd 25 --cells 3 --capacity 2200 --c-rating 25 --install 0.92] [--apply]
"""
import argparse, csv, json, math, os, re, shutil, subprocess, sys
from fwrun import run          # subprocess.run that reports failed commands
import design_io as D           # the design's propulsion_args
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TMP = os.path.join(os.environ.get("TMPDIR", "/tmp"), "propulsion"); os.makedirs(TMP, exist_ok=True)
RHO, G0, MU = 1.225, 9.81, 1.81e-5
IN = 0.0254
PAL = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]   # categorical, fixed order
INK, MUTE, GRID = "#1d2733", "#66727f", "#e3e7ec"


# ---------------------------------------------------------------- propeller: BEMT of a generic folding blade
XR = np.array([0.15, 0.25, 0.35, 0.5, 0.7, 0.85, 0.95, 1.0])          # r / R
CR = 1.49*np.array([0.110, 0.150, 0.165, 0.155, 0.125, 0.100, 0.075, 0.050])  # chord / R (folding blades, 2-blade; effective)
# The section constants below and the chord scale are fitted to the wind-tunnel data of 40 Aero-Naut CAM folding props, 9x4 -
# 16x8 in (UIUC Propeller Data Site, volume 3, J.B. Brandt, R.W. Deters, G.K. Ananda, O.D. Dantsker, M.S. Selig,
# https://m-selig.ae.illinois.edu/props/propDB.html): CT and CP from static to zero thrust, fitted on 10 props and checked on
# the others. Error at full test rpm: static CT median +1 %, in flight CT +2 %, CP +3 %; +-10 % from prop to prop (one
# standard deviation; the measured props scatter that much round a common trend). They are effective values: no swirl,
# nominal pitch, one airfoil. Small props (5x3, 5x4.3: not in the fit) come out 5 - 12 % low in static thrust.
NB = 2


def section(alpha, re, x=0.75):
    """effective blade section of a folding prop: cl, cd at alpha (rad to the nominal pitch line). The stall is gradual and
    delayed inboard by the rotation (Coriolis / centrifugal stall delay, Snel)"""
    a0, cla = math.radians(-5.43), 4.14
    als = math.radians(6.7) + math.radians(26.5)*np.clip(0.75 - x, 0, 0.6)/0.6    # stall: 6.7 deg at the tip, up to 33 deg at the hub
    ws = math.radians(4.05)                                       # ... blended over +- this
    cl_lin = cla*(alpha - a0)
    cl_ps = 2*np.sin(alpha)*np.cos(alpha)*1.51                    # flat plate after the stall
    w = 1/(1 + np.exp(-(alpha - als)/ws))                          # smooth stall blend
    wn = 1/(1 + np.exp((alpha + math.radians(8))/math.radians(1.5)))
    cl = (1 - w - wn)*cl_lin + (w + wn)*cl_ps
    cd0 = 0.56*(0.010 + 0.014*np.sqrt(1e5/np.maximum(re, 2e4)))
    cd = cd0 + 0.0187*(cl_lin - 0.5)**2*(1 - w - wn) + (w + wn)*(cd0 + 1.8*np.sin(alpha)**2)
    return cl, cd


def bemt(D, P, V, n, ne=24):
    """thrust (N) and torque (N m) of a D x P (m) 2-blade folding prop at V (m/s) and n (rev/s); arrays allowed"""
    R = D/2
    V = np.atleast_1d(np.asarray(V, float)); n = np.atleast_1d(np.asarray(n, float))
    V, n = np.broadcast_arrays(V, n)
    x = 0.15 + (1 - 0.15)*(np.arange(ne) + 0.5)/ne
    dr = R*(1 - 0.15)/ne
    r = x*R; c = np.interp(x, XR, CR)*R
    beta = np.arctan(P/(2*math.pi*r))
    Om = 2*math.pi*n[..., None]; Vv = V[..., None]
    U = Om*r
    # induced axial velocity v per element: blade-element thrust = momentum thrust (bisection)
    lo = np.full(U.shape, -0.45)*np.maximum(Vv, 1e-3); hi = np.full(U.shape, 1.0)*np.maximum(U, 1e-3)*0.5 + Vv
    def resid(v):
        Va = Vv + v
        phi = np.arctan2(Va, np.maximum(U, 1e-6))
        W2 = Va**2 + U**2
        re = RHO*np.sqrt(W2)*c/MU
        cl, cd = section(beta - phi, re, x)
        f = (NB*(R - r))/(2*r*np.maximum(np.sin(phi), 1e-4))
        F = 2/math.pi*np.arccos(np.clip(np.exp(-f), 0, 1))
        dTb = NB*0.5*RHO*W2*c*(cl*np.cos(phi) - cd*np.sin(phi))
        dTm = 4*math.pi*r*RHO*np.abs(Va)*v*np.maximum(F, 1e-3)
        dQ = NB*0.5*RHO*W2*c*(cl*np.sin(phi) + cd*np.cos(phi))*r
        return dTb - dTm, dTb, dQ
    for _ in range(48):
        mid = (lo + hi)/2
        g = resid(mid)[0]
        pos = g > 0
        lo = np.where(pos, mid, lo); hi = np.where(pos, hi, mid)
    _, dT, dQ = resid((lo + hi)/2)
    T = (dT*dr).sum(-1); Q = (dQ*dr).sum(-1)
    return T, Q


class Prop:
    """CT(J), CP(J) table of a D x P (inch) folding prop at a representative tip Reynolds number (--rpm scale)"""
    def __init__(self, d_in, p_in, n_ref=None):
        self.d_in, self.p_in = d_in, p_in
        self.D, self.P = d_in*IN, p_in*IN
        n_ref = n_ref or 0.55*self.rpm_max()/60                     # typical loaded rpm
        key = os.path.join(TMP, f"prop2_{d_in:g}x{p_in:g}_{n_ref:.0f}.npy")
        self.J = np.linspace(0, 1.35*p_in/d_in + 0.25, 40)
        if os.path.exists(key):
            ct, cp = np.load(key)
        else:
            T, Q = bemt(self.D, self.P, self.J*n_ref*self.D, np.full_like(self.J, n_ref))
            ct = T/(RHO*n_ref**2*self.D**4); cp = 2*math.pi*Q/(RHO*n_ref**2*self.D**5)
            np.save(key, np.array([ct, cp]))
        self.ct, self.cp = ct, cp

    def rpm_max(self):
        return 150000/self.d_in                                     # folding / electric props: ~150 000 / D(in) rpm

    def coef(self, J):
        return np.interp(J, self.J, self.ct), np.interp(J, self.J, self.cp)      # (beyond the table: windmilling, held)

    def mass(self):
        return 1.5 + 0.22*self.d_in**2                              # folding blades + yoke + spinner (g), ASSUMED


# ---------------------------------------------------------------- motor + battery + ESC
class Power:
    def __init__(self, m, cells, cap_mah, args):
        self.m = m; self.cells = cells; self.cap = cap_mah
        self.kv = m["kv"]*2*math.pi/60                              # rad/s per V
        # pack internal resistance (ohm), ASSUMED: LiPo 12 mOhm per cell at 2200 mAh (scaled with the capacity); Li-ion cells
        # (18650 / 21700, --li-ion or "Li-ion" in the design's battery comment) ~35 mOhm per cell at 3500 mAh
        self.Rb = cells*(0.035*(3500/cap_mah) if getattr(args, "li_ion", False) else 0.012*(2200/cap_mah))
        self.Re = 0.005                                              # ESC + wiring
        self.Vc = args.cell_v

    def full(self, prop, V, inst):
        """full throttle at airspeeds V: rpm, thrust (N), battery current (A), electric power (W)"""
        V = np.atleast_1d(V); Vb = self.cells*self.Vc
        Rt = self.m["Rm"] + self.Rb + self.Re
        lo = np.zeros_like(V); hi = np.full_like(V, self.kv*Vb)      # omega bracket
        for _ in range(50):
            w = (lo + hi)/2
            I = (Vb - w/self.kv)/Rt
            Qm = (I - self.m["I0"])/self.kv
            n = w/(2*math.pi); J = V/np.maximum(n*prop.D, 1e-6)
            ct, cp = prop.coef(J)
            Qp = cp*RHO*n**2*prop.D**5/(2*math.pi)
            big = Qm > Qp
            lo = np.where(big, w, lo); hi = np.where(big, hi, w)
        w = (lo + hi)/2; n = w/(2*math.pi); J = V/(n*prop.D)
        ct, cp = prop.coef(J)
        I = (Vb - w/self.kv)/Rt
        return dict(rpm=n*60, T=inst*ct*RHO*n**2*prop.D**4, I=I, P=I*Vb, Pshaft=cp*RHO*n**3*prop.D**5)

    def part(self, prop, V, Treq, inst):
        """part throttle: the battery current for thrust Treq (N) at V; nan where full throttle cannot give it"""
        V = np.atleast_1d(V); Treq = np.atleast_1d(Treq)/inst
        lo = np.full_like(V, 1.0); hi = np.full_like(V, prop.rpm_max()/60*1.5)
        for _ in range(50):
            n = (lo + hi)/2; J = V/(n*prop.D)
            ct, cp = prop.coef(J)
            T = ct*RHO*n**2*prop.D**4
            low = T < Treq
            lo = np.where(low, n, lo); hi = np.where(low, hi, n)
        n = (lo + hi)/2; J = V/(n*prop.D); ct, cp = prop.coef(J)
        w = 2*math.pi*n; Q = cp*RHO*n**2*prop.D**5/(2*math.pi)
        I = Q*self.kv + self.m["I0"]
        Vm = I*self.m["Rm"] + w/self.kv
        Pel = Vm*I/0.94                                              # ESC efficiency at part throttle
        Vb = self.cells*self.Vc
        Ib = Pel/np.maximum(Vb - 0.5*self.Rb*Pel/Vb, 0.1)
        ok = Vm <= Vb - Ib*(self.Rb + self.Re)
        return np.where(ok, Ib, np.nan), n*60


# ---------------------------------------------------------------- design data
def design_chain(path):
    out = []
    def visit(p):
        src = open(p).read()
        for m in re.finditer(r"^\s*include\s*<([^>]+)>", src, re.M):
            q = os.path.normpath(os.path.join(os.path.dirname(p), m.group(1)))
            if q.startswith(os.path.join(ROOT, "designs")) and os.path.exists(q):
                visit(q)
        out.append(p)
    visit(os.path.join(ROOT, path))
    return out


def battery_li_ion(design):
    """True if the design's battery comment names Li-ion cells ("Li-ion", "18650", "21700")"""
    li = False
    for p in design_chain(design):
        for l in open(p).read().splitlines():
            if re.match(r"\s*battery_mass\s*=", l):
                li = bool(re.search(r"li-?ion|18650|21700", l, re.I))
    return li


def battery_capacity(design, cells, mass):
    """mAh from the battery_mass comment of the design chain ("3S 2200"), else from the mass (~29 mg per mAh and cell)"""
    cap = None
    for p in design_chain(design):
        for l in open(p).read().splitlines():
            if re.match(r"\s*battery_mass\s*=", l):
                m = re.search(r"(\d)S\s*(\d{3,5})", l)
                cap = int(m.group(2)) if m else None
    return cap or round(mass/(0.029*cells)/50)*50


def prop_clearance(design):
    """clearance of the prop disc to the wing TE (mm) for diameters 3 .. 16 in (the report's check)"""
    scad = os.path.join(TMP, re.sub(r"\W", "_", design) + ".scad"); echo = scad[:-5] + ".echo"
    open(scad, "w").write(f"include <{os.path.join(ROOT, design)}>\npart = \"none\";\n"
                          "echo(str(\"PROPJSON \", [for (k = [6:32]) let(d = k*12.7) [d, CONE_X1 + mount_t + 32 - xte(min(d/2 + 5 - bw, S))]]));\n")
    js = os.environ.get("FW_ENGINE", "js") == "js" and shutil.which("node")
    cmd = ["node", os.path.join(ROOT, "web", "cli.mjs"), scad, "-o", echo] if js else ["openscad", "-o", echo, scad]
    run(cmd, capture_output=True, cwd=ROOT)
    m = re.search(r"PROPJSON (\[.*\])\"", open(echo).read())
    return np.array(json.loads(m.group(1))) if m else None


def polar(dj):
    """CD(CL) of the trimmed polar (as built): quadratic fit for extrapolation to low CL"""
    c = dj["polar_cols"]; P = np.array(dj["polar"])
    CL = P[:, c.index("CL")]; LD = P[:, c.index("LD_built")]; ok = P[:, c.index("cl_clmax")] < 1.0
    CD = CL/LD
    k = np.polyfit(CL[ok], CD[ok], 2)
    return lambda cl: np.polyval(k, cl), CL[ok].max()


# ---------------------------------------------------------------- evaluation of one combination
def evaluate(mo, prop, cells, cap, ctx, args, own=False):
    sc = ctx["sc"]
    pw = Power(mo, cells, cap, args)
    # mass: the design without its motor (+ prop), ESC and battery; then this choice
    m_motor = mo["mass"] + prop.mass() if not own else sc["motor_mass"]
    m_batt = sc["m_batt"]*cells/sc["battery_cells"]*cap/ctx["cap0"]
    st = pw.full(prop, np.array([0.0]), args.install)
    I0 = float(st["I"][0])
    esc_a = 10*math.ceil(1.2*I0/10) if not own else None
    m_esc = (4 + 0.8*esc_a) if esc_a else ctx["esc0"]
    base = sc["AUW"] - sc["motor_mass"] - ctx["esc0"] - sc["m_batt"]
    auw = base + m_motor + m_esc + m_batt
    # CG: motor at the tail; battery forward in its bay as far as needed; the rest as nose ballast
    xm, xb0 = ctx["x_motor"], sc["X_BATT"]
    mom = sc["AUW"]*sc["CG_BUILT"] + (m_motor - sc["motor_mass"])*xm + (m_esc - ctx["esc0"])*ctx["x_esc"] + (m_batt - sc["m_batt"])*xb0
    cg = mom/auw
    tgt = ctx["cg_tgt"]
    ballast = 0.0
    if cg > tgt:
        shift = min(xb0 - sc["BAY0"], (cg - tgt)*auw/m_batt)
        cg -= shift*m_batt/auw
        if cg > tgt + 1e-6:
            xn = ctx["x_nose"]
            ballast = auw*(cg - tgt)/(tgt - xn)
            ballast = max(0.0, ballast - ctx["ballast0"])          # the design's own shortfall is not this choice's
            auw += ballast
    W = auw/1000*G0
    # speeds
    S = sc["AREA"]/1e6; cdf = ctx["cd"]
    vs = sc["V_STALL"]*math.sqrt(auw/sc["AUW"])
    V = np.linspace(vs*1.05, max(args.vd*1.25, 30), 140)
    CL = 2*W/(RHO*V**2*S); Dr = 0.5*RHO*V**2*S*cdf(CL)
    F = pw.full(prop, V, args.install)
    climb = (F["T"] - Dr)*V/W
    kc = int(np.argmax(climb))
    over = F["T"] >= Dr
    vtop = float(V[over].max()) if over.any() else float("nan")
    if over.all():
        vtop = float(V[-1])                                          # beyond the sweep
    Ib, rpm = pw.part(prop, V, Dr, args.install)
    Ib = np.where(V < vs*1.15, np.nan, Ib)
    kl = int(np.nanargmin(Ib)) if np.isfinite(Ib).any() else 0
    v_cr = ctx["v_cruise"]*math.sqrt(auw/sc["AUW"])
    I_cr = float(np.interp(v_cr, V, Ib))
    usable = 0.8*cap/1000                                            # Ah
    endu = usable/Ib[kl]*60 if np.isfinite(Ib[kl]) else 0.0          # min
    rng = np.nanmax(usable/Ib*V*3.6) if np.isfinite(Ib).any() else 0.0   # km
    T0 = float(st["T"][0])
    rpm0 = float(st["rpm"][0])
    r = dict(motor=mo["name"], kv=mo["kv"], prop=f"{prop.d_in:g}x{prop.p_in:g}", d_in=prop.d_in, p_in=prop.p_in, cells=cells, cap=cap,
             auw=auw, m_motor=m_motor, m_esc=m_esc, esc_a=esc_a, m_batt=m_batt, ballast=ballast, T0=T0, tw=T0/W, I0=I0, P0=float(st["P"][0]),
             rpm0=rpm0, climb=float(climb[kc]), v_climb=float(V[kc]), vtop=vtop, v_loiter=float(V[kl]), I_loiter=float(Ib[kl]),
             v_cruise=v_cr, I_cruise=I_cr, rpm_loiter=float(rpm[kl]), rpm_cruise=float(np.interp(v_cr, V, rpm)),
             rpm_vd=float(np.interp(args.vd, V, F["rpm"])), m_prop=prop.mass(), endurance=float(endu), range=float(rng), V=V, T=F["T"], D=Dr, Ib=Ib, climb_curve=climb,
             vs=vs, own=own)
    # requirements
    fails = []
    if r["tw"] < args.tw: fails.append(f"T/W {r['tw']:.2f} < {args.tw:g}")
    if r["climb"] < args.climb: fails.append(f"climb {r['climb']:.1f} < {args.climb:g} m/s")
    vmin_top = args.vtop_min*v_cr
    if not (r["vtop"] >= vmin_top): fails.append(f"top speed {r['vtop']:.1f} < {vmin_top:.1f} m/s")
    if r["vtop"] > args.vd: fails.append(f"top speed {r['vtop']:.0f} > V_D {args.vd:g} m/s")
    if not own:
        if cells > mo["cells"]: fails.append(f"{cells}S > motor's {mo['cells']:.0f}S")
        if I0 > mo["Imax"]: fails.append(f"current {I0:.0f} A > motor {mo['Imax']:g} A")
        if r["P0"] > mo["Pmax"]: fails.append(f"power {r['P0']:.0f} W > motor {mo['Pmax']:g} W")
    if I0 > args.c_rating*cap/1000: fails.append(f"current {I0:.0f} A > battery {args.c_rating:g} C ({args.c_rating*cap/1000:.0f} A)")
    if rpm0 > prop.rpm_max(): fails.append(f"{rpm0:.0f} rpm > prop limit {prop.rpm_max():.0f}")
    if prop.d_in*IN*1000 > ctx["d_max"] + 0.1: fails.append(f"prop {prop.d_in:g}\" > clearance limit {ctx['d_max']/IN/1000:.1f}\"")
    if mo["can_d"] > ctx["cone_d"] + 4 and not own: fails.append(f"can {mo['can_d']:g} mm > tail cone {ctx['cone_d']:g} mm")
    r["fails"] = fails; r["ok"] = not fails
    return r


def self_check():
    """8x6 static coefficients in the range of the measured folding props of its P/D (UIUC: CT0 0.11-0.13, CP0 0.05-0.07)"""
    p = Prop(8, 6)
    ct, cp = p.coef(np.array([0.0]))
    assert 0.10 < ct[0] < 0.14 and 0.045 < cp[0] < 0.075, (ct, cp)
    eta = p.ct*p.J/np.maximum(p.cp, 1e-9)
    return float(ct[0]), float(cp[0]), float(eta[p.ct > 0].max()), float(p.J[np.argmax(p.ct < 0)] if (p.ct < 0).any() else p.J[-1])


# ---------------------------------------------------------------- main
def own_setup(design, out=None, motors_csv=None, install=0.92):
    """the design's own motor (its kV, the Rm / I0 class of the nearest catalogue motor), prop and battery, as used by
    main() for "design's own": the power model input of tools/vlm_eval.py's endurance / range objectives. Needs the
    design's data.json (make diagrams). None for gliders."""
    name = os.path.splitext(os.path.basename(design))[0]
    out = out or os.path.join(ROOT, "output", name, "report")
    sc = json.load(open(os.path.join(out, "data.json")))["sc"]
    if not sc.get("motor", 1):
        return None
    motors = [dict(r, **{k: float(r[k]) for k in ("kv", "Rm", "I0", "Imax", "Pmax", "mass", "can_d", "shaft_d", "cells")})
              for r in csv.DictReader(l for l in open(motors_csv or os.path.join(ROOT, "tools", "data", "motors.csv")) if not l.startswith("#"))]
    own_m = min(motors, key=lambda m: abs(m["kv"] - sc["motor_kv"])/sc["motor_kv"] + abs(m["mass"] + 15 - sc["motor_mass"])/max(sc["motor_mass"], 1))
    cells = int(sc["battery_cells"]); cap = battery_capacity(design, cells, sc["m_batt"]); li = battery_li_ion(design)
    return dict(motor=dict(kv=float(sc["motor_kv"]), Rm=own_m["Rm"], I0=own_m["I0"], name=f"{sc['motor_kv']:g} kV ({own_m['stator']}-class)"),
                d_in=float(round(sc["prop_d"]/25.4)), p_in=float(sc["prop_pitch"]), cells=cells, cap=float(cap), li_ion=li,
                cell_v=3.5 if li else 3.7, install=install, usable_ah=0.8*cap/1000)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design"); ap.add_argument("--out", default=None)
    ap.add_argument("--motors", default=os.path.join(ROOT, "tools", "data", "motors.csv"))
    ap.add_argument("--cells", default=None, help="cell counts to try, e.g. 2,3,4 (default: the design's)")
    ap.add_argument("--capacity", type=float, default=None, help="battery capacity (mAh; default from the design comment / mass)")
    ap.add_argument("--c-rating", type=float, default=None, help="battery continuous C rating (ASSUMED: LiPo 25, Li-ion 2.3)")
    ap.add_argument("--cell-v", type=float, default=None, help="loaded cell voltage (V; LiPo 3.7, Li-ion 3.5)")
    ap.add_argument("--li-ion", action="store_true", help="Li-ion cells (also when the design's battery comment says so)")
    ap.add_argument("--install", type=float, default=0.92, help="pusher installation factor on thrust (fuselage wake, blockage)")
    ap.add_argument("--tw", type=float, default=0.6, help="required static thrust / weight (hand launch)")
    ap.add_argument("--climb", type=float, default=3.0, help="required best climb rate (m/s)")
    ap.add_argument("--vtop-min", type=float, default=1.6, help="required level top speed (x cruise speed)")
    ap.add_argument("--vd", type=float, default=25.0, help="design dive speed (m/s): level top speed must stay below it")
    ap.add_argument("--diameters", default="5,6,7,8,9,10,11,12,13,14")
    ap.add_argument("--pitches", default="3,4,5,6,7,8,9,10")
    ap.add_argument("--objective", default="endurance", choices=["endurance", "climb", "mass"],
                    help="the choice among the combinations that meet the requirements")
    ap.add_argument("--apply", action="store_true")
    a = ap.parse_args(D.with_design_args("propulsion_args", positional=True))   # the design's propulsion_args, then the CLI
    name = os.path.splitext(os.path.basename(a.design))[0]
    a.out = a.out or os.path.join(ROOT, "output", name, "report")
    dj = json.load(open(os.path.join(a.out, "data.json")))
    sc = dj["sc"]
    if not sc.get("motor", 1):
        sys.exit(f"{name} is a glider (motor = false): no propulsion analysis")
    ct0, cp0, eta_max, j0 = self_check()
    print(f"{name}: prop model check 8x6: CT0 {ct0:.3f}, CP0 {cp0:.3f}, peak efficiency {eta_max:.2f}, zero thrust at J {j0:.2f}")
    cap0 = a.capacity or battery_capacity(a.design, int(sc["battery_cells"]), sc["m_batt"])
    a.li_ion = a.li_ion or battery_li_ion(a.design)
    a.c_rating = a.c_rating if a.c_rating is not None else (2.3 if a.li_ion else 25.0)   # e.g. a 3500 mAh 18650: 8 A
    a.cell_v = a.cell_v if a.cell_v is not None else (3.5 if a.li_ion else 3.7)
    cd, cl_hi = polar(dj)
    clr = prop_clearance(a.design)
    d_max = float(np.interp(0.0, -clr[:, 1], clr[:, 0])) if clr is not None and (clr[:, 1] >= 3).any() else 1e9
    if clr is not None:
        okd = clr[clr[:, 1] >= 3, 0]                                  # >= 3 mm to the wing TE
        d_max = float(okd.max()) if len(okd) else 0.0
    # the aeroelastic dive speed / flutter: level top speed must stay below V_D
    aj = os.path.join(a.out, "aeroelastic.json")
    flutter = json.load(open(aj)).get("v_flutter") if os.path.exists(aj) else None
    src = {}
    for p in design_chain(a.design):
        for l in open(p).read().splitlines():
            mm = re.match(r"\s*(esc_mass|esc_x|cone_d|mount_t|motor_bolts|motor_bolt_d|motor_shaft_d)\s*=\s*([^;]+);", l)
            if mm:
                src[mm.group(1)] = mm.group(2).strip()
            for q in re.finditer(r"(esc_mass|esc_x)\s*=\s*([-\d.]+)", l):
                src[q.group(1)] = q.group(2)
    esc0 = float(src.get("esc_mass", 30)); x_esc = float(src.get("esc_x", sc["CONE_X1"] - 100))
    # the design's own ballast shortfall (as built vs target), so a choice is charged only its own
    tgt = sc["CG_TGT"] + sc.get("np_shift", 0)
    fwd = sc["CG_BUILT"] - sc["m_batt"]*(sc["X_BATT"] - sc["BAY0"])/sc["AUW"]
    xn = sc["X_NOSE"] + 30
    ballast0 = max(0.0, sc["AUW"]*(fwd - tgt)/(tgt - xn))
    ctx = dict(sc=sc, cd=cd, cap0=cap0, esc0=esc0, x_esc=x_esc, x_motor=sc["CONE_X1"] + 15, cg_tgt=tgt, x_nose=xn, ballast0=ballast0,
               d_max=d_max, cone_d=float(src.get("cone_d", 29)), v_cruise=sc["V"])
    motors = [dict(r, **{k: float(r[k]) for k in ("kv", "Rm", "I0", "Imax", "Pmax", "mass", "can_d", "shaft_d", "cells")})
              for r in csv.DictReader(l for l in open(a.motors) if not l.startswith("#"))]
    cells_l = [int(x) for x in a.cells.split(",")] if a.cells else [int(sc["battery_cells"])]
    Ds = [float(x) for x in a.diameters.split(",")]; Ps = [float(x) for x in a.pitches.split(",")]
    res = []
    for cells in cells_l:
        cap = cap0
        for mo in motors:
            for d in Ds:
                if d*IN*1000 > d_max + 0.1:
                    continue
                for p in Ps:
                    if not 0.35 <= p/d <= 1.0:
                        continue
                    res.append(evaluate(mo, Prop(d, p), cells, cap, ctx, a))
    # the design's own setup (motor data: the class of its kV and mass, nearest in the catalogue)
    own_m = min(motors, key=lambda m: abs(m["kv"] - sc["motor_kv"])/sc["motor_kv"] + abs(m["mass"] + 15 - sc["motor_mass"])/max(sc["motor_mass"], 1))
    own_m = dict(own_m, kv=sc["motor_kv"], name=f"{sc['motor_kv']:g} kV (design; {own_m['stator']}-class Rm, I0)")
    own = evaluate(own_m, Prop(round(sc["prop_d"]/25.4), sc["prop_pitch"]), int(sc["battery_cells"]), cap0, ctx, a, own=True)
    ok = [r for r in res if r["ok"]]
    key = {"endurance": lambda r: r["endurance"], "climb": lambda r: r["climb"], "mass": lambda r: -r["auw"]}[a.objective]
    best = max(ok, key=key) if ok else None
    climber = max(ok, key=lambda r: r["climb"]) if ok else None
    light = min(ok, key=lambda r: r["auw"]) if ok else None
    print(f"  objective {a.objective}; {len(res)} combinations, {len(ok)} meet the requirements; design's own: {own['prop']} {own['cells']}S: T/W {own['tw']:.2f}, "
          f"climb {own['climb']:.1f} m/s, top {own['vtop']:.1f} m/s, loiter {own['endurance']:.0f} min" + (f" ({'; '.join(own['fails'])})" if own["fails"] else ""))
    if best:
        print(f"  best endurance: {best['motor']} {best['prop']} {best['cells']}S -> {best['endurance']:.0f} min, T/W {best['tw']:.2f}, "
              f"climb {best['climb']:.1f}, top {best['vtop']:.1f} m/s, {best['I0']:.0f} A static, AUW {best['auw']:.0f} g")
    write(a, name, sc, ctx, res, ok, best, climber, light, own, cap0, flutter, (ct0, cp0, eta_max, j0), motors)
    if a.apply and best:
        apply(a.design, best, motors, sc)


def apply(design, r, motors, sc):
    mo = next(m for m in motors if m["name"] == r["motor"])
    vals = dict(motor_kv=f"{mo['kv']:g}", motor_mass=f"{r['m_motor']:.0f}", prop_d=f"{r['d_in']*25.4:.0f}", prop_pitch=f"{r['p_in']:g}",
                static_thrust=f"{r['T0']/G0*1000:.0f}", motor_shaft_d=f"{mo['shaft_d'] + 2:g}",
                motor_bolts="[" + ", ".join(mo["bolts"].split("x")) + "]", motor_bolt_d="4.0" if mo["bolt"] == "M3" else "3.2",
                esc_mass=f"{r['m_esc']:.0f}")
    if r["cells"] != sc["battery_cells"]:
        vals.update(battery_cells=str(r["cells"]), battery_mass=f"{r['m_batt']:.0f}")
    p = os.path.join(ROOT, design); s = open(p).read()
    tag = f"   // tools/propulsion.py: {r['motor']}, {r['prop']} folding, {r['cells']}S"
    for k, v in vals.items():
        rx = re.compile(rf"^({k}\s*=\s*)[^;]+;", re.M)
        if rx.search(s):
            s = rx.sub(lambda m_: f"{m_.group(1)}{v};", s, count=1)
        else:
            s = s.rstrip("\n") + f"\n{k} = {v};{tag}\n"
    open(p, "w").write(s)
    print(f"  applied to {design}: " + ", ".join(f"{k} = {v}" for k, v in vals.items()))


def style(ax):
    ax.grid(color=GRID, lw=0.8); ax.set_axisbelow(True)
    for s_ in ("top", "right"):
        ax.spines[s_].set_visible(False)
    for s_ in ("left", "bottom"):
        ax.spines[s_].set_color(MUTE)
    ax.tick_params(colors=MUTE, labelsize=8)
    ax.xaxis.label.set_color(INK); ax.yaxis.label.set_color(INK); ax.title.set_color(INK)


def write(a, name, sc, ctx, res, ok, best, climber, light, own, cap0, flutter, chk, motors):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    out = a.out
    show = [("design's own", own)] + [(l, r) for l, r in ((f"chosen ({a.objective})", best), ("best climb", climber), ("lightest", light)) if r]
    seen, uniq = set(), []
    for l, r in show:
        k = (r["motor"], r["prop"], r["cells"])
        if k in seen:
            uniq = [(l2 + " = " + l if (r2["motor"], r2["prop"], r2["cells"]) == k else l2, r2) for l2, r2 in uniq]
            continue
        seen.add(k); uniq.append((l, r))
    fig, ax = plt.subplots(1, 3, figsize=(13, 3.9))
    for i, (l, r) in enumerate(uniq):
        c = PAL[i]
        lab = f"{l}: {r['kv']:g} kV, {r['prop']}, {r['cells']}S" if r["own"] else f"{l}: {r['motor']}, {r['prop']}, {r['cells']}S"
        ax[0].plot(r["V"], r["T"], color=c, lw=2, label=lab)
        ax[1].plot(r["V"], r["climb_curve"], color=c, lw=2)
        ax[2].plot(r["V"], r["Ib"], color=c, lw=2)
        ax[0].plot(r["V"], r["D"], color=c, lw=1, ls=":")
    ax[0].axvline(a.vd, color=MUTE, lw=0.8, ls="--"); ax[1].axvline(a.vd, color=MUTE, lw=0.8, ls="--")
    ax[1].axhline(a.climb, color=MUTE, lw=0.8, ls=":")
    ax[0].set(xlabel="airspeed (m/s)", ylabel="N", title="full-throttle thrust (solid) and drag (dotted)")
    ax[1].set(xlabel="airspeed (m/s)", ylabel="m/s", title="climb rate at full throttle")
    ax[2].set(xlabel="airspeed (m/s)", ylabel="A", title="battery current in level flight")
    ax[0].set_ylim(bottom=0); ax[1].set_ylim(bottom=0); ax[2].set_ylim(bottom=0)
    for x in ax: style(x)
    ax[0].legend(fontsize=7.5, frameon=False, labelcolor=INK)
    ax[0].text(a.vd, ax[0].get_ylim()[1]*0.95, " V_D", color=MUTE, fontsize=8, va="top")
    fig.tight_layout(); fig.savefig(os.path.join(out, "propulsion.png"), dpi=110); plt.close(fig)
    # trade-off: endurance vs climb of all feasible combinations (one series per motor class, the 8 most frequent)
    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    cls = {}
    for r in ok:
        cls.setdefault(r["motor"].split("-")[0], []).append(r)
    top = sorted(cls, key=lambda k: -max(x["endurance"] for x in cls[k]))[:8]
    for i, k in enumerate(top):
        xs = [x["climb"] for x in cls[k]]; ys = [x["endurance"] for x in cls[k]]
        ax.scatter(xs, ys, s=22, color=PAL[i], label=f"{k} class", edgecolor="white", lw=0.6)
    if best:
        ax.annotate(f"chosen: {best['motor']} {best['prop']}", (best["climb"], best["endurance"]), xytext=(10, -14), textcoords="offset points",
                    fontsize=8, color=INK, arrowprops=dict(arrowstyle="-", color=MUTE, lw=0.8))
    ax.set(xlabel="best climb rate (m/s)", ylabel="loiter endurance (min)", title="combinations that meet every requirement")
    style(ax); ax.legend(fontsize=7.5, frameon=False, labelcolor=INK)
    fig.tight_layout(); fig.savefig(os.path.join(out, "propulsion_tradeoff.png"), dpi=110); plt.close(fig)

    def row(l, r):
        return (f"| {l} | {r['motor']} | {r['prop']} | {r['cells']}S {r['cap']:.0f} | {r['auw']:.0f} | {r['T0']/G0*1000:.0f} ({r['tw']:.2f}) | "
                f"{r['I0']:.0f} / {r['P0']:.0f} | {r['climb']:.1f} @ {r['v_climb']:.0f} | {r['vtop']:.0f} | {r['I_loiter']:.1f} @ {r['v_loiter']:.0f} | "
                f"{r['endurance']:.0f} | {r['range']:.0f} | {r['ballast']:.0f} | {'OK' if r['ok'] else '; '.join(r['fails'])} |")
    H = ("| | motor | prop (in) | battery | AUW (g) | static thrust g (T/W) | static A / W | climb m/s @ V | top speed m/s | "
         "loiter A @ m/s | endurance min | range km | ballast g | requirements |",
         "|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|")
    L = [f"# {name}: propulsion", "", f"Generated by `tools/propulsion.py` from `{a.design}`. Back to the [design report](README.md).", "",
         "*tools/propulsion.py: BEMT propeller (generic folding blade), three-constant motor model, battery and ESC, the design's trimmed "
         "drag polar at the resulting take-off mass and CG. Motor data: tools/data/motors.csv (typical class values, ASSUMED: put in the "
         "datasheets of the motors you can buy).*", "",
         "## Requirements", "",
         f"* static thrust / weight ≥ {a.tw:g} (hand launch of a pusher wing), best climb ≥ {a.climb:g} m/s",
         f"* level top speed ≥ {a.vtop_min:g} × cruise ({a.vtop_min*sc['V']:.0f} m/s) and ≤ V_D = {a.vd:g} m/s: the speed the structure and "
         "the flutter analysis cover" + (f" (flutter computed at {flutter:.0f} m/s)" if flutter else "") + "; in level flight the wing must not "
         "outrun it",
         f"* static current within the motor's rating and the battery's {a.c_rating:g} C ({cap0:.0f} mAh: {a.c_rating*cap0/1000:.0f} A), "
         "prop rpm ≤ 150 000 / D(in)",
         (f"* prop diameter ≤ {ctx['d_max']/25.4:.1f}\" ({ctx['d_max']:.0f} mm)" if ctx['d_max'] < 400 else "* prop diameter: no limit up to 16\"") + f": the disc stays ≥ 3 mm behind the wing's trailing edge "
         f"(the report's clearance check over prop_d); motor can ≤ tail cone + 4 mm ({ctx['cone_d']:g} mm)",
         f"* mass and balance: motor + folding prop at the tail (X {ctx['x_motor']:.0f}), ESC sized 1.2 × static current, battery cells × "
         "capacity; a heavier motor moves the CG aft: the battery moves forward in its bay, the rest is nose ballast (in the AUW)", "",
         "## Result", "", *H]
    L.append(row("design's own", own))
    for l, r in ((f"**chosen ({a.objective})**", best), ("best endurance", max(ok, key=lambda r: r["endurance"]) if ok else None),
                 ("best climb", climber), ("lightest", light)):
        if r:
            L.append(row(l, r))
    L += ["", "![thrust, climb, current](propulsion.png)", "",
          "Endurance: 80 % of the capacity at the loiter speed (minimum battery current); range: the best speed for distance. "
          "Climb: full throttle at the best climb speed (the climb includes the drag at that speed).", ""]
    if best:
        mo = next(m for m in motors if m["name"] == best["motor"])
        L += ["### Chosen", "",
              f"**{best['motor']}** ({mo['stator']} stator, {mo['kv']:g} kV, {mo['mass']:g} g, Rm {mo['Rm']:g} Ω, Imax {mo['Imax']:g} A) with a "
              f"**{best['prop']}\" folding prop** on **{best['cells']}S {best['cap']:.0f} mAh**, ESC {best['esc_a']:.0f} A: "
              f"{best['T0']/G0*1000:.0f} g static thrust (T/W {best['tw']:.2f}) at {best['I0']:.0f} A, climb {best['climb']:.1f} m/s, "
              f"top speed {best['vtop']:.0f} m/s, loiter {best['I_loiter']:.1f} A at {best['v_loiter']:.0f} m/s: **{best['endurance']:.0f} min**.", "",
              "Design parameters (`--apply` writes them):", "", "```",
              f"motor_kv      = {mo['kv']:g};", f"motor_mass    = {best['m_motor']:.0f};     // motor + folding prop + adapter",
              f"prop_d        = {best['d_in']*25.4:.0f};", f"prop_pitch    = {best['p_in']:g};",
              f"static_thrust = {best['T0']/G0*1000:.0f};", f"motor_bolts   = [{', '.join(mo['bolts'].split('x'))}];",
              f"motor_shaft_d = {mo['shaft_d'] + 2:g};", f"esc_mass      = {best['m_esc']:.0f};", "```", ""]
        L += ["![trade-off](propulsion_tradeoff.png)", ""]
    else:
        L += ["**No combination meets every requirement**: the failing requirements of the closest ones below.", ""]
    near = sorted([r for r in res if not r["ok"]], key=lambda r: (len(r["fails"]), -r["endurance"]))[:8]
    good = sorted(ok, key=lambda r: -r["endurance"])[:12]
    L += ["## The 12 longest-endurance combinations that meet the requirements", "", *H] + [row(str(i + 1), r) for i, r in enumerate(good)]
    L += ["", "## Closest misses", "", *H] + [row("", r) for r in near]
    L += ["", "## Method and assumptions", "",
          f"* **Propeller**: BEMT, {NB} blades, 24 elements, Prandtl tip loss, no swirl; generic folding blade, constant geometric "
          "pitch. Its effective section (lift slope, gradual stall, drag rising at low Reynolds number) and chord are fitted to the "
          "wind-tunnel data of 40 Aero-Naut CAM folding props (UIUC Propeller Data Site, 9x4 to 16x8). Check, 8x6: static CT "
          f"{chk[0]:.3f}, CP {chk[1]:.3f}, peak efficiency {chk[2]:.2f}, zero thrust at J = {chk[3]:.2f} (measured folding props of "
          "this P/D: CT0 0.11-0.13, CP0 0.05-0.07). Real folding props differ by ±10 %: check the chosen one on a thrust stand.",
          f"* **Installation** (ASSUMED): thrust × {a.install:g} (pusher in the fuselage wake, prop folding yoke and spinner).",
          f"* **Battery**: {'Li-ion cells' if a.li_ion else 'LiPo'}, {a.cell_v:g} V per cell under load, internal resistance "
          f"{'35 mΩ per cell at 3500 mAh' if a.li_ion else '12 mΩ per cell at 2200 mAh'} (scaled with the capacity), "
          f"80 % usable; ESC + wiring 5 mΩ, 94 % at part throttle. Battery capacity {cap0:.0f} mAh "
          "(from the design's battery comment or its mass).",
          "* **Motor**: kV, Rm, I0 of tools/data/motors.csv; folding prop + yoke + spinner mass 1.5 g + 0.22 g/in² (ASSUMED). "
          "The design's own setup takes the catalogue class nearest its kV and mass for Rm and I0.",
          "* **Aircraft**: the trimmed polar as built (lifting line), extrapolated quadratically to high speed; the stall speed scales "
          "with √(mass). Not modelled: prop efficiency loss from the yoke, motor heating over a long climb, battery sag over the flight."]
    open(os.path.join(out, "propulsion.md"), "w").write("\n".join(L) + "\n")
    strip = lambda r: {k: v for k, v in r.items() if not isinstance(v, np.ndarray)} if r else None
    json.dump(dict(design=name, own=strip(own), best=strip(best), climber=strip(climber), lightest=strip(light), n=len(res), n_ok=len(ok),
                   requirements=dict(tw=a.tw, climb=a.climb, vtop_min=a.vtop_min*sc["V"], vd=a.vd), d_max=ctx["d_max"]),
              open(os.path.join(out, "propulsion.json"), "w"), indent=1, default=float)
    print(f"propulsion -> {os.path.join(out, 'propulsion.md')} (+ propulsion*.png, propulsion.json)")


if __name__ == "__main__":
    main()
