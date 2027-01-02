#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Aeroelastics and hinge placement of a design: flutter, divergence, control effectiveness / reversal, and the
elevon (flaperon) hinge stations from the FEM and the VLM.

  1  Hinge placement. The control surface is a beam (its shell section, LW-PLA) on the TPU hinges (the flex web as
     a fixed-guided spring, as tools/fem_wing.py) and its drive (the wing servo's horn, or the fuselage servo's in its inboard end); its load is the VLM's
     pressure on the panels aft of the hinge line, strip by strip (normal force and hinge moment along the span),
     at the dive speed with 10 deg and at the manoeuvre speed with full throw, the deflection reduced to the
     viscous effectiveness of the NeuralFoil elevon polars (as tools/vlm_wing.py). The hinge stations are searched
     (coordinate descent from the design's layout and spread starts) for the lowest utilisation: sag / hinge gap,
     flex-web stress / allowable, glue shear / allowable. Constraints: the design's own span envelope of the hinges
     (inboard: servo bay, servo horn; outboard: thin elevon lip), the slot depth the library can cut there (the
     engine's hs_depth over the span: rear spar tube, skins), clear of the elevon pin tube, part joints and the
     servo bay, 2 hinges per elevon part. The best layout is verified by the engine's report (pin and slot checks).
  2  Flutter (p-k method). Structure: the FEM wing (fem_wing.wing_model, shell effective = model A, and the rods
     alone = model B) reduced to its exact static stiffness at ~20 stations (unit loads -> flexibility, heave and
     pitch about the span axis, so the sweep's bending-torsion coupling is in it); the control surface with its own
     heave on the hinge springs, bending, torsion and rotation against the drive; masses of the shell, ribs,
     rods, servo, winglet and elevon as points on the sections (so every inertia coupling, the elevon's static
     unbalance included, follows). Rigid body: symmetric (plunge + pitch, the fuselage as the remainder of the
     mass and pitch inertia: body-freedom flutter, short period) and antisymmetric (roll). Aerodynamics: Theodorsen
     strip theory with the control surface (T-functions), the circulatory lift scaled per strip to the VLM's local
     lift slope (3D, sweep) and the flap terms to the viscous elevon effectiveness. Structural damping 0.
  3  Static aeroelastics (root clamped): divergence speed, elevon roll and pitch effectiveness over the speed
     (wing twist + hinge-moment blow-back against the drive), roll reversal speed.
  4  Sensitivity: drive stiffness (servo slop), a disconnected elevon, the rods-only stiffness, elevon mass balance.

Writes output/<design>/report/aeroelastic.md (+ aeroelastic_*.png, aeroelastic.json).

Assumptions (ASSUMED, change with the options): servo holding stiffness from its torque (--servo-torque, N m)
and its compliance at that torque (--servo-deg); 1:1 horn; strip theory (no 3D unsteady wake, no compressibility);
TPU and LW-PLA as tools/fem_wing.py MAT. The flutter margin required: 1.2 x V_D (--margin).

usage: .venv/bin/python tools/aeroelastic.py designs/wing1000_fin_winglet_rod3.scad [--out output/<name>/report]
       [--vd 25 --nlim 5 --servo-torque 0.2 --servo-deg 3 --margin 1.2] [--apply] [--quick]
"""
import argparse, functools, itertools, json, math, os, re, shutil, subprocess, sys, types
from fwrun import run          # subprocess.run that reports failed commands
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.special import hankel2
from scipy.linalg import eigh, eig, solve

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fem_wing as F                                         # noqa: E402
import vlm_wing as VW                                        # noqa: E402

ROOT = F.ROOT
TMP = os.path.join(os.environ.get("TMPDIR", "/tmp"), "aeroelastic"); os.makedirs(TMP, exist_ok=True)
RHO = 1.225
MAT = F.MAT

# ---------------------------------------------------------------- engine export: hinge-slot depth over the span
EXPORT = r"""
include <@DESIGN@>
part = "none";
hinge_stations = [for (k = [0:@N@]) k/@N@];            // (a reassignment is evaluated where the design assigns it: literals only)
flaperon_hinge_stations = [for (k = [0:@N@]) k/@N@];
echo(str("AEJSON ", [[EL_S0, EL_S1, elevon_cap, EL_JS, EL_TWO ? 1 : 0, EL_PIN ? 1 : 0, EL_PIN_Z, HS_W, HS_SW, HS_TAPER,
  WJ, WS ? SV_CC : [0, 0], servo_size, hinge_slot, flaperon ? 1 : 0, flaperon ? FP_S0 : 0, flaperon ? FP_S1 : 0, S,
  atan2(abs(HINGE_X1 - HINGE_X0), HAX_L), hinge_tpu, elevon_throw, FS ? 1 : 0, HS_FREE, HS_FREEF, line_width, SL_H, WS ? [HP_S0, HP_S1] : [0, 0]],
  [for (i = [0:HS_N - 1]) [hs_s(i), hs_depth("wing", i), hs_depth("elevon", i), hs_gap(i)]]]));
"""
AEK = ["EL_S0", "EL_S1", "cap", "EL_JS", "EL_TWO", "EL_PIN", "PIN_Z", "HS_W", "HS_SW", "HS_TAPER", "WJ", "SV_CC", "servo_size",
       "hinge_slot", "flaperon", "FP_S0", "FP_S1", "S", "hinge_sweep", "hinge_tpu", "throw", "FS", "FREE_EL", "FREE_FP", "lw", "SLH", "HP"]


def engine(scad, echo):
    js = os.environ.get("FW_ENGINE", "js") == "js" and shutil.which("node")
    cmd = ["node", os.path.join(ROOT, "web", "cli.mjs"), scad, "-o", echo] if js else ["openscad", "-o", echo, scad]
    if os.path.exists(echo):
        os.remove(echo)                                      # (never an earlier run's output)
    r = run(cmd, capture_output=True, cwd=ROOT)
    txt = open(echo).read() if os.path.exists(echo) else ""
    # a failed assertion stops the design after some output: that is no passing report
    return txt if r.returncode == 0 else txt + "\nFAIL: the design does not evaluate" + (": " + a.group(1).strip() if (a := re.search(
        r"Assertion.*?: ?([^\n]*)$", (r.stderr or b"").decode(errors="replace") if isinstance(r.stderr, bytes) else r.stderr or "", re.M)) else "")


def export_ae(design, n=120):
    scad = os.path.join(TMP, re.sub(r"\W", "_", design) + ".scad"); echo = scad[:-5] + ".echo"
    open(scad, "w").write(EXPORT.replace("@DESIGN@", os.path.join(ROOT, design)).replace("@N@", str(n)))
    m = re.search(r"AEJSON (\[.*\])\"", engine(scad, echo))
    if not m:
        sys.exit(f"export of {design} failed, see {echo}")
    sc, hd = json.loads(m.group(1))
    sc = dict(zip(AEK, sc))
    hd = np.array(hd)
    k = n + 1
    sc["depth_fp"] = hd[:k] if sc["flaperon"] else None       # flaperon stations come first
    sc["depth_el"] = hd[-k:]
    return sc


def verify(design, surf_stations):
    """the engine's report with these hinge stations: (failing lines, hinge echo line)"""
    scad = os.path.join(TMP, re.sub(r"\W", "_", design) + "_v.scad"); echo = scad[:-5] + ".echo"
    extra = "".join(f"{k} = [{', '.join(f'{x:.4f}' for x in v)}];\n" for k, v in surf_stations.items())
    open(scad, "w").write(f"include <{os.path.join(ROOT, design)}>\npart = \"none\";\n{extra}")
    txt = engine(scad, echo)
    bad = [l for l in txt.splitlines() if re.search(r"TOO [A-Z]+|DOES NOT FIT|TOUCHES|OVERLAPS|UNSTABLE|\bFAIL|HIT BY", l)]
    hl = [l for l in txt.splitlines() if "flat hinges in" in l]
    return bad, (hl[0] if hl else ""), txt


# ---------------------------------------------------------------- Theodorsen strip aerodynamics with a flap
@functools.lru_cache(maxsize=4096)
def tfun(a, c):
    """Theodorsen's T-functions for the elastic axis a and the hinge c (semichords aft of mid chord)"""
    s = math.sqrt(max(0.0, 1 - c*c)); ac = math.acos(max(-1.0, min(1.0, c)))
    T = {}
    T[1] = -(2 + c*c)/3*s + c*ac
    T[3] = -(1/8 + c*c)*ac*ac + c*s*ac*(7 + 2*c*c)/4 - (1 - c*c)*(5*c*c + 4)/8
    T[4] = -ac + c*s
    T[5] = -(1 - c*c) - ac*ac + 2*c*s*ac
    T[7] = -(1/8 + c*c)*ac + c*s*(7 + 2*c*c)/8
    T[8] = -s*(2*c*c + 1)/3 + c*ac
    T[9] = (s**3/3 + a*T[4])/2
    T[10] = s + ac
    T[11] = ac*(1 - 2*c) + s*(2 - c)
    T[12] = s*(2 + c) - ac*(2*c + 1)
    T[13] = (-T[7] - (c - a)*T[1])/2
    return T


def theo_C(k):
    if k < 1e-6:
        return 1.0 + 0j
    h1, h0 = hankel2(1, k), hankel2(0, k)
    return h1/(h1 + 1j*h0)


def strip_matrix(b, a, c, V, w, f=1.0, eta=1.0, flap=True):
    """4 x 4: strip_matrix3 plus the control surface's heave on its hinges (u, down): its downwash u' over the flap enters
    the circulatory term with the flap's share of the flat-plate loading qu = (pi - th - sin th)/pi (th: hinge,
    x = -b cos th), and the same share of the circulatory lift is its generalised force (reciprocal)"""
    A = np.zeros((4, 4), complex)
    A[:3, :3] = strip_matrix3(b, a, c, V, w, f, eta, flap)
    if flap:
        th = math.acos(max(-1.0, min(1.0, -c))); qu = (math.pi - th - math.sin(th))/math.pi
        C = theo_C(w*b/V)
        Lc = 2*math.pi*RHO*V*b*f*C*(1j*w*qu*eta)          # circulatory lift per unit u (down)
        A[0, 3] = -Lc
        A[1, 3] = 2*math.pi*RHO*V*b*b*(a + 0.5)*f*C*(1j*w*qu*eta)
        A[2, 3] = -RHO*V*b*b*tfun(a, c)[12]*f*C*(1j*w*qu*eta)
        A[3, :3] = qu*(-1)*(-A[0, :3] - (-strip_matrix3(b, a, c, V, w, f, eta, flap, nc_only=True)[0]))  # -(qu x circulatory lift)
        A[3, 3] = -qu*Lc
    return A


def strip_matrix3(b, a, c, V, w, f=1.0, eta=1.0, flap=True, nc_only=False):
    """aerodynamic matrix per unit span: [-L, M_alpha, M_beta] = A [h (down), alpha (nose up), beta (TE down)] for
    harmonic motion at w rad/s (Theodorsen 1935); f scales the circulatory lift (local lift slope / 2 pi), eta the
    flap's circulatory terms (viscous effectiveness)"""
    T = tfun(a, c) if flap else None
    iw, w2 = 1j*w, w*w
    k = w*b/V
    C = theo_C(k)
    r = RHO
    # circulatory "downwash" Q = V alpha + h' + b(1/2 - a) alpha' + T10/pi V beta + b T11/(2 pi) beta'
    Q = np.array([iw, V + iw*b*(0.5 - a), (V*T[10]/math.pi + iw*b*T[11]/(2*math.pi))*eta if flap else 0], complex)
    # lift (up)
    Lnc = r*b*b*np.array([-math.pi*w2, math.pi*(iw*V + w2*b*a), (-iw*V*T[4] + w2*b*T[1]) if flap else 0], complex)
    L = Lnc + (0 if nc_only else 2*math.pi*r*V*b*f*C*Q)
    # moment about the elastic axis (nose up)
    Ma = -r*b*b*np.array([a*math.pi*b*w2,
                          math.pi*b*(0.5 - a)*V*iw - math.pi*b*b*(1/8 + a*a)*w2,
                          ((T[4] + T[10])*V*V + (T[1] - T[8] - (c - a)*T[4] + T[11]/2)*V*b*iw + (T[7] + (c - a)*T[1])*b*b*w2) if flap else 0], complex)
    Ma = Ma + 2*math.pi*r*V*b*b*(a + 0.5)*f*C*Q
    A = np.zeros((3, 3), complex)
    A[0] = -L; A[1] = Ma
    if flap:
        Mb = -r*b*b*np.array([T[1]*b*w2,
                              (-2*T[9] - T[1] + T[4]*(a - 0.5))*V*b*iw - 2*T[13]*b*b*w2,
                              V*V*(T[5] - T[4]*T[10])/math.pi - V*b*T[4]*T[11]/(2*math.pi)*iw + T[3]*b*b*w2/math.pi], complex)
        Mb = Mb - r*V*b*b*T[12]*f*C*Q
        A[2] = Mb
    return A


class Strips:
    """strip_matrix of all strips at once: arrays over the strips (b, a, c, f, eta, flap, width), the T-functions computed once"""
    def __init__(self, strips):
        col = lambda k: np.array([st[k] for st in strips], float)
        self.b, self.a, self.c, self.f, self.eta, self.dy = (col(k) for k in ("b", "a", "c", "f", "eta", "dy"))
        self.on = np.array([1.0 if st["flap"] else 0.0 for st in strips])
        TT = [tfun(st["a"], st["c"]) if st["flap"] else None for st in strips]
        self.T = {k: np.array([t[k] if t else 0.0 for t in TT]) for k in (1, 3, 4, 5, 7, 8, 9, 10, 11, 12, 13)}
        th = np.arccos(np.clip(-self.c, -1, 1)); self.qu = (math.pi - th - np.sin(th))/math.pi*self.on
        self.R = np.array([st["rows"] for st in strips])      # strips x 4 x DOFs

    def matrices(self, V, w):
        b, a, c, f, eta, T, qu, r, pi = self.b, self.a, self.c, self.f, self.eta, self.T, self.qu, RHO, math.pi
        k = w*b/V; C = np.ones(len(b), complex); q = k >= 1e-6
        h1, h0 = hankel2(1, k[q]), hankel2(0, k[q]); C[q] = h1/(h1 + 1j*h0)
        iw, w2, z = 1j*w, w*w, np.zeros(len(b), complex); o = np.ones(len(b), complex)
        Q = np.array([iw*o, V + iw*b*(0.5 - a), (V*T[10]/pi + iw*b*T[11]/(2*pi))*eta])
        Lnc = r*b*b*np.array([-pi*w2*o, pi*(iw*V + w2*b*a), -iw*V*T[4] + w2*b*T[1]])
        Ma = -r*b*b*np.array([a*pi*b*w2 + z, pi*b*(0.5 - a)*V*iw - pi*b*b*(1/8 + a*a)*w2,
                              self.on*((T[4] + T[10])*V*V + (T[1] - T[8] - (c - a)*T[4] + T[11]/2)*V*b*iw + (T[7] + (c - a)*T[1])*b*b*w2)])
        Mb = -r*b*b*np.array([T[1]*b*w2 + z, (-2*T[9] - T[1] + T[4]*(a - 0.5))*V*b*iw - 2*T[13]*b*b*w2,
                              V*V*(T[5] - T[4]*T[10])/pi - V*b*T[4]*T[11]/(2*pi)*iw + T[3]*b*b*w2/pi])
        A = np.zeros((len(b), 4, 4), complex)
        A[:, 0, :3] = -(Lnc + 2*pi*r*V*b*f*C*Q).T
        A[:, 1, :3] = (Ma + 2*pi*r*V*b*b*(a + 0.5)*f*C*Q).T
        A[:, 2, :3] = ((Mb - r*V*b*b*T[12]*f*C*Q)*self.on).T
        ju = 1j*w*qu*eta; Lc = 2*pi*r*V*b*f*C*ju              # the surface's heave u (down), as strip_matrix
        A[:, 0, 3] = -Lc; A[:, 1, 3] = 2*pi*r*V*b*b*(a + 0.5)*f*C*ju; A[:, 2, 3] = -r*V*b*b*T[12]*f*C*ju
        A[:, 3, :3] = -qu[:, None]*(-A[:, 0, :3] - Lnc.T); A[:, 3, 3] = -qu*Lc
        return A


def self_test():
    """identities of the flap terms: a flap hinged at the leading edge (c = -1) is the whole airfoil pitching about
    it (a = -1), so its columns and its hinge moment equal the pitch ones"""
    for w in (0.0, 3.0, 40.0):
        A = strip_matrix3(0.05, -1.0, -1.0, 12.0, w)
        assert np.allclose(A[:, 2], A[:, 1], rtol=1e-6, atol=1e-9), (w, A)
        assert np.allclose(A[2], A[1], rtol=1e-6, atol=1e-9), (w, A)
    # steady hinge moment against Glauert's flapped plate (fem_wing.flap_load) for a 25 % flap
    E = 0.25; b = 0.1; V = 10.0; c = 1 - 2*E
    A = strip_matrix3(b, 0.0, c, V, 0.0)
    qd = 0.5*RHO*V*V
    for col, (al, de) in ((1, (0.05, 0.0)), (2, (0.0, 0.05))):
        N, xcp = F.flap_load(E, al, de)
        hm_glauert = -N*qd*2*b*xcp*E*2*b                   # flap normal force x arm, TE-down positive
        assert abs(A[2, col]*0.05 - hm_glauert) < 0.03*abs(hm_glauert) + 1e-9, (col, A[2, col]*0.05, hm_glauert)


def set_inertia(D, m):
    """the inertias of the design as built from its own mass items (as tools/vlm_wing.py prints them), so that they never depend on
    which report folder has a vlm.txt: with fem_wing's rough guess (pitch inertia 3 x too high) body-freedom flutter disappears"""
    if getattr(D, "I_model", None) is not m:
        I = VW.inertia(m, D.sc["CG"], m.perf(min(0.44, 0.8*D.sc["CL_STALL"]), D.sc["CG"])["alpha"])
        D.I = [float(I["Ixx"]), float(I["Iyy"]), float(I["Izz"])]; D.I_model = m
    return D


# ---------------------------------------------------------------- VLM: control surface loads strip by strip
def vlm_cs_loads(m, alpha, d_eff, flag, xcg):
    """one VLM solution (V = 10 m/s) with the surfaces of flag (1 elevon, 2 flaperon) at d_eff deg (VLM, both sides):
    per strip of the right wing: y, width, normal force on the panels aft of the hinge (N, + up) and their moment
    about the hinge (N m, + TE down), and CL"""
    import aerosandbox as asb, aerosandbox.numpy as anp
    sc = m.sc
    ap = VW.airplane(m.st, sc, d_eff if flag == 1 else 0, d_eff if flag == 1 else 0, xcg, d_eff if flag == 2 else 0)
    op = asb.OperatingPoint(velocity=10.0, alpha=alpha)
    vlm = asb.VortexLatticeMethod(ap, op, xyz_ref=[0, 0, 0], spanwise_resolution=1, chordwise_resolution=m.nc,
                                  chordwise_spacing_function=anp.cosspace)
    r = vlm.run()
    nc = m.nc; n = len(vlm.areas)//nc
    Fz = vlm.forces_geometry.reshape(n, nc, 3)[:, :, 2]
    fl = vlm.front_left_vertices.reshape(n, nc, 3); fr = vlm.front_right_vertices.reshape(n, nc, 3)
    bl = vlm.back_left_vertices.reshape(n, nc, 3)
    y = (fl[:, 0, 1] + fr[:, 0, 1])/2*1000; dy = np.abs(fr[:, 0, 1] - fl[:, 0, 1])*1000
    xs = np.linspace(0, 1, nc + 1)
    xs = (1 - np.cos(np.pi*xs))/2                            # cosspace
    xf = xs[:-1] + 0.25*np.diff(xs)                          # bound vortex (force) at the panel's quarter
    Y = np.array([q[0] for q in m.st]); H = np.array([q[5] for q in m.st]); Cc = np.array([q[2] for q in m.st])
    fl_st = np.array([q[6] for q in m.st])
    out = []
    for i in range(n - (2*(len(sc["VT"]) - 1) if sc.get("VT") else 0)):       # (the wing's strips: a V-tail's come after them)
        if y[i] <= 0:
            continue
        k = int(np.argmin(abs(Y - y[i])))
        if fl_st[k] != flag and not (np.interp(y[i], Y, fl_st == flag) > 0.5):
            continue
        h = float(np.interp(y[i], Y, H)); c = float(np.interp(y[i], Y, Cc))/1000
        aft = xf > h
        N = float(Fz[i, aft].sum())
        Mh = float(-(Fz[i, aft]*(xf[aft] - h)*c).sum())     # TE down positive
        out.append((y[i], dy[i], N, Mh))
    return np.array(out), float(r["CL"])


def cs_loads(m, D, surf, V, d_real, xcg):
    """control-surface load per strip at V (n = 1) with d_real deg: (s, width mm, N per mm, N mm per mm)"""
    sc = m.sc; P = m.el if surf == "el" or m.fp is None else m.fp
    flag = 1 if surf == "el" else 2
    de = float(P.eff(d_real))
    key = os.path.join(TMP, f"vlm_{os.path.basename(m.design)}_{surf}_{de:.3f}_{xcg:.2f}.npz")
    if os.path.exists(key):
        z = np.load(key); R0, R1, Rd, CL0, CL1, CLd = z["R0"], z["R1"], z["Rd"], z["CL"][0], z["CL"][1], z["CL"][2]
    else:
        R0, CL0 = vlm_cs_loads(m, 0.0, 0.0, flag, xcg)
        R1, CL1 = vlm_cs_loads(m, 4.0, 0.0, flag, xcg)
        Rd, CLd = vlm_cs_loads(m, 0.0, de, flag, xcg)
        np.savez(key, R0=R0, R1=R1, Rd=Rd, CL=[CL0, CL1, CLd])
    q = 0.5*RHO*V*V; q10 = 0.5*RHO*100
    CL = D.W/(q*sc["AREA"]/1e6)
    # abrupt input (checked manoeuvre): the angle of attack of n = 1 with the surface at 0, then the full deflection
    al = (CL - CL0)/((CL1 - CL0)/4)
    N = (R0[:, 2] + al*(R1[:, 2] - R0[:, 2])/4 + (Rd[:, 2] - R0[:, 2]))*q/q10
    Mh = (R0[:, 3] + al*(R1[:, 3] - R0[:, 3])/4 + (Rd[:, 3] - R0[:, 3]))*q/q10
    s = Rd[:, 0] - sc["bw"]
    return s, Rd[:, 1], N/Rd[:, 1], Mh*1000/Rd[:, 1], al


# ---------------------------------------------------------------- the control surface as a beam
class Surface:
    """elevon ("el") or flaperon ("fp") of one side: stations, section properties, mass points, drive"""
    def __init__(self, D, AE, surf, args):
        sc = D.sc
        self.surf, self.AE = surf, AE
        self.s0, self.s1 = F.cs_span(sc, surf)
        self.idx = [k for k, r in enumerate(D.st) if r["elring"] and self.s0 - 1e-6 <= r["s"] <= self.s1 + 1e-6]
        self.st = D.s[self.idx]
        self.cosL = math.cos(math.radians(AE["hinge_sweep"]))
        tpu = MAT["tpu"]
        w, t, Lf = sc["hs_w"], sc["hs_web"], sc["hs_flex"]
        self.k_h = 12*tpu["E"]*(w*t**3/12)/Lf**3                       # N/mm, flex web fixed-guided
        self.k_hr = tpu["E"]*(w*t**3/12)/Lf                            # N mm/rad, flex web bending about the axis
        self.fs = bool(sc["FS"]) and (surf == "fp" or not sc.get("flaperon"))
        # drive: the servo's holding stiffness (ASSUMED: torque at a compliance); the fuselage servo at the inboard end
        k_servo = args.servo_torque*1000/math.radians(args.servo_deg)     # N mm/rad
        self.k_t = k_servo; self.drive_s = self.st[0] if self.fs else sc["servo_s"]
        self.k_t_nom = self.k_t
        # hinge depth over the span (engine)
        dp = AE["depth_el"] if surf == "el" else AE["depth_fp"]
        self.dp_s, self.dp_w, self.dp_e, self.dp_g = dp[:, 0], dp[:, 1], dp[:, 2], dp[:, 3]
        self.lo_u, self.hi_u = (AE["EL_S0"], AE["EL_S1"] - AE["cap"]) if surf == "el" else (AE["FP_S0"], AE["FP_S1"] - AE["cap"])
        self.hs = [h[0] for h in D.hs if self.s0 <= h[0] <= self.s1]
        self.hsd = {round(h[0], 2): (h[2], h[3]) for h in D.hs if self.s0 <= h[0] <= self.s1}
        # per printed part: where hinge zones may lie; as far as the design's own reach (it was printed so), but never into the servo horn's slot
        self.free = []
        for j, (a, b) in enumerate(AE["FREE_EL"] if surf == "el" else AE["FREE_FP"]):
            z = [q for q in map(self.zone, self.hs) if q[1] > a and q[0] < b]
            lo = a if self.fs and j == 0 else min([a] + [q[0] for q in z])
            for wj in AE["WJ"]:                                    # nor into the sleeve of the joint below
                if self.s0 + 5 < wj < self.s1 - 5 and wj <= lo < wj + AE["SLH"] + 1:
                    lo = wj + AE["SLH"] + 1
            self.free.append((lo, max([b] + [q[1] for q in z])))
        # mass (one side): the surface item spread over its stations by the section perimeter; the pin on the axis
        per = np.array([D.elsecs[k]["per"] for k in self.idx])
        ds = np.gradient(self.st) if len(self.st) > 1 else np.ones(1)
        # the control-surface item (elevon + flaperon) spread over all control-surface stations by perimeter
        allk = [k for k, r in enumerate(D.st) if r["elring"]]
        pall = np.array([D.elsecs[k]["per"] for k in allk])
        tot = np.trapezoid(pall, D.s[allk]) if len(allk) > 1 else 1.0
        self.mlin = per/tot*sc["WNG_M"][-1]/2/1000                     # kg/mm
        self.pin = (AE["EL_PIN"] and surf == "el")

    def depth(self, s):
        return float(np.interp(s, self.dp_s, self.dp_w)), float(np.interp(s, self.dp_s, self.dp_e))

    def gap(self, s):
        """least material between the surface's slot and its skins there (mm)"""
        return float(np.interp(s, self.dp_s, self.dp_g))

    def frac(self, s):
        return (s - self.lo_u)/(self.hi_u - self.lo_u)

    def zone(self, s):
        A = self.AE
        return (s - A["HS_W"]/2 - A["HS_SW"] - 1 - A["HS_TAPER"], s + A["HS_W"]/2 + A["HS_SW"] + 1)


def beam_K(nodes, EI, GJ, cosL):
    """Hermite beam (u, psi) + linear torsion (beta) on the nodes (mm); EI, GJ per element (N mm2); DOFs per node:
    u, psi, beta. Lengths along the hinge axis."""
    n = len(nodes); K = np.zeros((3*n, 3*n))
    for e in range(n - 1):
        L = (nodes[e + 1] - nodes[e])/cosL
        k = EI[e]/L**3*np.array([[12, 6*L, -12, 6*L], [6*L, 4*L*L, -6*L, 2*L*L], [-12, -6*L, 12, -6*L], [6*L, 2*L*L, -6*L, 4*L*L]])
        ix = [3*e, 3*e + 1, 3*(e + 1), 3*(e + 1) + 1]
        K[np.ix_(ix, ix)] += k
        kt = GJ[e]/L*np.array([[1, -1], [-1, 1]])
        it = [3*e + 2, 3*(e + 1) + 2]
        K[np.ix_(it, it)] += kt
    return K


def surface_static(D, S, hs, loads, k_t=None, bearing=True):
    """the surface on hinges hs under the strip loads (s, N/mm, N mm/mm): sag, hinge forces, web stress, glue,
    twist, drive torque. bearing: the fuselage servo's horn, glued into the surface, also carries that end (False: a loose glue joint)"""
    sc = D.sc; tpu = MAT["tpu"]
    w, t, Lf = sc["hs_w"], sc["hs_web"], sc["hs_flex"]
    k_t = S.k_t if k_t is None else k_t
    nodes = sorted(set([round(x, 2) for x in list(S.st) + list(hs) + [S.drive_s]]))
    nodes = np.array([x for i, x in enumerate(nodes) if i == 0 or x - nodes[i - 1] > 0.5])
    sec = lambda x: D.elsecs[S.idx[int(np.argmin(abs(S.st - x)))]]
    mid = (nodes[:-1] + nodes[1:])/2
    EI = [MAT["lwpla"]["E"]*sec(x)["Iz"] for x in mid]; GJ = [MAT["lwpla"]["G"]*sec(x)["J"] for x in mid]
    K = beam_K(nodes, EI, GJ, S.cosL)
    ih = [int(np.argmin(abs(nodes - h))) for h in hs]; idr = int(np.argmin(abs(nodes - S.drive_s)))
    for i in ih:
        K[3*i, 3*i] += S.k_h; K[3*i + 2, 3*i + 2] += S.k_hr
    K[3*idr + 2, 3*idr + 2] += k_t
    if S.fs and bearing:
        K[0, 0] += 50.0                                     # the servo's shaft carries the inboard end
    s, dy, N, Mh = loads
    fN = np.interp(nodes, s, N, left=0, right=0); fM = np.interp(nodes, s, Mh, left=0, right=0)
    trib = np.gradient(nodes) if len(nodes) > 1 else np.ones(1)
    trib[0] = (nodes[1] - nodes[0])/2; trib[-1] = (nodes[-1] - nodes[-2])/2
    f = np.zeros(3*len(nodes)); f[0::3] = fN*trib; f[2::3] = fM*trib*S.cosL
    x = solve(K, f, assume_a="sym")
    u = x[0::3]; be = x[2::3]
    P = [abs(u[i])*S.k_h for i in ih]
    sig = [3*p*Lf/(w*t*t) for p in P]
    dep = [min(S.depth(h)) for h in hs]
    glue = [p/(2*w*max(0.5, d)) for p, d in zip(P, dep)]
    return dict(nodes=nodes, u=u, beta=np.degrees(be), sag=float(np.max(np.abs(u))), s_sag=float(nodes[int(np.argmax(np.abs(u)))]),
                P=P, sig_web=sig, glue=glue, twist=float(np.degrees(np.max(np.abs(be - be[idr])))), T=float(abs(be[idr])*k_t),
                F=float(np.sum(fN*trib)), dep=dep)


def utilisation(D, r, fault=False):
    """fault: the hinges only have to hold, once - the TPU web against its strength instead of the allowable repeated stress; the
    surface may rub on the hinge face"""
    glue = max(r["glue"])/MAT["glue_lw"]["tau"]
    if fault:
        return max(max(r["sig_web"])/MAT["tpu"]["st"], glue)
    return max(r["sag"]/D.sc["hinge_gap"], max(r["sig_web"])/MAT["tpu"]["s_allow"], glue)


# ---------------------------------------------------------------- hinge layout search
GAP_MAX, END_MAX = 1.5, 0.75                                 # longest free length between hinges / beyond the last one, x span / hinges


def bans_of(S):
    """span ranges no hinge zone may touch: joint pins, part and wing joints with their sleeves (SLH beyond the joint), the horn pad"""
    A = S.AE; bans = []; sl = A["SLH"] + 1
    if S.surf == "el" and A["EL_PIN"]:
        bans += [(a - 3, b + 3) for a, b in A["PIN_Z"]]
    if S.surf == "el" and A["EL_TWO"] and not A["EL_PIN"]:
        bans += [(j - 3, j + 3) for j in A["EL_JS"]]
    joints = [(j - 1, j + sl) for j in A["WJ"] if S.s0 + 5 < j < S.s1 - 5]
    if S.surf == "el" and A["HP"][1]:                        # the servo horn's pad in the elevon (the servo's bay limits the slot depth: hs_depth)
        bans.append((A["HP"][0] - 1, A["HP"][1]))
    # a ban the design's own layout already crosses was the designer's decision (e.g. a slot's webs beside the
    # servo pocket): it does not count. A slot in a joint's sleeve does: the part falls apart in vase mode
    zc = [S.zone(h) for h in S.hs]
    return joints + [(a, b) for a, b in bans if not any(zz[1] > a and zz[0] < b for zz in zc)]


def limits(S):
    """what the search respects, from the geometry (never the design's present hinge positions: a search that kept to their
    span could not leave a bad layout): bans, the slot depths and skin cover a hinge needs - full slots where the section
    allows them, else no less than the design's own"""
    cur, full = sorted(S.hs), 0.6*S.AE["hinge_slot"][1]
    return dict(bans=bans_of(S), dw=min([full] + [S.depth(h)[0] for h in cur]), de=min([full] + [S.depth(h)[1] for h in cur]),
                gap=min([S.AE["lw"]] + [S.gap(h) for h in cur]))


def feasible(S, hs, lim):
    z = [S.zone(h) for h in hs]
    if any(z[i + 1][0] < z[i][1] + 2 for i in range(len(z) - 1)):
        return False
    n = [0]*len(S.free)
    for zz in z:                                             # every zone inside one part's free range, clear of the bans
        k = next((k for k, (a, b) in enumerate(S.free) if zz[0] >= a - 1e-6 and zz[1] <= b + 1e-6), None)
        if k is None or any(zz[1] > a and zz[0] < b for a, b in lim["bans"]):
            return False
        n[k] += 1
    if min(n) < 2:                                           # 2 hinges per printed part: its glued joint is no bearing
        return False
    return all(S.depth(h)[0] >= lim["dw"] - 1e-6 and S.depth(h)[1] >= lim["de"] - 1e-6 and S.gap(h) >= lim["gap"] - 1e-6 for h in hs)


def spread(S, hs):
    """0 for well spread hinges; grows with the longest free length over what an even layout has (one hinge that lets go,
    uneven prints and a gap that opens at a free end are not in the beam's utilisation)"""
    even = (S.s1 - S.s0)/len(hs); hs = sorted(hs)
    ends = max(hs[0] - S.s0, S.s1 - hs[-1]); mid = max(b - a for a, b in zip(hs[:-1], hs[1:]))
    return max(0.0, mid/(GAP_MAX*even) - 1) + max(0.0, ends/(END_MAX*even) - 1)


def layout_results(D, S, hs, cases):
    """utilisation and results over the load cases, and for a surface on a fuselage servo the same without its shaft as the end bearing
    (a fault: utilisation(fault))"""
    rs = [surface_static(D, S, hs, L) for L in cases]; u = max(utilisation(D, r) for r in rs)
    if S.fs:
        u = max([u] + [utilisation(D, surface_static(D, S, hs, L, bearing=False), True) for L in cases])
    return u, rs


def shares(S, n):
    """how n hinges can be shared among the printed parts (2 or more each): by length first, then the others by their distance from it"""
    P = len(S.free); L = np.array([b - a for a, b in S.free])
    even = [2]*P
    while sum(even) < n:
        even[int(np.argmax([x/c for x, c in zip(L, even)]))] += 1
    every = [c for c in itertools.product(range(2, n - 2*(P - 1) + 1), repeat=P) if sum(c) == n]
    return sorted(every, key=lambda c: sum(abs(x - y) for x, y in zip(c, even)))[:4]


def seeds(S, n, k, cnt=None):
    """n hinges shared among the printed parts (cnt; by length), evenly in each part's free range; k > 0: jittered"""
    rng = np.random.default_rng(k)
    z0, z1 = S.zone(0.0); rg = [(a - z0, b - z1) for a, b in S.free]
    out = []
    for (a, b), c in zip(rg, cnt or shares(S, n)[0]):
        t = np.linspace(0, 1, c) if k == 0 else np.sort(rng.uniform(0, 1, c))
        out += [round(a + 0.5 + x*(b - a - 1)) for x in t]
    return sorted(out)


def hinge_search(D, S, cases, n=None, quick=False):
    """coordinate descent over the hinge stations (1 mm) from the design's layout and spread starts: ((utilisation, stations,
    results) of the best, (utilisation, results) of the design). Cost: utilisation + spread"""
    cur = sorted(S.hs); n = max(n or len(cur), 2*len(S.free)); lim = limits(S); memo = {}

    def cost(hs):
        k = tuple(hs)
        if k not in memo:
            memo[k] = (layout_results(D, S, hs, cases)[0] + spread(S, hs)) if feasible(S, hs, lim) else 1e9
        return memo[k]
    lo, hi = S.free[0][0], S.free[-1][1]
    move = lambda hs, i, d: sorted(hs[:i] + [min(hi, max(lo, hs[i] + d))] + hs[i + 1:])

    def clash(hs):                                           # mm by which an infeasible layout misses the rules
        z = [S.zone(h) for h in hs]; t = sum(max(0.0, z[i][1] + 2 - z[i + 1][0]) for i in range(len(z) - 1))
        for h, zz in zip(hs, z):
            t += min(max(0.0, a - zz[0]) + max(0.0, zz[1] - b) for a, b in S.free)
            t += sum(max(0.0, min(zz[1] - a, b - zz[0])) for a, b in lim["bans"])
            t += 10*(max(0.0, lim["dw"] - S.depth(h)[0]) + max(0.0, lim["de"] - S.depth(h)[1]) + max(0.0, lim["gap"] - S.gap(h)))
        return t
    best = (1e9, None)
    for st0 in ([list(cur)] if n == len(cur) else []) + [seeds(S, n, k) for k in range(3 if quick else 7)] \
            + [seeds(S, n, k, c) for c in shares(S, n)[1:] for k in range(2)]:   # (a part with a servo bay may have no room for its share)
        hs = sorted(st0)
        for _ in range(80):                                  # an infeasible start: to the nearest feasible layout
            if cost(hs) < 1e9:
                break
            t = min((move(hs, i, d) for i in range(n) for d in (1, -1, 4, -4, 12, -12, 30, -30)), key=lambda t: (clash(t), abs(np.subtract(t, hs)).sum()))
            if clash(t) >= clash(hs) - 1e-9:
                break
            hs = t
        c = cost(hs)
        if c >= 1e9:
            continue
        for step in (32, 16, 8, 4, 2, 1):
            improved = True
            while improved:
                improved = False
                for i in range(n):
                    for d in (step, -step):
                        t = move(hs, i, d); ct = cost(t)
                        if ct < c - 1e-4:
                            hs, c, improved = t, ct, True
        if c < best[0]:
            best = (c, hs)
    u, rs = layout_results(D, S, best[1], cases) if best[1] else (1e9, None)
    return (u, best[1], rs), layout_results(D, S, cur, cases)


def place_hinges(D, S, cases, quick=False):
    """the design's layout, the best one with as many hinges and - when that is overloaded - the best with up to four more; "new":
    the recommended stations, or None when the design's are as good (within 5 %) and allowed"""
    (cb, hb, rb), (cc, rc) = hinge_search(D, S, cases, quick=quick)
    plus = None
    for k in (1, 2, 3, 4):
        if hb and cb <= 1:
            break
        p = hinge_search(D, S, cases, n=max(len(S.hs), 2*len(S.free)) + k, quick=quick)[0]
        if p[1] and (plus is None or p[0] < plus[0] - 0.02):
            plus = p
        if p[0] <= 1:
            break
    ok = feasible(S, sorted(S.hs), limits(S))
    new, un = (plus[1], plus[0]) if plus and plus[0] < cb - 0.05 else (hb, cb)
    if new and ok and un + spread(S, new) > cc + spread(S, S.hs) - 0.05:
        new = None
    # "best": the recommended layout (the design's own when nothing better was found)
    if new is None:
        best = (cc, sorted(S.hs), rc)
    else:
        best = plus if plus and new == plus[1] else (cb, hb, rb)
    return dict(S=S, cur=sorted(S.hs), u_cur=cc, r_cur=rc, best=best[1], u_best=best[0], r_best=best[2], new=new, ok_cur=ok,
                sp_cur=spread(S, S.hs), sp_best=spread(S, best[1]))


# ---------------------------------------------------------------- structural model for flutter
def flex_model(D, cur_main, cur_rear, shell_k, masters):
    """the FEM half wing reduced to heave (DY) and pitch about the span axis (RX) at the master stations: K (SI)"""
    sc = D.sc
    extra = {}
    for j, k in enumerate(masters):
        extra[f"F{j}"] = [(f"S{k}", "FY", 1.0)]
        extra[f"M{j}"] = [(f"S{k}", "MX", 1.0)]
    m, rods = F.wing_model(D, cur_main, cur_rear, sc["main_end"], sc["rear_end"], shell_k, (), extra=extra)
    n = len(masters); Fm = np.zeros((2*n, 2*n))
    for j in range(n):
        for col, cb in ((j, f"F{j}"), (n + j, f"M{j}")):
            for i, k in enumerate(masters):
                nd = m.nodes[f"S{k}"]
                Fm[i, col] = nd.DY[cb]; Fm[n + i, col] = nd.RX[cb]
    # SI: DY mm -> m, FY N; MX N mm -> N m; RX rad
    sc_ = np.r_[np.full(n, 1e-3), np.ones(n)]               # output scale
    si_ = np.r_[np.ones(n), np.full(n, 1e3)]                 # input: 1 N m = 1000 N mm
    Fsi = Fm*sc_[:, None]*si_[None, :]
    Fsi = (Fsi + Fsi.T)/2
    return np.linalg.inv(Fsi)


def ring_points(ring, n=12):
    p = np.asarray(ring, float); q = np.roll(p, -1, 0); L = np.linalg.norm(q - p, axis=1); cs = np.r_[0, np.cumsum(L)]
    u = (np.arange(n) + 0.5)/n*cs[-1]
    return np.c_[np.interp(u, cs, np.r_[p[:, 0], p[0, 0]]), np.interp(u, cs, np.r_[p[:, 1], p[0, 1]])]


class Aeroelastic:
    """half-wing aeroelastic model: wing masters (W, R), surface nodes (U, beta), rigid DOFs (sym: Z, Theta; anti: phi)"""
    def __init__(self, D, m, Ss, hs_by, args, shell_k=1.0, mode="sym", k_t_scale=1.0, balance=False, rods=None):
        self.D, self.m = set_inertia(D, m), m
        sc = D.sc; s = D.s
        self.mode = mode
        # masters: ~20 stations, root excluded
        nm = 20 if not args.quick else 12
        masters = sorted(set(int(round(x)) for x in np.linspace(1, len(s) - 1, nm)))
        self.masters = masters; sm = s[masters]
        Kw = flex_model(D, rods[0], rods[1], shell_k, masters)
        nW = len(masters)
        # surfaces
        blocks = [Kw]; self.sdofs = []
        off = 2*nW
        for S in Ss:
            hs = hs_by[S.surf]
            nodes = sorted(set([round(x, 2) for x in list(S.st) + list(hs) + [S.drive_s]]))
            nodes = np.array([x for i, x in enumerate(nodes) if i == 0 or x - nodes[i - 1] > 0.5])
            sec = lambda x: D.elsecs[S.idx[int(np.argmin(abs(S.st - x)))]]
            mid = (nodes[:-1] + nodes[1:])/2
            EI = [MAT["lwpla"]["E"]*shell_k*sec(x)["Iz"] for x in mid]; GJ = [MAT["lwpla"]["G"]*sec(x)["J"] for x in mid]
            K = beam_K(nodes, EI, GJ, S.cosL)                  # N, mm: u mm, psi rad, beta (about the axis) rad
            ih = [int(np.argmin(abs(nodes - h))) for h in hs]; idr = int(np.argmin(abs(nodes - S.drive_s)))
            for i in ih:
                K[3*i, 3*i] += S.k_h; K[3*i + 2, 3*i + 2] += S.k_hr
            K[3*idr + 2, 3*idr + 2] += S.k_t*k_t_scale
            if S.fs:
                K[0, 0] += 50.0
            # SI: u mm -> m, beta streamwise = beta_axis cosL  ->  beta_axis = beta / cosL
            nn = len(nodes); T = np.zeros((3*nn, 3*nn))
            for i in range(nn):
                T[3*i, 3*i] = 1e3; T[3*i + 1, 3*i + 1] = 1.0; T[3*i + 2, 3*i + 2] = 1/S.cosL
            Ksi = T.T @ K @ T                                  # energies in N mm -> /1000 for N m
            Ksi /= 1000
            # condense psi (massless)
            a = [3*i for i in range(nn)] + [3*i + 2 for i in range(nn)]; b = [3*i + 1 for i in range(nn)]
            Kc = Ksi[np.ix_(a, a)] - Ksi[np.ix_(a, b)] @ solve(Ksi[np.ix_(b, b)], Ksi[np.ix_(b, a)])
            blocks.append(Kc)
            self.sdofs.append(dict(S=S, nodes=nodes, off=off, n=nn, idr=idr, ih=ih, k_drive=S.k_t*k_t_scale/S.cosL**2/1000))
            off += 2*nn
        nr = {"sym": 2, "anti": 1, "clamp": 0}[mode]
        self.nr = nr; self.nW = nW
        N = off + nr; self.N = N
        K = np.zeros((N, N)); o = 0
        for B in blocks:
            K[o:o + len(B), o:o + len(B)] = B; o += len(B)
        self.K = K
        # ---- interpolation of the wing DOFs to the FEM stations (root fixed)
        ns = len(s)
        IW = np.zeros((ns, nW)); IR = np.zeros((ns, nW))
        for j in range(nW):
            e = np.zeros(nW + 1); e[j + 1] = 1
            xs = np.r_[0.0, sm]
            IW[:, j] = CubicSpline(xs, e, bc_type=((1, 0.0), "natural"))(s)
            IR[:, j] = np.interp(s, xs, e)
        self.IW, self.IR = IW, IR
        # ---- mass points: rows of displacement (z up, x aft) over the DOFs, in m
        xcg = sc["CG"]/1000
        rows_z, rows_x, mass = [], [], []
        ds = np.gradient(s)
        mlin = self.wing_mlin()
        for k in range(ns):
            ring = D.st[k]["ring"]; P = ring_points(ring)
            mk = mlin[k]*ds[k]
            xa, ya = D.xax[k], D.yax[k]
            for (x, z) in P:
                rz, rx = np.zeros(N), np.zeros(N)
                rz[:nW] = IW[k]; rz[nW:2*nW] = IR[k]*(x - xa)/1000
                rx[nW:2*nW] = -IR[k]*(z - ya)/1000
                self._rigid(rz, rx, x/1000, z/1000, (sc["bw"] + s[k])/1000, xcg)
                rows_z.append(rz); rows_x.append(rx); mass.append(mk/len(P))
            # rods
            for key, gpm, end in (("main", sc["main_gpm"], sc["main_end"]), ("rear", sc["rear_gpm"], sc["rear_end"])):
                if s[k] <= end + 1e-6:
                    x, z = D.st[k][key][0], D.st[k][key][1]
                    rz, rx = np.zeros(N), np.zeros(N)
                    rz[:nW] = IW[k]; rz[nW:2*nW] = IR[k]*(x - xa)/1000
                    self._rigid(rz, rx, x/1000, z/1000, (sc["bw"] + s[k])/1000, xcg)
                    rows_z.append(rz); rows_x.append(rx); mass.append(gpm/1e6*ds[k])
        # point items: servo, winglet
        def point(sv, x, z, mm):
            k = int(np.argmin(abs(s - sv)))
            rz, rx = np.zeros(N), np.zeros(N)
            rz[:nW] = IW[k]; rz[nW:2*nW] = IR[k]*(x - D.xax[k])/1000
            self._rigid(rz, rx, x/1000, z/1000, (sc["bw"] + sv)/1000, xcg)
            rows_z.append(rz); rows_x.append(rx); mass.append(mm)
        AE = Ss[0].AE if Ss else None
        if sc["WS"] and AE and AE["SV_CC"][1]:
            k = int(np.argmin(abs(s - AE["SV_CC"][1])))
            point(AE["SV_CC"][1], AE["SV_CC"][0], D.secs[k]["yc"], sc["servo_m"]/1000)
        if sc["winglet"]:
            k = len(s) - 1
            point(s[k], D.st[k]["xle"] + 0.5*D.st[k]["c"], D.secs[k]["yc"] + sc["WL_HV"]/2, sc["WL_M"]/1000)
        # surfaces
        self.m_surf = 0.0; self.surf_info = []
        for sd in self.sdofs:
            S = sd["S"]; nodes = sd["nodes"]; o = sd["off"]; nn = sd["n"]
            SB, mtot = 0.0, 0.0
            # mass points at two Gauss points of every surface element (each node carries mass), on the nearest section
            ml = lambda x: float(np.interp(x, S.st, S.mlin))
            for e in range(nn - 1):
                for g in (0.2113, 0.7887):
                    sv = nodes[e] + g*(nodes[e + 1] - nodes[e]); Le = nodes[e + 1] - nodes[e]
                    kk = S.idx[int(np.argmin(abs(S.st - sv)))]
                    mk = ml(sv)*Le/2
                    if mk <= 0:
                        continue
                    P = ring_points(D.st[kk]["elring"])
                    hx = D.st[kk]["hinge"][0]
                    i0, t = e, g
                    for (x, z) in P:
                        rz, rx = np.zeros(N), np.zeros(N)
                        rz[:nW] = IW[kk]; rz[nW:2*nW] = IR[kk]*(x - D.xax[kk])/1000
                        rx[nW:2*nW] = -IR[kk]*(z - D.yax[kk])/1000
                        rz[o + i0] += 1 - t; rz[o + i0 + 1] += t                       # U
                        rz[o + nn + i0] += -(1 - t)*(x - hx)/1000; rz[o + nn + i0 + 1] += -t*(x - hx)/1000   # beta, TE down
                        self._rigid(rz, rx, x/1000, z/1000, (sc["bw"] + sv)/1000, xcg)
                        rows_z.append(rz); rows_x.append(rx); mass.append(mk/len(P))
                        SB += mk/len(P)*(x - hx); mtot += mk/len(P)
            for sv, (pa, pb) in zip(S.AE["EL_JS"], S.AE["PIN_Z"]) if S.pin else ():      # the steel pins on the axis at the elevon joints
                mp = 7.85e-6*math.pi/4*4*(pb - pa)   # 2 mm steel
                kk = int(np.argmin(abs(s - sv))); wts = np.interp(sv, nodes, np.arange(nn)); i0 = int(min(nn - 2, math.floor(wts))); t = wts - i0
                rz, rx = np.zeros(N), np.zeros(N)
                rz[:nW] = IW[kk]; rz[nW:2*nW] = IR[kk]*(D.st[kk]["hinge"][0] - D.xax[kk])/1000
                rz[o + i0] += 1 - t; rz[o + i0 + 1] += t
                self._rigid(rz, rx, D.st[kk]["hinge"][0]/1000, D.st[kk]["hinge"][1]/1000, (sc["bw"] + sv)/1000, xcg)
                rows_z.append(rz); rows_x.append(rx); mass.append(mp)
            bal = 0.0
            if balance and mtot > 0 and SB > 0:              # mass balance: lead in the nose (5 mm ahead of the axis) for cg on the axis
                bal = SB/5.0
                for j, kk in enumerate(S.idx):
                    sv = s[kk]; mk = S.mlin[j]*(np.gradient(S.st)[j] if len(S.st) > 1 else 1)
                    share = mk/mtot*bal
                    wts = np.interp(sv, nodes, np.arange(nn)); i0 = int(min(nn - 2, math.floor(wts))); t = wts - i0
                    hx, hz = D.st[kk]["hinge"][0] - 5, D.st[kk]["hinge"][1]
                    rz, rx = np.zeros(N), np.zeros(N)
                    rz[:nW] = IW[kk]; rz[nW:2*nW] = IR[kk]*(hx - D.xax[kk])/1000
                    rz[o + i0] += 1 - t; rz[o + i0 + 1] += t
                    rz[o + nn + i0] += (1 - t)*5/1000; rz[o + nn + i0 + 1] += t*5/1000
                    self._rigid(rz, rx, hx/1000, hz/1000, (sc["bw"] + sv)/1000, xcg)
                    rows_z.append(rz); rows_x.append(rx); mass.append(share)
            self.surf_info.append(dict(surf=S.surf, m=mtot, SB=SB, xcg_aft=SB/mtot if mtot else 0, balance=bal))
        Rz, Rx, mv = np.array(rows_z), np.array(rows_x), np.array(mass)
        self.m_half = float(mv.sum())
        # rigid body remainder (fuselage, battery, ...): mass and inertia of the whole aircraft minus the wing half
        if nr:
            M0 = Rz.T @ (Rz*mv[:, None]) + Rx.T @ (Rx*mv[:, None])
            mrest = sc["AUW"]/2/1000 - self.m_half
            Ixx, Iyy = D.I[0], D.I[1]                       # kg m2 (VLM as built)
            M = M0.copy()
            if mode == "sym":
                # the remainder (fuselage, battery, ...) closes the half aircraft's mass, first moment and pitch inertia
                # about the CG: plunge-pitch decoupled, pitch inertia the VLM's Iyy / 2
                iz, it = N - 2, N - 1
                I_half = M0[it, it]
                mr = max(sc["AUW"]/2/1000 - M0[iz, iz], 0.05*sc["AUW"]/2/1000)   # remainder mass (> 0)
                M[iz, iz] = M0[iz, iz] + mr
                M[iz, it] = M[it, iz] = 0.0
                # the remainder's 2x2 block [mr, -S; -S, Ir] must be positive definite: Ir > S^2 / mr
                M[it, it] = max(Iyy/2, I_half + 1.05*M0[iz, it]**2/mr + 1e-7)
                self.rest = dict(m=mrest, I=M[it, it] - I_half)
            else:
                ip = N - 1
                I_half = M0[ip, ip]
                M[ip, ip] = max(Ixx/2, 1.02*I_half)
                self.rest = dict(m=mrest, I=M[ip, ip] - I_half)
            self.M = M
        else:
            self.M = Rz.T @ (Rz*mv[:, None]) + Rx.T @ (Rx*mv[:, None])
            self.rest = None
        self.M = (self.M + self.M.T)/2
        self.Rz, self.mv = Rz, mv                            # mass points (vertical motion rows, kg): gravity / inertia loads
        self.build_strips()

    def wing_mlin(self):
        """kg / mm of the wing sections (one side), without the control surface item"""
        D = self.D; sc = D.sc; s = D.s
        per = np.array([q["per"] for q in D.secs]); m = np.zeros(len(s))
        for k, (a, b) in enumerate(D.wsec):
            sel = (s >= a - 1e-6) & (s <= b + 1e-6)
            if sel.sum() > 1:
                w = per*sel; m += w/np.trapezoid(w, s)*sc["WNG_M"][k]/2
        return m/1000

    def _rigid(self, rz, rx, x, z, y, xcg):
        if self.mode == "sym":
            rz[-2] += 1.0; rz[-1] += -(x - xcg); rx[-1] += z
        elif self.mode == "anti":
            rz[-1] += y

    def build_strips(self):
        """aero strips: rows mapping the DOFs to [h (down), alpha (nose up), beta] at the strip's reference axis"""
        D, m = self.D, self.m; sc = D.sc; s = D.s; N = self.N; nW = self.nW
        L = m.lin(sc["CG"])
        y = L["R0"]["strip_y"]; k = y > 0
        cla_y, cla = y[k], L["da"]["strip_cl"][k]*180/math.pi
        o = np.argsort(cla_y); cla_y, cla = cla_y[o], cla[o]
        self.eta = {}
        for S in [sd["S"] for sd in self.sdofs]:
            P = m.el if S.surf == "el" or m.fp is None else m.fp
            i = int(np.where(VW.DEFL == 2.5)[0][0])
            self.eta[S.surf] = float(P.eta[i])
        strips = []
        xcg = sc["CG"]/1000
        # wing strips at the FEM stations (tributary width)
        e = np.r_[s[0], (s[:-1] + s[1:])/2, s[-1]]
        for kk in range(len(s)):
            dy = (e[kk + 1] - e[kk])/1000
            if dy <= 0:
                continue
            r = D.st[kk]; c = r["c"]/1000; b = c/2
            xm = (r["xle"] + r["c"]/2)/1000; xr = D.xax[kk]/1000
            a = (xr - xm)/b
            f = float(np.interp(sc["bw"] + s[kk], cla_y, cla))/(2*math.pi)
            rows = np.zeros((4, N))
            rows[0, :nW] = -self.IW[kk]                       # h down = -W
            rows[1, nW:2*nW] = -self.IR[kk]                   # alpha nose up = -RX
            if self.mode == "sym":
                rows[0, -2] = -1.0; rows[0, -1] = (xr - xcg); rows[1, -1] = 1.0
            elif self.mode == "anti":
                rows[0, -1] = -(sc["bw"] + s[kk])/1000
            flap, ch, eta = False, 0.0, 1.0
            for sd in self.sdofs:
                S = sd["S"]
                if S.s0 <= s[kk] <= S.s1 and r["elring"]:
                    flap = True; ch = (r["hinge"][0]/1000 - xm)/b; eta = self.eta[S.surf]
                    wts = np.interp(s[kk], sd["nodes"], np.arange(sd["n"])); i0 = int(min(sd["n"] - 2, math.floor(wts))); t = wts - i0
                    rows[2, sd["off"] + sd["n"] + i0] = 1 - t; rows[2, sd["off"] + sd["n"] + i0 + 1] = t
                    rows[3, sd["off"] + i0] = -(1 - t); rows[3, sd["off"] + i0 + 1] = -t       # flap heave down = -U
            strips.append(dict(b=b, a=a, c=min(0.98, max(-0.98, ch)), f=f, eta=eta, flap=flap, dy=dy, rows=rows, y=(sc["bw"] + s[kk])/1000,
                               xr=xr))
        # fuselage strips (rigid motion only)
        if self.mode in ("sym", "anti"):
            body = [q for q in m.st if q[0] < sc["bw"] - 1e-6]
            yb = [q[0] for q in body] + [sc["bw"]]
            for j, q in enumerate(body):
                dy = (yb[j + 1] - yb[j])/1000
                c = q[2]/1000; b = c/2; xm = (q[1] + q[2]/2)/1000
                a = (xcg - xm)/b
                f = float(np.interp(q[0] + dy*500, cla_y, cla))/(2*math.pi)
                rows = np.zeros((4, N))
                if self.mode == "sym":
                    rows[0, -2] = -1.0; rows[1, -1] = 1.0
                else:
                    rows[0, -1] = -(q[0]/1000 + dy/2)
                strips.append(dict(b=b, a=a, c=0.0, f=f, eta=1.0, flap=False, dy=dy, rows=rows, y=q[0]/1000 + dy/2, xr=xcg))
        self.strips = strips; self.sa = Strips(strips); self._phi = self._rphi = None

    def A(self, w, V, Phi=None):
        """generalised aerodynamic matrix (full or modal) at w rad/s and V m/s"""
        SA = self.sa
        if Phi is None:
            R = SA.R
        else:                                                 # (one modal basis per flutter run)
            if self._phi is not Phi:
                self._phi, self._rphi = Phi, SA.R @ Phi
            R = self._rphi
        AR = (SA.matrices(V, w)*SA.dy[:, None, None]) @ R
        return R.reshape(-1, R.shape[2]).T @ AR.reshape(-1, R.shape[2])

    def modes(self, nm=14):
        lam, Phi = eigh(self.K, self.M)
        lam = np.clip(lam, 0, None)
        o = np.argsort(lam); lam, Phi = lam[o], Phi[:, o]
        return np.sqrt(lam[:nm]), Phi[:, :nm]

    def classify(self, phi):
        """which DOFs the mode's kinetic energy sits in"""
        Mphi = self.M @ phi; e = phi*Mphi
        nW = self.nW
        parts = {"bending": e[:nW].sum(), "torsion": e[nW:2*nW].sum()}
        for sd in self.sdofs:
            o, n = sd["off"], sd["n"]
            nm = "elevon" if sd["S"].surf == "el" else "flaperon"
            parts[f"{nm} heave"] = e[o:o + n].sum(); parts[f"{nm} rotation"] = e[o + n:o + 2*n].sum()
        if self.mode == "sym":
            parts["plunge"] = e[-2]; parts["pitch"] = e[-1]
        elif self.mode == "anti":
            parts["roll"] = e[-1]
        tot = sum(abs(v) for v in parts.values())
        return sorted(((k, abs(v)/tot) for k, v in parts.items()), key=lambda t: -t[1])


def mode_name(cls):
    k, f = cls[0]
    if f > 0.75 or len(cls) < 2 or cls[1][1] < 0.15:
        return k
    return f"{k} + {cls[1][0]}"


def pk(model, Vs, nm=14):
    """p-k: frequency (Hz) and aerodynamic damping ratio of each mode over the speeds. Rigid-body modes (zero
    frequency in vacuo) are seeded at several frequencies; the oscillatory root (short period) is kept for the
    first, the aperiodic one for the others."""
    wn, Phi = model.modes(nm)
    Mr = Phi.T @ model.M @ Phi; Kr = Phi.T @ model.K @ Phi
    n = len(wn)
    names = [mode_name(model.classify(Phi[:, j])) for j in range(n)]
    rigid = [j for j in range(n) if wn[j] < 0.3]
    if rigid and model.mode == "sym":
        names[rigid[0]] = "short period"
        for j in rigid[1:]:
            names[j] = "plunge (aperiodic)"
    elif rigid and model.mode == "anti":
        for j in rigid:
            names[j] = "roll subsidence"
    guess = [complex(-1e-3, max(w, 0.3)) for w in wn]
    vecs = [np.eye(n)[j].astype(complex) for j in range(n)]
    if rigid and model.mode == "sym":                         # short period: the rigid mode with the most pitch
        it = model.N - 1
        k = max(rigid, key=lambda j: abs(Phi[it, j]))
        o = [k] + [j for j in rigid if j != k]
        for j, jj in zip(rigid, o):
            vecs[j] = np.eye(n)[jj].astype(complex)
    res = np.full((len(Vs), n, 2), np.nan)
    Minv = np.linalg.inv(Mr)
    mac = lambda u, v: abs(np.vdot(u, v))**2/max(1e-30, (np.vdot(u, u)*np.vdot(v, v)).real)

    def converge(p, v0, V):
        v = v0
        for it in range(40):
            w = max(abs(p.imag), 0.05)
            A = model.A(w, V, Phi)
            Ast = np.block([[np.zeros((n, n)), np.eye(n)], [-Minv @ (Kr - A.real), Minv @ (A.imag/w)]])
            ev, EV = np.linalg.eig(Ast)
            keep = ev.imag >= -1e-9
            ev, EV = ev[keep], EV[:n, keep]
            sc_ = [mac(EV[:, i], v0) - 0.3*abs(ev[i] - p)/max(1.0, abs(p)) for i in range(len(ev))]
            i = int(np.argmax(sc_))
            pn, v = ev[i], EV[:, i]
            if abs(pn - p) < 1e-4*max(1.0, abs(p)):
                return pn, v
            p = pn
        return p, v
    for iv, V in enumerate(Vs):
        for j in range(n):
            if rigid and model.mode == "sym" and j == rigid[0]:
                cands = [converge(p0, vecs[j], V) for p0 in ([guess[j]] + [complex(-0.5*w, w) for w in (0.5*V, 1.5*V, 3*V)])]
                osc = [c for c in cands if abs(c[0].imag) > 0.3]
                p, v = max(osc, key=lambda c: mac(c[1], vecs[j])) if osc else cands[0]
            else:
                p, v = converge(guess[j], vecs[j], V)
            guess[j], vecs[j] = p, v
            res[iv, j] = (abs(p.imag)/(2*math.pi), -p.real/max(abs(p), 1e-9))
    return wn/(2*math.pi), names, res


def first_crossing(Vs, res, names, zs=0.01, wmin_hz=0.3):
    """lowest speed where an oscillatory mode's aerodynamic damping falls below -zs (the structural damping it
    overcomes): (V, Hz, mode) or None"""
    best = None
    for j in range(res.shape[1]):
        if "aperiodic" in names[j]:                          # no plunge stiffness, no gravity: not a flutter candidate
            continue
        z = res[:, j, 1] + zs; f = res[:, j, 0]
        for i in range(1, len(Vs)):
            if z[i - 1] >= 0 and z[i] < 0 and f[i] > wmin_hz:
                t = z[i - 1]/(z[i - 1] - z[i]); V = Vs[i - 1] + t*(Vs[i] - Vs[i - 1])
                if best is None or V < best[0]:
                    best = (V, f[i - 1] + t*(f[i] - f[i - 1]), names[j])
                break
    return best


def divergence(model):
    """clamped: K x = V^2 A0 x  ->  lowest positive real V"""
    A0 = model.A(0.0, 1.0).real
    lam = eig(model.K, A0, right=False)
    lam = lam[np.isfinite(lam)]
    v = [math.sqrt(l.real) for l in lam if abs(l.imag) < 1e-6*max(1, abs(l.real)) and l.real > 0]
    return min(v) if v else float("inf")


def effectiveness(model, Vs, k=0):
    """clamped: roll and pitch moment of a commanded surface (k: index in model.sdofs; 1 rad at the drive) flexible /
    rigid over V"""
    sd = model.sdofs[k]; N = model.N
    o, n, idr = sd["off"], sd["n"], sd["idr"]
    kdr = sd["k_drive"]
    xcg = model.D.sc["CG"]/1000
    def moments(q, V):
        Rl, Pm = 0.0, 0.0
        for st in model.strips:
            As = strip_matrix(st["b"], st["a"], st["c"], V, 0.0, st["f"], st["eta"], st["flap"])
            g = As @ (st["rows"] @ q)
            L = -g[0].real; Ma = g[1].real
            Rl += L*st["y"]*st["dy"]; Pm += (Ma - L*(st["xr"] - xcg))*st["dy"]
        return Rl, Pm
    q_r = np.zeros(N); q_r[o + n:o + 2*n] = 1.0            # rigid: the whole surface turned 1 rad
    out = []
    for V in Vs:
        A0 = model.A(0.0, V).real
        f = np.zeros(N); f[o + n + idr] = kdr
        q = solve(model.K - A0, f)
        R1, P1 = moments(q, V); R0, P0 = moments(q_r, V)
        out.append((V, R1/R0, P1/P0))
    return np.array(out)


# ---------------------------------------------------------------- report
def rods_of(D):
    sc = D.sc
    def bore(d, gpm):
        A = gpm/(MAT["cfrp"]["rho"]*1000)
        return math.sqrt(max(0.0, d*d - 4*A/math.pi)) if A < 0.9*math.pi/4*d*d else 0.0
    return (sc["main_d"], bore(sc["main_d"], sc["main_gpm"])), (sc["rear_d"], bore(sc["rear_d"], sc["rear_gpm"]))


def apply_stations(design, key, fr):
    """write key = [...] into the design file (replacing its assignment or appending one)"""
    p = os.path.join(ROOT, design); src = open(p).read()
    val = "[" + ", ".join(f"{x:.4f}".rstrip("0").rstrip(".") for x in fr) + "]"
    line = f"{key} = {val};   // tools/aeroelastic.py: hinge layout from the FEM beam on the VLM elevon loads"
    rx = re.compile(rf"^{key}\s*=.*?;[^\n]*$", re.M)
    if rx.search(src):
        src = rx.sub(lambda m_: line, src, count=1)
    else:
        src = src.rstrip("\n") + "\n" + line + "\n"
    open(p, "w").write(src)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design"); ap.add_argument("--out", default=None)
    ap.add_argument("--nlim", type=float, default=5.0); ap.add_argument("--nneg", type=float, default=2.5)
    ap.add_argument("--sf", type=float, default=1.5); ap.add_argument("--vd", type=float, default=25.0)
    ap.add_argument("--clmin", type=float, default=-0.35)
    ap.add_argument("--servo-torque", type=float, default=0.2, help="servo holding torque (N m, ASSUMED)")
    ap.add_argument("--servo-deg", type=float, default=3.0, help="servo + linkage compliance at that torque (deg, ASSUMED)")
    ap.add_argument("--margin", type=float, default=1.2, help="flutter / divergence margin on V_D")
    ap.add_argument("--zeta-s", type=float, default=0.01, help="structural damping ratio of the elastic modes (ASSUMED)")
    ap.add_argument("--vmax", type=float, default=None, help="highest speed of the flutter sweep (default 4 x V_D)")
    ap.add_argument("--apply", action="store_true", help="write the recommended hinge stations into the design")
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    import design_io; design_io.need_controls(a.design)  # noqa: E702
    self_test()
    name = os.path.splitext(os.path.basename(a.design))[0]
    a.out = a.out or os.path.join(ROOT, "output", name, "report")
    os.makedirs(a.out, exist_ok=True)
    D = F.Design(a.design, a); sc = D.sc
    env = F.envelope(D, a)
    print(f"{name}: V_S {env['vs1']:.1f}, V_A {env['va']:.1f}, V_D {env['vd']:.1f} m/s", flush=True)
    m = VW.Model(a.design, 12, 40, loaded=False)          # as built: the elastic deformation is computed here
    AE = export_ae(a.design)
    surfs = [Surface(D, AE, "el", a)] + ([Surface(D, AE, "fp", a)] if sc.get("flaperon") else [])
    rods = rods_of(D)

    # ---- 1 hinge placement
    H = {}
    for S in surfs:
        th = min(sc["throw"], 20.0)
        cases = [cs_loads(m, D, S.surf, env["vd"], 10.0, sc["CG"])[:4], cs_loads(m, D, S.surf, env["va"], th, sc["CG"])[:4]]
        lbl = [f"V_D {env['vd']:.0f} m/s, 10°", f"V_A {env['va']:.1f} m/s, {th:g}°"]
        H[S.surf] = h = dict(place_hinges(D, S, cases, a.quick), cases=cases, labels=lbl)
        fmt = lambda hs: ", ".join(f"{x:.0f}" for x in hs)
        print(f"  {S.surf}: hinges {fmt(h['cur'])} -> utilisation {h['u_cur']:.2f}" + ("" if h["ok_cur"] else " (not a layout the search allows)")
              + (f", uneven +{h['sp_cur']:.2f}" if h["sp_cur"] > 0.005 else "")
              + (f"; recommended {fmt(h['new'])} -> {h['u_best']:.2f}" if h["new"] else "; as good as the best found"), flush=True)
    # engine check of the recommended layout
    rec = {}
    for k, h in H.items():
        if h["new"]:
            S = h["S"]; rec["hinge_stations" if k == "el" else "flaperon_hinge_stations"] = [S.frac(x) for x in h["new"]]
    vbad, vline = ([], "")
    if rec:
        vbad, vline, _ = verify(a.design, rec)
        print(f"  engine check of the new layout: {'OK' if not vbad else 'FAIL: ' + '; '.join(vbad)}", flush=True)
    use_new = bool(rec) and not vbad
    if use_new and a.apply:
        for k, fr in rec.items():
            apply_stations(a.design, k, fr)
        print(f"  applied to {a.design}: " + "; ".join(f"{k} = [{', '.join(f'{x:.4f}' for x in v)}]" for k, v in rec.items()))
    hs_cur = {k: h["cur"] for k, h in H.items()}
    hs_new = {k: (h["new"] if use_new and h["new"] else h["cur"]) for k, h in H.items()}

    # ---- 2 flutter, 3 static aeroelastics, 4 sensitivity
    vmax = a.vmax or 4*env["vd"]
    Vs = np.linspace(2.0, vmax, int(vmax/1.0))
    runs = {}
    def run(tag, mode, **kw):
        mdl = Aeroelastic(D, m, surfs, kw.pop("hs", hs_new), a, mode=mode, rods=rods, **kw)
        f0, names, res = pk(mdl, Vs)
        fc = first_crossing(Vs, res, names, a.zeta_s)
        runs[tag] = dict(mode=mode, f0=f0, names=names, res=res, flutter=fc, model=mdl)
        print(f"  {tag}: modes " + ", ".join(f"{n} {f:.1f} Hz" for n, f in zip(names, f0) if f > 0.05)
              + f"; flutter {'%.1f m/s (%.1f Hz, %s)' % fc if fc else 'none below %.0f m/s' % vmax}", flush=True)
        return mdl
    sym = run("symmetric", "sym")
    anti = run("antisymmetric", "anti")
    clamp = Aeroelastic(D, m, surfs, hs_new, a, mode="clamp", rods=rods)
    vdiv = divergence(clamp)
    eff = effectiveness(clamp, np.linspace(5, vmax, 40))
    rev = None
    for i in range(1, len(eff)):
        if eff[i - 1, 1] > 0 and eff[i, 1] <= 0:
            rev = eff[i - 1, 0] + eff[i - 1, 1]/(eff[i - 1, 1] - eff[i, 1])*(eff[i, 0] - eff[i - 1, 0]); break
    print(f"  divergence {vdiv:.0f} m/s, roll reversal {('%.0f m/s' % rev) if rev else 'none below %.0f' % vmax}; "
          f"roll effectiveness at V_D {np.interp(env['vd'], eff[:, 0], eff[:, 1]):.2f}", flush=True)
    sens = []
    if not a.quick:
        for tag, kw in (("drive 10 × stiffer", dict(k_t_scale=10.0)), ("drive 10 % (servo slop)", dict(k_t_scale=0.1)), ("drive disconnected", dict(k_t_scale=1e-4)),
                        ("rods only (shell 10 %)", dict(shell_k=0.1)), ("elevon mass-balanced", dict(balance=True)),
                        ("design's own hinges", dict(hs=hs_cur))):
            if tag == "design's own hinges" and hs_cur == hs_new:
                continue
            for mode in ("sym", "anti"):
                run(f"{mode}: {tag}", mode, **kw)
            sens.append(tag)
    write_report(a, D, m, env, H, rec, vbad, vline, use_new, runs, Vs, vdiv, eff, rev, sens, surfs)


def write_report(a, D, m, env, H, rec, vbad, vline, use_new, runs, Vs, vdiv, eff, rev, sens, surfs):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    sc = D.sc; out = a.out; name = D.name; vd = env["vd"]
    # ---- figures: V-g / V-f
    fig, ax = plt.subplots(2, 2, figsize=(11, 7), sharex=True)
    for col, tag in enumerate(("symmetric", "antisymmetric")):
        R = runs[tag]
        show = [j for j, nm_ in enumerate(R["names"]) if not ("aperiodic" in nm_ or (R["f0"][j] < 0.05 and np.nanmax(R["res"][:, j, 0]) < 0.3))][:8]
        fc = R["flutter"]
        for i, j in enumerate(show):                         # the 8 lowest modes, each its own colour
            nm_ = R["names"][j]; c = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"][i]
            lw = 2.2 if fc and fc[2] == nm_ else 1.2
            ax[0, col].plot(Vs, R["res"][:, j, 0], lw=lw, color=c, label=f"{nm_} ({R['f0'][j]:.0f} Hz)" if R["f0"][j] > 0.05 else nm_)
            ax[1, col].plot(Vs, R["res"][:, j, 1], lw=lw, color=c)
        if fc:
            for r in (0, 1):
                ax[r, col].axvline(fc[0], color="r", lw=1.4, alpha=.5)
        ax[1, col].axhline(-a.zeta_s, color="r", lw=0.6, ls="--")
        for r in (0, 1):
            ax[r, col].axvline(vd, color="k", ls=":", lw=0.8); ax[r, col].axvline(vd*a.margin, color="r", ls=":", lw=0.8)
            ax[r, col].grid(alpha=.3)
        ax[1, col].axhline(0, color="k", lw=0.8)
        ax[1, col].set_ylim(-0.2, 1.0)
        ax[0, col].set(title=f"{tag}: V_D dotted, {a.margin:g} V_D red dotted, flutter red", ylabel="frequency (Hz)")
        top = max(R["res"][:, show, 0].max() if show else 1, 1)
        ax[0, col].set_ylim(0, min(top*1.05, 1.3*max(R["f0"][show]) if show else top))
        ax[1, col].set(xlabel="airspeed (m/s)", ylabel=f"aerodynamic damping ratio (structural {a.zeta_s:g}: dashed)")
        ax[0, col].legend(fontsize=6.5, ncol=2)
    fig.tight_layout(); fig.savefig(os.path.join(out, "aeroelastic_vg.png"), dpi=110); plt.close(fig)
    # ---- hinge layouts: load, sag on the hinges, slot depth (one axis each)
    PAL = ["#257de0", "#f47230", "#00b894", "#f2a600"]
    nS = len(H)
    fig, ax = plt.subplots(nS, 3, figsize=(14, 3.4*nS), squeeze=False)
    for r, (k, h) in enumerate(H.items()):
        S = h["S"]; nmS = "elevon" if k == "el" else "flaperon"
        for i, (lb, (s_, dy_, N_, M_)) in enumerate(zip(h["labels"], h["cases"])):
            ax[r, 0].plot(s_, N_*1000, color=PAL[i], lw=2, label=lb)
        ax[r, 0].set(xlabel="s (mm)", ylabel="N/m", title=f"{nmS}: normal force per span (VLM)")
        ax[r, 0].legend(fontsize=7.5, frameon=False)
        for i, (lbl, rs, hs) in enumerate((("design", h["r_cur"], h["cur"]), ("recommended", h["r_best"], h["best"]))):
            if rs is None:
                continue
            q = max(rs, key=lambda x: x["sag"])
            ax[r, 1].plot(q["nodes"], np.abs(q["u"]), color=PAL[i], lw=2, label=f"{lbl}: hinges at {', '.join(f'{x:.0f}' for x in hs)}")
            ax[r, 1].plot(hs, [0]*len(hs), "^", color=PAL[i], ms=8, clip_on=False)
        ax[r, 1].axhline(sc["hinge_gap"], color="#66727f", ls=":", lw=1)
        ax[r, 1].text(ax[r, 1].get_xlim()[0], sc["hinge_gap"], " hinge gap", color="#66727f", fontsize=7.5, va="bottom")
        ax[r, 1].set(xlabel="s (mm)", ylabel="mm", title="sag on the hinges, worst case (▲ hinges)"); ax[r, 1].set_ylim(bottom=0)
        ax[r, 1].legend(fontsize=7.5, frameon=False)
        ax[r, 2].plot(S.dp_s, S.dp_w, color=PAL[0], lw=2, label="wing side")
        ax[r, 2].plot(S.dp_s, S.dp_e, color=PAL[1], lw=2, label=f"{nmS} side")
        ax[r, 2].set(xlabel="s (mm)", ylabel="mm", title="slot depth the library can cut"); ax[r, 2].set_ylim(bottom=0)
        ax[r, 2].legend(fontsize=7.5, frameon=False)
        for x in ax[r]:
            x.grid(color="#e3e7ec"); x.set_axisbelow(True)
            for sp in ("top", "right"):
                x.spines[sp].set_visible(False)
    fig.tight_layout(); fig.savefig(os.path.join(out, "aeroelastic_hinges.png"), dpi=110); plt.close(fig)
    # ---- effectiveness
    fig, ax = plt.subplots(figsize=(6.5, 3.6))
    ax.plot(eff[:, 0], eff[:, 1], label="roll"); ax.plot(eff[:, 0], eff[:, 2], label="pitch")
    ax.axhline(0, color="k", lw=0.8); ax.axvline(vd, color="k", ls=":", lw=0.8)
    ax.set(xlabel="airspeed (m/s)", ylabel="flexible / rigid", title="elevon effectiveness (root clamped)"); ax.grid(alpha=.3); ax.legend()
    fig.tight_layout(); fig.savefig(os.path.join(out, "aeroelastic_eff.png"), dpi=110); plt.close(fig)

    # ---- markdown
    fl = {k: R["flutter"] for k, R in runs.items()}
    nom = [fl["symmetric"], fl["antisymmetric"]]
    vf = min([x[0] for x in nom if x] + [float("inf")])
    req = a.margin*vd
    L = [f"# {name}: aeroelastics and hinges", "", f"Generated by `tools/aeroelastic.py` from `{a.design}`. Back to the [design report](README.md).", "",
         f"*tools/aeroelastic.py: the FEM wing (tools/fem_wing.py) reduced to its stiffness at {runs['symmetric']['model'].nW} stations, the control surfaces "
         "as beams on their TPU hinges and drive, masses as points on the sections, Theodorsen strip aerodynamics scaled to the VLM's lift slope "
         "(tools/vlm_wing.py), p-k method; hinge loads from the VLM pressure on the control surface. Materials and the servo stiffness are "
         "ASSUMED (see the end).*", "",
         "## Summary", "",
         "| | | |", "|---|---:|---|",
         f"| flight envelope | V_S {env['vs1']:.1f}, V_A {env['va']:.1f}, V_D {vd:.0f} m/s | required margin {a.margin:g} × V_D = {req:.0f} m/s |",
         f"| flutter, symmetric | {('%.0f m/s, %.1f Hz' % nom[0][:2]) if nom[0] else 'none below %.0f m/s' % Vs[-1]} | {nom[0][2] if nom[0] else ''} |",
         f"| flutter, antisymmetric | {('%.0f m/s, %.1f Hz' % nom[1][:2]) if nom[1] else 'none below %.0f m/s' % Vs[-1]} | {nom[1][2] if nom[1] else ''} |",
         f"| divergence (root clamped) | {('%.0f m/s' % vdiv) if vdiv < 10*vd else 'none below 10 V_D'} | |",
         f"| elevon roll effectiveness at V_A / V_D | {np.interp(env['va'], eff[:, 0], eff[:, 1]):.2f} / {np.interp(vd, eff[:, 0], eff[:, 1]):.2f} | "
         f"roll reversal {('at %.0f m/s' % rev) if rev else 'none below %.0f m/s' % eff[-1, 0]} |",
         f"| elevon pitch effectiveness at V_D | {np.interp(vd, eff[:, 0], eff[:, 2]):.2f} | |",
         f"| verdict | **{'OK' if vf >= req and vdiv >= req and (rev is None or rev >= req) else 'BELOW THE MARGIN'}** | "
         f"lowest instability {min(vf, vdiv, rev or float('inf')):.0f} m/s |", ""]
    # hinges
    L += ["## Hinge placement", "", "![hinges](aeroelastic_hinges.png)", ""]
    for k, h in H.items():
        S = h["S"]; nmS = "elevon" if k == "el" else "flaperon"
        L += [f"### {nmS.capitalize()} (s {S.s0:.0f} … {S.s1:.0f}, {len(h['cur'])} hinges, drive {'fuselage servo' if S.fs else 'wing servo horn'} at s {S.drive_s:.0f})", "",
              f"Load from the VLM (pressure on the panels aft of the hinge line; abrupt input: the angle of attack of n = 1, then the full "
              f"deflection, reduced to the viscous effectiveness "
              f"{H[k]['S'] and runs['symmetric']['model'].eta.get(k, 1):.2f}): "
              + "; ".join(f"{lb}: {sum(c[2]*c[1]):.1f} N, hinge moment {sum(c[3]*c[1])/1000:.3f} N m per side" for lb, c in zip(h["labels"], h["cases"])) + ".", "",
              "| layout | stations s (mm) | fractions | utilisation | sag (mm) | web stress (MPa) | glue (MPa) | slot depth wing / surface (mm) |",
              "|---|---|---|---:|---:|---:|---:|---|"]
        for lbl, hs, u, rs in (("design", h["cur"], h["u_cur"], h["r_cur"]), ("recommended", h["new"], h["u_best"], h["r_best"])):
            if rs is None or not hs:
                continue
            L.append(f"| {lbl} | {', '.join(f'{x:.0f}' for x in hs)} | {', '.join(f'{S.frac(x):.3f}' for x in hs)} | {u:.2f} | "
                     f"{max(r['sag'] for r in rs):.2f} | {max(max(r['sig_web']) for r in rs):.1f} | {max(max(r['glue']) for r in rs):.2f} | "
                     f"{' / '.join(f'{min(S.depth(x)[0], 99):.1f}' for x in hs)} ; {' / '.join(f'{S.depth(x)[1]:.1f}' for x in hs)} |")
        L += ["", f"Utilisation = max(sag / hinge gap {sc['hinge_gap']:g} mm, web stress / {MAT['tpu']['s_allow']:g} MPa, glue shear / "
              f"{MAT['glue_lw']['tau']:g} MPa) over both cases"
              + (f", with the servo's shaft as a bearing for its end of the surface and without it (a loose glue joint of the horn: a fault, "
                 f"the hinges then only have to hold: web against its strength of {MAT['tpu']['st']:g} MPa, glue), whichever is worse; the columns beside it: with the bearing" if S.fs else "")
              + f". The search is free over each printed part ({'; '.join(f'{a_:.0f} … {b_:.0f}' for a_, b_ in S.free)}): clear of the "
              + ("servo horn's slot, " if S.fs else "") + "joint pins, part joints and the servo bay, with the slot depth the section allows, 2 hinges or more per part, "
              f"no free length above {GAP_MAX:g} × (span / hinges) between two hinges or {END_MAX:g} × beyond the last ones"
              + (f" (the design's: {'over that by %.0f %%' % (100*h['sp_cur']) if h['sp_cur'] > 0.005 else 'kept'})") + ".", ""]
        if not h["ok_cur"]:
            L += ["**The design's present stations break these rules** (a slot in a joint, the servo bay or the servo horn's slot, or a part with fewer than 2 hinges).", ""]
    if rec:
        L += [f"Engine check of the recommended stations ({'; '.join(f'`{k} = [{chr(44).join(f'{x:.4f}' for x in v)}]`' for k, v in rec.items())}): "
              + ("**OK** (pin, slot and report checks pass)" if not vbad else "**FAIL** " + "; ".join(vbad)) + ".", ""]
        if use_new:
            L += ["The flutter results below use the recommended stations" + (" (written into the design)." if a.apply else
                  "; `--apply` writes them into the design."), ""]
    else:
        L += ["The design's hinge stations are already (within 5 %) the best feasible layout.", ""]
    # flutter
    L += ["## Flutter (p-k)", "", "![V-g](aeroelastic_vg.png)", "",
          "| model | in-vacuo modes (Hz) | flutter |", "|---|---|---|"]
    for tag, R in runs.items():
        md = ", ".join(f"{n} {f:.1f}" for n, f in [(n, f) for n, f in zip(R["names"], R["f0"]) if f > 0.05][:6]) + " …"
        fc = R["flutter"]
        if tag in ("symmetric", "antisymmetric"):
            L.append(f"| {tag} | {md} | {('**%.0f m/s** (%.1f Hz, %s)' % fc) if fc else 'none below %.0f m/s' % Vs[-1]} |")
    mdl = runs["symmetric"]["model"]
    for si in mdl.surf_info:
        nmS = "elevon" if si["surf"] == "el" else "flaperon"
        if si["m"] > 0:
            L += ["", f"* {nmS.capitalize()} per side: {si['m']*1000:.1f} g, centre of mass {si['xcg_aft']:.1f} mm behind the hinge axis "
                  f"(static unbalance {si['SB']*1000:.1f} g mm); mass balance (cg on the axis) would need {si['SB']/5*1000:.1f} g of lead 5 mm "
                  "ahead of the axis" + (" - impractical (more than half the elevon's mass): a stiff, play-free drive is the remedy" if si['SB']/5 > 0.5*si['m'] else "") + "."]
    if mdl.rest:
        L += [f"* Rigid body (symmetric half model): fuselage and contents {mdl.rest['m']*1000:.0f} g, pitch inertia remainder {mdl.rest['I']*1e3:.2f} g m²."]
    L += ["", "## Static aeroelastics", "", "![effectiveness](aeroelastic_eff.png)", "",
          f"* Divergence (root clamped): {('%.0f m/s' % vdiv) if vdiv < 10*vd else 'none below 10 V_D'}; a swept-back wing's bending washes the tip out, which "
          "delays divergence (it is in the FEM stiffness, pitch about the span axis).",
          f"* Elevon effectiveness: the commanded deflection loses part of its moment to the wing's twist and to the hinge moment winding the "
          f"drive back. Roll: {np.interp(env['va'], eff[:, 0], eff[:, 1]):.2f} at V_A, {np.interp(vd, eff[:, 0], eff[:, 1]):.2f} at V_D"
          + (f", **reversal at {rev:.0f} m/s**" if rev else "") + f"; pitch: {np.interp(vd, eff[:, 0], eff[:, 2]):.2f} at V_D.", ""]
    # recommendations
    rc = []
    if vf < req:
        rc.append(f"**Flutter below {a.margin:g} V_D**: stiffen the governing component (see the mode), mass-balance the elevon, or limit the speed.")
    s_slop = [runs.get(f"{m_}: drive 10 % (servo slop)", {}).get("flutter") for m_ in ("sym", "anti")]
    s_free = [runs.get(f"{m_}: drive disconnected", {}).get("flutter") for m_ in ("sym", "anti")]
    s_bal = [runs.get(f"{m_}: elevon mass-balanced", {}).get("flutter") for m_ in ("sym", "anti")]
    mins = lambda xs: min([x[0] for x in xs if x] + [float("inf")])
    if sens:
        L += ["## Sensitivity", "", "| case | symmetric | antisymmetric |", "|---|---|---|"]
        for t in sens:
            fs = [runs.get(f"{m_}: {t}", {}).get("flutter") for m_ in ("sym", "anti")]
            L.append(f"| {t} | " + " | ".join(('%.0f m/s (%.1f Hz, %s)' % f) if f else f"none below {Vs[-1]:.0f}" for f in fs) + " |")
        L.append("")
        if mins(s_slop) < req:
            rc.append(f"**Servo slop matters**: with the drive at 10 % stiffness the elevon flutters at {mins(s_slop):.0f} m/s. Use metal-gear servos, "
                      "short stiff pushrods, no play at the horn; check the linkage for free play regularly.")
        if mins(s_free) < req:
            rc.append(f"A disconnected (or stripped) servo lets the elevon flutter at {mins(s_free):.0f} m/s: the elevon's centre of mass lies behind "
                      "its hinge axis." + (f" Mass balance moves that to {mins(s_bal):.0f} m/s." if mins(s_bal) > mins(s_free) + 1 else ""))
    if rec and use_new and not a.apply:
        rc.append("Hinges: " + "; ".join(f"`{k} = [{', '.join(f'{x:.4f}' for x in v)}]`" for k, v in rec.items()) + " lowers the hinge utilisation "
                  + ", ".join(f"{H[k]['u_cur']:.2f} -> {H[k]['u_best']:.2f}" for k in H if H[k]['best']) + ".")
    for k, h in H.items():
        if h["u_best"] > 1:
            rc.append(f"{'Elevon' if k == 'el' else 'Flaperon'} hinges over-utilised even with {len(h['best'])} hinges ({h['u_best']:.2f}): "
                      "keep below V_D with large deflections, or a wider hinge (`hinge_slot`), a second drive or a shorter surface.")
    L += ["## Recommendations", ""] + ([f"* {r}" for r in rc] if rc else ["* none: flutter, divergence and reversal lie above the margin."]) + [""]
    L += ["## Method and assumptions", "",
          "* **Structure**: the FEM half wing (shell model A; the sensitivity repeats it with model B) clamped at the root face, reduced by unit "
          "loads (heave and pitch moment) at the master stations to its flexibility: exact for static loads there; the sweep's bending-torsion "
          "coupling is in it (pitch about the span axis = the streamwise angle of attack). The control surface: Hermite beam (its LW-PLA shell "
          "section) heaving on the TPU hinges (fixed-guided flex web), torsion, rotation against the drive; the pin joint continuous.",
          f"* **Drive** (ASSUMED): servo {a.servo_torque:g} N m holding torque at {a.servo_deg:g}° compliance ({surfs[0].k_t_nom/1000:.2f} N m/rad), 1:1 horn"
          + ".",
          "* **Mass**: section items of lib/estimate.scad spread by the section perimeter on the section contour, rods on their axes, servo, "
          "winglet, control surface on its own contour (its centre of mass and inertia about the hinge from the shape). Rigid body: the VLM's "
          "inertias (as built) minus the wing half.",
          "* **Aerodynamics**: Theodorsen (1935) strip theory with the flap's T-functions on streamwise strips; circulatory lift scaled by the "
          "VLM's local lift slope / 2π, the flap terms by the viscous elevon effectiveness (NeuralFoil polars). Strip theory has no 3D unsteady "
          "wake: it is usually conservative for flutter of moderate-aspect-ratio wings. The elevon's heave on its hinges carries no aerodynamic "
          "force (its own mode is high). No structural damping (conservative by ~1-3 %).",
          "* **Hinge loads**: VLM (AeroSandbox) at n = 1 with the deflection, the effective deflection of the viscous polars; per strip the "
          "normal force on the panels aft of the hinge and their moment about it.",
          "* Not modelled: free play as a non-linearity (only as a reduced stiffness), servo dynamics, compressibility, the winglet's own "
          "aerodynamics, fuselage flexibility, temperature (PLA softens above ~50 °C: stiffness and flutter speed drop)."]
    open(os.path.join(out, "aeroelastic.md"), "w").write("\n".join(L) + "\n")
    js = dict(design=name, vd=vd, margin=a.margin, flutter_sym=fl["symmetric"], flutter_anti=fl["antisymmetric"], v_flutter=vf if math.isfinite(vf) else None,
              v_div=vdiv if math.isfinite(vdiv) else None, v_rev=rev, roll_eff_vd=float(np.interp(vd, eff[:, 0], eff[:, 1])),
              ok=bool(vf >= req and vdiv >= req and (rev is None or rev >= req)),
              params={k: "[" + ", ".join(f"{x:.4f}" for x in v) + "]" for k, v in rec.items()} if use_new else {},
              hinges={k: dict(cur=h["cur"], u_cur=h["u_cur"], best=h["best"], u_best=h["u_best"], new=bool(h["new"]) and use_new, allowed=h["ok_cur"], uneven=h["sp_cur"],
                              fractions=[h["S"].frac(x) for x in h["best"]] if h["best"] else None) for k, h in H.items()},
              recommended=rec, engine_ok=not vbad, applied=bool(a.apply and use_new),
              sensitivity={t: [runs.get(f"{m_}: {t}", {}).get("flutter") for m_ in ("sym", "anti")] for t in sens})
    json.dump(js, open(os.path.join(out, "aeroelastic.json"), "w"), indent=1, default=float)
    print(f"aeroelastic -> {os.path.join(out, 'aeroelastic.md')} (+ aeroelastic_*.png, aeroelastic.json): flutter "
          f"{('%.0f m/s' % vf) if math.isfinite(vf) else 'none'}, divergence {('%.0f' % vdiv) if math.isfinite(vdiv) else 'none'}, V_D {vd:.0f}")


if __name__ == "__main__":
    main()
