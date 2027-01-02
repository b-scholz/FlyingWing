#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Polars of the whole aircraft from a Navier-Stokes solution (RANS) with OpenFOAM: fuselage, tail cone, wing with its elevons, winglets, fin.

  geometry   tools/cfd_geom.py: the smooth outer surface from the library's functions, the wing in its 1 g shape, elevons deflected
  mesh       tools/cfd_mesh.py: 28 boundary-layer cells (y+ < 1) under tetrahedra, half the aircraft, symmetry plane (Gmsh)
  solver     simpleFoam: steady, incompressible, k-omega SST with the Langtry-Menter transition model (kOmegaSSTLM: the boundary layers
             of these models are laminar over much of the chord), free-stream turbulence 0.1 %, second-order convection
  polar      a sweep of angles at elevon 0, a shorter one at a second setting (the VLM's trim at cl_design, at least 3 deg); every angle at the
             speed of 1 g flight (the VLM's CL there), started from the one before. Forces: mean of the last steps, +- their scatter
  trim       CL, CD, Cm interpolated between the two elevon settings to Cm = 0 about the design's CG -> trimmed polar, L/D, sink; the
             neutral point from dCm/dCL

Why OpenFOAM and not SU2, and how close it comes to a wind tunnel at these Reynolds numbers: docs/cfd.md. In short: trust lift, moment, neutral
point and the differences between parts and settings; the drag at high lift comes out too high (the E387 airfoil at Re 100 000 and 200 000: about +35 % at cl 0.95).
Not in the model: motor and propeller, hinge gaps, pushrods and horns, print roughness, hatch joints.

Finished points are kept in <out>/cfd_points.json: a stopped run goes on where it was. Needs OpenFOAM and Gmsh (make cfd-install).

  python3 tools/cfd.py designs/wing1000_fin_motor.scad --out output/wing1000_fin_motor/report      # -> cfd.md, cfd.png, cfd_flow.png, cfd.json
"""
import argparse
import hashlib
import json
import os
import re
import shutil
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import openfoam as OF  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RHO, G0 = 1.225, 9.81
TU = 0.001                                        # free-stream turbulence intensity
START, FIRST, NEXT, WINDOW, MAXIT = 150, 500, 350, 200, 1500  # steps: first-order start, first angle, each later one, averaged, at most
LAYERS, GROWTH = 28, 1.2
MODEL = 3                                         # raise it when mesh or solver settings change: kept points are then computed again


# ---------------------------------------------------------------- OpenFOAM case (chord-free units: m, speed 1, density 1)
def put(case, f, txt, cls="dictionary"):
    p = os.path.join(case, f); os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, "w", encoding="utf-8") as h: h.write(OF.head(os.path.basename(f), cls) + txt)


def wind(alpha):
    a = np.radians(alpha); return f"({np.cos(a):.9g} 0 {np.sin(a):.9g})"


SCHEMES = """ddtSchemes { default steadyState; }
gradSchemes { default Gauss linear; limited cellLimited Gauss linear 1; grad(U) cellLimited Gauss linear 1; }
divSchemes
{
    default none;
    div(phi,U) bounded Gauss linearUpwind limited;
    "div\\(phi,(k|omega|gammaInt|ReThetat)\\)" bounded Gauss linearUpwind limited;
    div((nuEff*dev2(T(grad(U))))) Gauss linear;
}
laplacianSchemes { default Gauss linear limited 0.33; }
interpolationSchemes { default linear; }
snGradSchemes { default limited 0.33; }
wallDist { method meshWave; }
"""
# (SIMPLEC gives the same forces in about the same time)
SOLUTION = """solvers
{
    "(p|Phi)" { solver GAMG; smoother GaussSeidel; tolerance 1e-9; relTol 0.05; maxIter 30; }
    "(U|k|omega|gammaInt|ReThetat)" { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-10; relTol 0.1; maxIter 10; }
}
potentialFlow { nNonOrthogonalCorrectors 5; }
SIMPLE { consistent no; nNonOrthogonalCorrectors 1; }
relaxationFactors { fields { p 0.3; } equations { U 0.7; ".*" 0.5; } }
"""


# one process per part; no part's border cuts a column of boundary-layer cells (the same case that runs in one piece diverges when it does)
DECOMPOSE = """numberOfSubdomains %d;
method scotch;
constraints { columns { type preserveFaceZones; zones (stacked); } }
"""


def setup(case, alpha, nu, ref, patches, np_):
    """the case's fields and settings; ref: moment reference [x, y, z] (m)"""
    k = 1.5*TU**2; om = k/nu; U = wind(alpha); t = 100*TU
    re_t = 1173.51 - 589.428*t + 0.2196/t**2 if t <= 1.3 else 331.5*(t - 0.5658)**-0.671     # Langtry-Menter's transition onset Re_theta
    def field(name, dim, val, far, wall, cls="volScalarField"):
        put(case, "0/" + name, f"dimensions [{dim}];\ninternalField uniform {val};\nboundaryField\n{{\n    far {{ {far} }}\n    aircraft {{ {wall} }}\n"
                               "    symmetry { type symmetry; }\n}\n", cls)
    io = lambda v: f"type inletOutlet; inletValue uniform {v:.9g}; value uniform {v:.9g};"
    field("U", "0 1 -1 0 0 0 0", U, f"type freestreamVelocity; freestreamValue uniform {U}; value uniform {U};", "type noSlip;", "volVectorField")
    field("p", "0 2 -2 0 0 0 0", 0, "type freestreamPressure; freestreamValue uniform 0; value uniform 0;", "type zeroGradient;")
    field("k", "0 2 -2 0 0 0 0", k, io(k), "type fixedValue; value uniform 0;")
    field("omega", "0 0 -1 0 0 0 0", om, io(om), f"type omegaWallFunction; value uniform {om:.9g};")
    field("nut", "0 2 -1 0 0 0 0", nu, f"type calculated; value uniform {nu:.9g};", "type calculated; value uniform 0;")
    field("gammaInt", "0 0 0 0 0 0 0", 1, io(1), "type zeroGradient;")
    field("ReThetat", "0 0 0 0 0 0 0", re_t, io(re_t), "type zeroGradient;")
    put(case, "constant/turbulenceProperties", "simulationType RAS;\nRAS { RASModel kOmegaSSTLM; turbulence on; printCoeffs off; }\n")
    put(case, "system/fvSchemes", SCHEMES); put(case, "system/fvSolution", SOLUTION)
    put(case, "system/decomposeParDict", DECOMPOSE % np_)
    viscosity(case, nu); control(case, 1, ref, patches)


def viscosity(case, nu):
    put(case, "constant/transportProperties", f"transportModel Newtonian;\nnu {nu:.9g};\n")


def control(case, end, ref, patches, surface=False):
    c = " ".join(f"{x:.9g}" for x in ref)
    f = "".join(f"    f_{p} {{ type forces; libs (forces); writeControl timeStep; writeInterval 5; patches ({p}); rho rhoInf; rhoInf 1; CofR ({c}); log false; }}\n" for p in patches)
    f += "    y { type yPlus; libs (fieldFunctionObjects); writeControl onEnd; }\n"
    if surface:
        f += ("    w { type wallShearStress; libs (fieldFunctionObjects); writeControl onEnd; }\n"
              "    s { type surfaces; libs (sampling); writeControl onEnd; surfaceFormat raw; fields (p wallShearStress); "
              "surfaces { skin { type patch; patches (aircraft); interpolate false; triangulate false; } } }\n")
    put(case, "system/controlDict", "application simpleFoam;\nstartFrom latestTime;\nstartTime 0;\nstopAt endTime;\n"
        f"endTime {end};\ndeltaT 1;\nwriteControl timeStep;\nwriteInterval {end};\npurgeWrite 1;\nwriteFormat binary;\nwritePrecision 9;\n"
        f"runTimeModifiable false;\nfunctions\n{{\n{f}}}\n")


def turn(case, alpha):
    """the restart's far-field wind direction (the flow inside is the start for the new angle)"""
    for p in [x for x in os.listdir(case) if x.startswith("processor")] or [""]:
        t = max((x for x in os.listdir(os.path.join(case, p)) if x.isdigit()), key=int); f = os.path.join(case, p, t, "U")
        with open(f, "rb") as h: b = h.read()
        b, n = re.subn(rb"freestreamValue\s+uniform\s+\([^)]*\)", b"freestreamValue uniform " + wind(alpha).encode(), b)
        with open(f, "wb") as h: h.write(b)


def table(fn):
    with open(fn, encoding="utf-8") as h: return np.array([[float(x) for x in re.sub(r"[()]", " ", ln).split()] for ln in h if ln.strip() and not ln.startswith("#")])


def forces(case, patches, whole=True):
    """{patch: [step (or time: whole=False), force (total, pressure, viscous), moment (...)] rows} over every restart"""
    out = {}
    for p in patches:
        d = os.path.join(case, "postProcessing", "f_" + p); rows = {}
        for t in sorted(os.listdir(d), key=float):
            F, M = table(os.path.join(d, t, "force.dat")), table(os.path.join(d, t, "moment.dat"))
            for a, b in zip(F, M): rows[int(a[0]) if whole else a[0]] = np.r_[a[:10], b[1:10]]
        out[p] = np.array([rows[k] for k in sorted(rows)])
    return out


def coeffs(rows, alpha, S, c):
    """(CL, CD, Cm, CD from pressure, CD from friction) per row, of the whole aircraft from half of it; S, c in m2, m; Cm + nose up"""
    a = np.radians(alpha); ca, sa = np.cos(a), np.sin(a); q = 4/S                                 # 2 halves / (1/2 rho V^2 S)
    D = lambda i: q*(rows[:, i]*ca + rows[:, i + 2]*sa)
    return np.c_[q*(-rows[:, 1]*sa + rows[:, 3]*ca), D(1), q*rows[:, 11]/c, D(4), D(7)]


def settle(H, lo):
    """mean and scatter over the steps from lo on, and the drift between its halves: H columns step, CL, CD, Cm, ..."""
    h = H[H[:, 0] > lo]; m = len(h)//2
    return h[:, 1:].mean(0), h[:, 1:].std(0), np.abs(h[m:, 1:].mean(0) - h[:m, 1:].mean(0))


# ---------------------------------------------------------------- the sweep
class Sweep:
    def __init__(self, design, out, level="medium", np_=None, keep=False, log=print):
        import cfd_geom
        self.design, self.out, self.level, self.np, self.keep, self.log = design, out, level, np_ or OF.cores(), keep, log
        self.shape = cfd_geom.Shape(design, level); self.h = h = self.shape.h
        self.S, self.c = h["area"]/1e6, h["mac"]/1000; self.W = h["auw"]/1000*G0; self.ref = [h["cg"]/1000, 0.0, h["wing_z"]/1000]
        self.dir = OF.folder(os.path.join(out, "cfd")); self.store = os.path.join(out, "cfd_points.json"); self.pts = {}; self.lost = []; self.done = self.total = 0; self.raw = None
        if os.path.exists(self.store):
            with open(self.store, encoding="utf-8") as f: self.pts = json.load(f)

    def speed(self, CL):
        return float(np.sqrt(2*self.W/(RHO*self.S*max(CL, 0.12))))

    def run(self, de, points, show=None):
        """points: [(alpha, V)] at the elevon deflection de -> result dicts; show: the index whose surface flow is kept for the figure"""
        import cfd_mesh
        V, T, S = (g := self.shape.grid(de))[:3]
        key = hashlib.md5(np.round(V, 4).tobytes() + json.dumps([MODEL, self.level, LAYERS, GROWTH, self.ref, self.S]).encode()).hexdigest()[:12]
        name = lambda a, v: f"{key}_{a:.3f}_{v:.3f}"; todo = [i for i, p in enumerate(points) if name(*p) not in self.pts]
        flow = os.path.join(self.dir, f"flow_{name(*points[show])}.raw") if show is not None else None; self.done += len(points) - len(todo)
        if show is not None and not os.path.exists(flow) and show not in todo: todo = sorted(todo + [show])
        if todo:
            case = os.path.join(self.dir, f"elevon_{de:+.1f}"); shutil.rmtree(case, ignore_errors=True); t0 = time.time()
            vmax = max(points[i][1] for i in todo); h1 = 0.02*min(1.0, 13.0/vmax)
            m = cfd_mesh.build(self.shape, (V, T, S), os.path.join(case, "constant", "polyMesh"), h1, GROWTH, LAYERS, log=self.log)
            self.log(f"  elevon {de:+.1f} deg: mesh {m['cells']/1e3:.0f}k cells ({m['layer_cells']/1e3:.0f}k in the boundary layer), {time.time() - t0:.0f} s", flush=True)
            pa = m["patches"]; end = 0
            for n, i in enumerate(todo):
                a, v = points[i]; t0 = time.time()
                for gentle in (False, True):                             # a point that diverges: once more from the start, with more damping
                    try: end, r = self.point(case, pa, a, v, end, fresh=end == 0 or gentle, gentle=gentle, surface=i == show); break
                    except RuntimeError as e:
                        end = 0; self.log(f"    alpha {a:5.2f}: " + ("left out, no steady solution (" + str(e).split(",")[0] + ")" if gentle else "diverged, once more with smaller steps"), flush=True)
                else: self.lost.append([de, a]); self.step(); continue
                r.update(de=de, cells=m["cells"], level=self.level); self.pts[name(a, v)] = r; self.save()
                self.step()
                if i == show: self.flow(case, flow)
                self.log(f"    alpha {a:5.2f}  V {v:4.1f} m/s  CL {r['CL']:.3f}  CD {r['CD']:.4f}  Cm {r['Cm']:+.4f}  L/D {r['CL']/r['CD']:.1f}  ({time.time() - t0:.0f} s)", flush=True)
            if not self.keep: shutil.rmtree(case, ignore_errors=True)
        del g
        if flow and os.path.exists(flow): self.raw = (flow, points[show][0])
        return [self.pts[name(*p)] for p in points if name(*p) in self.pts]

    def step(self):
        """for the progress bar of tools/pipeline.py"""
        self.done += 1
        if os.environ.get("FW_PROGRESS") == "1" and self.total: print(f"@step {min(1, self.done/self.total):.3f}", flush=True)

    def point(self, case, pa, a, v, end, fresh, gentle, surface):
        """one angle, from potential flow (fresh) or from the last one's solution -> steps so far, the result"""
        nu = self.h["nu"]/v; sol = SOLUTION.replace("p 0.3", "p 0.2").replace("U 0.7", "U 0.4").replace('".*" 0.5', '".*" 0.3') if gentle else SOLUTION
        if fresh:
            for x in os.listdir(case):
                if x.startswith("processor") or x == "postProcessing": shutil.rmtree(os.path.join(case, x))
            setup(case, a, nu, self.ref, pa, self.np); put(case, "system/fvSolution", sol); end = 0
            if self.np > 1: OF.run(case, "decomposePar", "-force")
            OF.run(case, "potentialFoam", "-initialiseUBCs", np=self.np)
            put(case, "system/fvSchemes", SCHEMES.replace("linearUpwind limited", "upwind")); control(case, START, self.ref, pa); OF.run(case, "simpleFoam", np=self.np)
            put(case, "system/fvSchemes", SCHEMES)
        else: viscosity(case, nu); turn(case, a)
        put(case, "system/fvSolution", sol)
        start = end; end += FIRST if fresh else NEXT
        while True:
            control(case, end, self.ref, pa, surface=surface); OF.run(case, "simpleFoam", np=self.np)
            F = forces(case, pa); C = {p: coeffs(r, a, self.S, self.c) for p, r in F.items()}; st = F[pa[0]][:, 0]
            H = np.c_[st, sum(C.values())]; mean, sd, dr = settle(H, end - WINDOW)
            if not np.isfinite(mean).all() or abs(mean[0]) > 5: raise RuntimeError("the forces grow without limit")
            if (dr[0] < 0.01 + 0.01*abs(mean[0]) and dr[1] < 0.02*mean[1]) or end - start >= MAXIT: break
            end += WINDOW
        w = st > end - WINDOW
        return end, dict(alpha=a, V=v, CL=mean[0], CD=mean[1], Cm=mean[2], CDp=mean[3], CDf=mean[4], sd=sd[:3].tolist(), steps=end - start,
                         settled=bool(dr[1] < 0.02*mean[1]), parts={p: c[w].mean(0).tolist() for p, c in C.items()})

    def save(self):
        os.makedirs(self.out, exist_ok=True); t = self.store + ".tmp"
        with open(t, "w", encoding="utf-8") as f: json.dump(self.pts, f, indent=1, default=float)
        os.replace(t, self.store)

    def flow(self, case, to):
        """the surface flow as one table: x y z (m), p, wall shear (3)"""
        d = os.path.join(case, "postProcessing", "s"); t = os.path.join(d, max(os.listdir(d), key=float)); q = {}
        for f in os.listdir(t): q["p" if f.startswith("p_") else "w"] = table(os.path.join(t, f))
        os.makedirs(os.path.dirname(to), exist_ok=True); np.savetxt(to, np.c_[q["p"], q["w"][:, 3:6]], fmt="%.6g")


# ---------------------------------------------------------------- polars
def curves(P):
    """smooth CL, CD, Cm over alpha through the points of one elevon setting"""
    from scipy.interpolate import PchipInterpolator
    P = sorted(P, key=lambda r: r["alpha"]); a = [r["alpha"] for r in P]
    return {k: PchipInterpolator(a, [r[k] for r in P]) for k in ("CL", "CD", "Cm")}, a[0], a[-1]


def trimmed(P0, P1, W, S, n=41):
    """the polar with Cm = 0: the elevon between (or a little beyond) the two settings at every angle; rows of dicts"""
    A, a0, a1 = curves(P0); B, b0, b1 = curves(P1); d0, d1 = P0[0]["de"], P1[0]["de"]; out = []
    for a in np.linspace(max(a0, b0), min(a1, b1), n):
        m0, m1 = float(A["Cm"](a)), float(B["Cm"](a))
        if abs(m1 - m0) < 1e-5: continue
        t = -m0/(m1 - m0)
        if not -0.6 <= t <= 1.8: continue                                 # (further out the straight line between two settings is a guess)
        f = lambda k: float((1 - t)*A[k](a) + t*B[k](a)); CL, CD = f("CL"), f("CD")
        if CL < 0.1 or CD <= 0: continue
        V = float(np.sqrt(2*W/(RHO*S*CL))); out.append(dict(alpha=float(a), de=d0 + t*(d1 - d0), CL=CL, CD=CD, LD=CL/CD, V=V, sink=V*CD/CL))
    return out


def slope(P, lo=0.1, hi=0.7):
    """dCL/dalpha per deg, dCm/dCL, straight lines over the points between the CLs lo and hi"""
    q = [r for r in P if lo <= r["CL"] <= hi] or P
    if len(q) < 2: q = P
    a, cl, cm = (np.array([r[k] for r in q]) for k in ("alpha", "CL", "Cm"))
    return float(np.polyfit(a, cl, 1)[0]), float(np.polyfit(cl, cm, 1)[0])


def study(design, out, level="medium", cls=None, np_=None, trim=True, keep=False, log=print):
    import vlm_wing as VW
    t0 = time.time(); sw = Sweep(design, out, level, np_, keep, log); h = sw.h; free = bool(h["free"]); cg = h["cg"]
    m = VW.Model(design, 12); L = m.lin(cg); cld = h["cl_design"]
    al = lambda CL, dv: 2.0 + (CL - float(L["base"]["CL"]) - dv*float(L["dd"]["CL"]))/float(L["da"]["CL"])
    log(f"CFD of {os.path.basename(design)}: OpenFOAM on {sw.np} cores, {level} mesh", flush=True)
    cls = sorted(cls or [0.12, 0.28, cld, 0.62, 0.78]); ish = int(np.argmin([abs(c - cld) for c in cls]))
    pts = lambda C, dv: [(round(al(c, dv), 3), round(sw.speed(c), 3)) for c in C]
    q = [c for c in cls if 0.2 <= c <= 0.7]; q = q if len(q) > 1 else cls; two = trim and not free; sw.total = len(cls) + (len(q) if two else 0)
    P0 = sw.run(0.0, pts(cls, 0.0), show=ish); P1 = []; de = 0.0
    if len(P0) < 2: raise SystemExit(f"cfd: only {len(P0)} of {len(cls)} angles gave a steady solution: no polar. Try the other mesh (--level coarse or medium)")
    if two:
        de = float(np.clip(m.trim(cld, cg)[2], -10, 10)); de = round(float(np.sign(de) or -1)*max(3.0, abs(de)), 1)
        P1 = sw.run(de, pts(q, float(m.el.eff(de))))
    vlm = []
    for p in P0 + P1:                                                    # the VLM at the same angle, elevon and speed
        dv = float(m.el.eff(p["de"])); X = m.state(L, p["alpha"], dv); s = m.strips(L, X, p["V"], p["de"])
        vlm.append(dict(de=p["de"], alpha=p["alpha"], CL=float(X["CL"]), CD=float(X["CDI"] + s["CDP"] + m.sc["CD_BASE"]), Cm=float(X["Cm"] + L["DCM0"] + m.dcm_el(L, p["de"], dv))))
    vt = []
    if not free:
        for c in np.arange(0.2, 0.81, 0.05):
            try: q = m.perf(float(c), cg)
            except Exception: continue
            if q["stall"] < 1: vt.append({k: float(q[k]) for k in ("CL", "CD", "LD", "V", "alpha", "de")})
    R = dict(design=design, level=level, cells=P0[0]["cells"], S=sw.S, c=sw.c, W=sw.W, cg=cg, mac=h["mac"], cl_design=cld, p0=P0, p1=P1, de1=de, vlm=vlm, vlm_trim=vt,
             lost=sw.lost, raw=sw.raw, trim=trimmed(P0, P1, sw.W, sw.S) if len(P1) > 1 else [], fin=bool(h["fin"]), vtail=sw.shape.vee is not None, winglet=bool(h["winglet"]), free=free, re=[min(p["V"] for p in P0)*sw.c/h["nu"], max(p["V"] for p in P0)*sw.c/h["nu"]], minutes=(time.time() - t0)/60)
    R["cla"], k = slope(P0); R["np"] = cg - k*h["mac"]; x, a = m.np_x(cg); R["cla_vlm"], R["np_vlm"] = float(L["da"]["CL"]), float(x)
    return R


def at(rows, CL, k):
    r = sorted(rows, key=lambda q: q["CL"]); c = [q["CL"] for q in r]
    return float(np.interp(CL, c, [q[k] for q in r])) if r and c[0] - 0.02 <= CL <= c[-1] + 0.02 else None


# ---------------------------------------------------------------- report
def figure(R, fn):
    import matplotlib; matplotlib.use("Agg")
    import plot_analysis as PA
    plt = PA.plt; fig, ax = plt.subplots(2, 2, figsize=(10.5, 7.6)); n = len(R["p0"]); v0, v1 = R["vlm"][:n], R["vlm"][n:]; lab = f"{R['de1']:+.1f}°"
    for P, V, c, l in ((R["p0"], v0, PA.C1, "elevon 0°"), (R["p1"], v1, PA.C2, "elevon " + lab)):
        if not P: continue
        g = lambda Q, k: [r[k] for r in sorted(Q, key=lambda r: r["alpha"])]
        ax[0, 0].errorbar(g(P, "alpha"), g(P, "CL"), yerr=[r["sd"][0] for r in P], color=c, marker="o", ms=5, lw=2, label="CFD, " + l); ax[0, 0].plot(g(V, "alpha"), g(V, "CL"), color=c, lw=1.2, ls="--", label="VLM, " + l)
        ax[0, 1].plot(g(P, "CD"), g(P, "CL"), color=c, marker="o", ms=5, lw=2); ax[0, 1].plot(g(V, "CD"), g(V, "CL"), color=c, lw=1.2, ls="--")
        ax[1, 0].plot(g(P, "CL"), g(P, "Cm"), color=c, marker="o", ms=5, lw=2); ax[1, 0].plot(g(V, "CL"), g(V, "Cm"), color=c, lw=1.2, ls="--")
    ax[1, 0].axhline(0, color=PA.INK2, lw=0.8)
    for a, t, x, y in ((ax[0, 0], "Lift", "angle of attack (deg)", "CL"), (ax[0, 1], "Drag polar", "CD", "CL"), (ax[1, 0], "Pitching moment about the design CG", "CL", "Cm")):
        a.set_title(t, loc="left"); a.set_xlabel(x); a.set_ylabel(y)
    ax[0, 1].set_xlim(left=0); ax[0, 0].legend(loc="upper left"); a = ax[1, 1]
    if R["trim"]:
        a.plot([r["V"] for r in R["trim"]], [r["LD"] for r in R["trim"]], color=PA.C1, lw=2, label="CFD"); a.plot([r["V"] for r in R["vlm_trim"]], [r["LD"] for r in R["vlm_trim"]], color=PA.C1, lw=1.2, ls="--", label="VLM")
        a.set_title("Trimmed L/D in 1 g flight", loc="left"); a.set_xlabel("airspeed (m/s)"); a.set_ylabel("L/D"); a.set_ylim(bottom=0); a.legend(loc="lower right")
    else:
        g = sorted(R["p0"], key=lambda r: r["CL"]); w = sorted(v0, key=lambda r: r["CL"])
        a.plot([r["CL"] for r in g], [r["CL"]/r["CD"] for r in g], color=PA.C1, marker="o", lw=2, label="CFD"); a.plot([r["CL"] for r in w], [r["CL"]/r["CD"] for r in w], color=PA.C1, lw=1.2, ls="--", label="VLM")
        a.set_title("L/D, elevon 0°", loc="left"); a.set_xlabel("CL"); a.set_ylabel("L/D"); a.legend(loc="lower right")
    fig.tight_layout(); fig.savefig(fn, dpi=130); plt.close(fig)


def flow_figure(raw, fn, alpha, shape):
    """the surface seen from above and below: pressure and skin friction along the flow"""
    import matplotlib; matplotlib.use("Agg")
    import plot_analysis as PA
    from matplotlib.colors import LinearSegmentedColormap
    plt = PA.plt; q = np.loadtxt(raw); x, y, z = (q[:, i]*1000 for i in range(3)); cp, cf = 2*q[:, 3], -2*(q[:, 4]*np.cos(np.radians(alpha)) + q[:, 6]*np.sin(np.radians(alpha)))*1000
    zm = np.zeros_like(z); yb = np.round(y/8); xb = np.round(x/12)                 # upper / lower side: against the mean height of the neighbourhood
    _, inv = np.unique(np.c_[yb, xb], axis=0, return_inverse=True); inv = inv.ravel(); hi = np.full(inv.max() + 1, -1e9); lo = -hi; np.maximum.at(hi, inv, z); np.minimum.at(lo, inv, z); zm = (hi + lo)[inv]/2
    ok = z < shape.h["wing_z"] + 0.35*shape.h["bw"] + 30 if shape.f and not shape.vee else np.ones(len(z), bool)
    div = LinearSegmentedColormap.from_list("d", ["#1c5cab", "#86b6ef", "#f0efec", "#f0a58c", "#b5371f"]); fig, ax = plt.subplots(1, 2, figsize=(13, 4.4), sharey=True)
    for a, v, cm, lim, t, l in ((ax[0], cp, div, (-1, 1), "Pressure coefficient Cp", "Cp"), (ax[1], cf, div, (-10, 10), "Skin friction (below 0: separated)", "1000 Cf")):
        for sg, m in ((1, z >= zm), (-1, z < zm)):
            m = m & ok; s = a.scatter(sg*y[m], x[m], c=np.clip(v[m], *lim), cmap=cm, vmin=lim[0], vmax=lim[1], s=9, lw=0)
        a.set_aspect("equal"); a.set_title(t, loc="left"); a.set_xlabel("lower side  |  upper side     Y (mm)"); a.grid(False); fig.colorbar(s, ax=a, shrink=0.7, label=l)
    ax[0].invert_yaxis(); ax[0].set_ylabel("X (mm)"); fig.tight_layout(); fig.savefig(fn, dpi=130); plt.close(fig)


def report(R):
    f = lambda v, s: "-" if v is None else format(v, s); n = len(R["p0"]); P, VL = R["p0"] + R["p1"], R["vlm"]; cld = R["cl_design"]
    L = [f"# CFD polars: {os.path.basename(R['design'])}", "",
         f"Navier-Stokes solution (RANS, k-omega SST with laminar-turbulent transition) of the whole aircraft with OpenFOAM: {R['cells']/1e6:.1f} million cells for one half "
         f"({R['level']} mesh), every point at the speed of 1 g flight. `make cfd`", "", "![CFD polars](cfd.png)", "", "## Result", "", "| | CFD | VLM |", "|---|---:|---:|"]
    if R["trim"]:
        b = max(R["trim"], key=lambda r: r["LD"]); s = min(R["trim"], key=lambda r: r["sink"]); vt = R["vlm_trim"]
        vb = max(vt, key=lambda r: r["LD"]) if vt else None; vs = min(vt, key=lambda r: r["V"]/r["LD"]) if vt else None
        edge = lambda r: " (end of the range)" if r in (R["trim"][0], R["trim"][-1]) else ""
        L += [f"| best trimmed L/D | {b['LD']:.1f} at CL {b['CL']:.2f}, {b['V']:.1f} m/s{edge(b)} | " + (f"{vb['LD']:.1f} at CL {vb['CL']:.2f}, {vb['V']:.1f} m/s |" if vb else "- |"),
              f"| least trimmed sink | {s['sink']:.2f} m/s at {s['V']:.1f} m/s{edge(s)} | " + (f"{vs['V']/vs['LD']:.2f} m/s at {vs['V']:.1f} m/s |" if vs else "- |"),
              f"| trimmed L/D at CL {cld:.2f} | {f(at(R['trim'], cld, 'LD'), '.1f')} | {f(at(vt, cld, 'LD'), '.1f')} |",
              f"| elevon trim there (+ down) | {f(at(R['trim'], cld, 'de'), '+.1f')}° | {f(at(vt, cld, 'de'), '+.1f')}° |",
              f"| angle of attack there | {f(at(R['trim'], cld, 'alpha'), '.1f')}° | {f(at(vt, cld, 'alpha'), '.1f')}° |"]
    sm = lambda x: 100*(x - R["cg"])/R["mac"]
    L += [f"| neutral point X | {R['np']:.1f} mm | {R['np_vlm']:.1f} mm |", f"| static margin with the design CG ({R['cg']:.1f} mm) | {sm(R['np']):.1f} % | {sm(R['np_vlm']):.1f} % |",
          f"| lift slope | {R['cla']:.4f} /deg | {R['cla_vlm']:.4f} /deg |", "", "## Points", "",
          "| elevon | alpha | V (m/s) | CL | CD | Cm | L/D | CD pressure / friction | CL VLM | CD VLM |", "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for p, v in zip(P, VL):
        L.append(f"| {p['de']:+.1f}° | {p['alpha']:.2f}° | {p['V']:.1f} | {p['CL']:.3f} ± {p['sd'][0]:.3f} | {p['CD']:.4f} ± {p['sd'][1]:.4f}{'' if p['settled'] else ' *'} | {p['Cm']:+.4f} | {p['CL']/p['CD']:.1f} | "
                 f"{p['CDp']:.4f} / {p['CDf']:.4f} | {v['CL']:.3f} | {v['CD']:.4f} |")
    if R.get("lost"): L += ["", "Left out, no steady solution: " + ", ".join(f"{a:.1f}° with the elevon at {d:+.1f}°" for d, a in R["lost"]) + "."]
    L += ["", "±: scatter over the last steps (separation bubbles do not stand quite still). *: the drag was still drifting by more than 2 %."]
    q = min(R["p0"], key=lambda p: abs(p["CL"] - cld)); L += ["", f"## Drag by part (elevon 0°, CL {q['CL']:.2f})", "", "| part | CD | share | CL |", "|---|---:|---:|---:|"]
    nm = dict(body="fuselage and tail cone", wing="wing", winglet="winglets", fin="fin", vtail="V-tail and its mount")
    for k, c in q["parts"].items(): L.append(f"| {nm[k]} | {c[1]:.4f} | {100*c[1]/q['CD']:.0f} % | {c[0]:.3f} |")
    if R.get("raw"): L += ["", "![Surface flow](cfd_flow.png)", "", f"Surface at elevon 0°, {R['raw'][1]:.1f}°. Blue friction values are separated flow: the bands on the wing are laminar separation bubbles."]
    L += ["", "## Verdict", ""]; V = []
    d = sm(R["np"]) - sm(R["np_vlm"]); V.append(f"- {'OK' if sm(R['np']) >= 3 else 'WARN'}: static margin {sm(R['np']):.1f} % in the CFD (VLM {sm(R['np_vlm']):.1f} %)" + ("" if sm(R["np"]) >= 3 else ": move the CG forward before the first flight"))
    if abs(d) > 4: V.append(f"- DIFF: the neutral points are {abs(d):.1f} % MAC apart")
    a, b = at(R["trim"], cld, "LD"), at(R["vlm_trim"], cld, "LD")
    if a and b: V.append(f"- {'OK' if abs(a/b - 1) < 0.15 else 'DIFF'}: trimmed L/D at CL {cld:.2f}: {a:.1f} (VLM {b:.1f}, {100*(a/b - 1):+.0f} %)")
    if any(not p["settled"] for p in P): V.append("- WARN: some points had not settled (*)")
    if R.get("lost"): V.append(f"- WARN: {len(R['lost'])} of {len(R['lost']) + len(P)} points had no steady solution and are left out")
    L += V + ["", "## How far to trust it", "",
              "- **Lift, moment, neutral point, and what a part or a setting changes**: this is what the CFD adds. It sees the fuselage's lift and wake, the corners between wing, fuselage and fin, and the winglets' "
              "interference, which the VLM only estimates.",
              f"- **Drag at high lift comes out too high**, and the flow separates too early. This aircraft flies at Re {1e-5*R['re'][0]:.1f} to {1e-5*R['re'][1]:.1f} x 100 000 (mean chord). On the Eppler 387 airfoil the same settings, "
              "on a mesh like the medium one, miss the wind tunnel's drag by -17 % at cl 0.57, -21 % at 0.73, +32 % at 0.91 and +110 % at 1.1 at Re 100 000, by +7, +10, +36 and +74 % at cl 0.57, 0.77, 0.97 and 1.15 at Re 200 000 "
              "(docs/cfd.md). For the wing's own profile drag, and for the stall, the VLM's airfoil polars are the better source: read a lower L/D here as a warning about corners and fuselage, not as the L/D you will fly.",
              "- **Not modelled**: motor and propeller, hinge gaps, pushrods and horns, hatch joints, print roughness, a glider's rounded tail tip.", "",
              f"*{R['minutes']:.0f} min.*" if R["minutes"] > 1 else "", ""]
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("design"); ap.add_argument("--out", default=None, help="report folder (default: output/<design>/report)")
    ap.add_argument("--level", choices=["coarse", "medium", "fine"], default="medium", help="mesh: about 0.3, 0.5 or 0.9 million cells")
    ap.add_argument("--cl", default=None, help="comma list: the lift coefficients (the VLM's) whose angles are computed; default 0.12,0.28,cl_design,0.62,0.78")
    ap.add_argument("--np", type=int, default=None, help="processes (default: the fast cores)")
    ap.add_argument("--no-trim", action="store_true", help="only elevon 0: half the time, no trimmed polar")
    ap.add_argument("--keep", action="store_true", help="keep the OpenFOAM cases (<out>/cfd/, about 1 GB each; paraFoam or ParaView opens them)")
    a = ap.parse_args(); out = a.out or os.path.join(ROOT, "output", os.path.splitext(os.path.basename(a.design))[0], "report"); os.makedirs(out, exist_ok=True)
    why = " and ".join(n for n, ok in (("OpenFOAM", OF.found()), ("Gmsh", OF.gmsh_found())) if not ok)
    if why:
        print(f"cfd: {why} not found (python tools/install_openfoam.py): skipped", file=sys.stderr)
        with open(os.path.join(out, "cfd.md"), "w", encoding="utf-8") as f: f.write(f"# CFD polars\n\nSkipped: {why} not found (`python tools/install_openfoam.py`).\n")
        return
    R = study(a.design, out, a.level, [float(x) for x in a.cl.split(",")] if a.cl else None, a.np, not a.no_trim, a.keep)
    figure(R, os.path.join(out, "cfd.png"))
    if R["raw"]:
        import cfd_geom
        flow_figure(R["raw"][0], os.path.join(out, "cfd_flow.png"), R["raw"][1], cfd_geom.Shape(a.design, a.level))
    with open(os.path.join(out, "cfd.md"), "w", encoding="utf-8") as f: f.write(report(R))
    with open(os.path.join(out, "cfd.json"), "w", encoding="utf-8") as f: json.dump(R, f, indent=1, default=float)
    print(f"CFD polars -> {os.path.join(out, 'cfd.md')}")


if __name__ == "__main__":
    main()
