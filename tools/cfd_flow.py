#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Animations (GIF) of the separated, turbulent flow at high angles of attack: a time-dependent simulation with OpenFOAM.

The polars of tools/cfd.py are steady solutions: nothing moves in them. This is a detached-eddy simulation (pimpleFoam, k-omega SST DDES): the attached
boundary layers are modelled, the large eddies of the separated flow are computed in time. Same surface, a mesh that is finer above and
behind the wing, elevons at 0, 1 g speed of the steepest angle the wing still carries the weight at. Every angle: a steady start, a few chord
lengths of flow to shake it off, then the film. Simplified: one half of the aircraft (the other is its mirror image, so left and right shed
their eddies together), fully turbulent boundary layers (no laminar bubbles), eddies smaller than a few mm are modelled.

  python3 tools/cfd_flow.py designs/wing1000_fin_motor.scad --out output/wing1000_fin_motor/report [--alpha 12,17]      # -> flow_12deg.gif ..., flow.json
"""
import argparse
import glob
import hashlib
import json
import os
import re
import shutil
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cfd as C  # noqa: E402
import openfoam as OF  # noqa: E402

STEP, WARM, FILM, FRAMES = 0.01, 5.0, 4.0, 48     # time step, run-in and film in mean chords of flow; pictures
FINE = 0.04                                       # cells above and behind the wing, in mean chords
RANS = 300                                        # steps of the steady start
MODEL = 2

# (limitedLinearV and not LUST, which damps the eddies less: on these tetrahedra LUST fills the undisturbed air with noise)
UNSTEADY = """ddtSchemes { default backward; }
gradSchemes { default Gauss linear; limited cellLimited Gauss linear 1; grad(U) cellLimited Gauss linear 1; }
divSchemes
{
    default none;
    div(phi,U) Gauss limitedLinearV 1;
    "div\\(phi,(k|omega)\\)" Gauss limitedLinear 1;
    div((nuEff*dev2(T(grad(U))))) Gauss linear;
}
laplacianSchemes { default Gauss linear limited 0.33; }
interpolationSchemes { default linear; }
snGradSchemes { default limited 0.33; }
wallDist { method meshWave; }
"""
# (the thin cells at the trailing edges are crossed 40 times in a step: without "consistent" (SIMPLEC) the solution blows up there)
PIMPLE = """solvers
{
    "(p|Phi)" { solver GAMG; smoother GaussSeidel; tolerance 1e-7; relTol 0.02; maxIter 30; }
    "(pFinal|pcorr.*)" { solver GAMG; smoother GaussSeidel; tolerance 1e-7; relTol 0.01; maxIter 30; }
    "(U|k|omega).*" { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol 0.05; maxIter 10; }
}
PIMPLE { consistent yes; nOuterCorrectors 2; nCorrectors 1; nNonOrthogonalCorrectors 1; }
relaxationFactors { equations { ".*" 0.9; } }
"""


def controls(case, end, dt, every, ref, patches, planes, stop=1):
    """controlDict of the time-dependent part; stop: the number of the last step, which is kept; planes: y of the sections that are filmed"""
    c = " ".join(f"{x:.9g}" for x in ref)
    f = "".join(f"    f_{p} {{ type forces; libs (forces); writeControl timeStep; writeInterval 2; patches ({p}); rho rhoInf; rhoInf 1; CofR ({c}); log false; }}\n" for p in patches)
    if every:
        cut = "".join(f"            y{i} {{ type cuttingPlane; planeType pointAndNormal; pointAndNormalDict {{ point (0 {y:.6g} 0); normal (0 1 0); }} interpolate true; }}\n" for i, y in enumerate(planes))
        vtk = "surfaceFormat vtk; formatOptions { vtk { legacy true; format ascii; precision 5; } }"
        f += (f"    vort {{ type vorticity; libs (fieldFunctionObjects); executeControl timeStep; executeInterval {every}; writeControl none; log false; }}\n"
              f"    q {{ type Q; libs (fieldFunctionObjects); executeControl timeStep; executeInterval {every}; writeControl none; log false; }}\n"
              f"    cut {{ type surfaces; libs (sampling); writeControl timeStep; writeInterval {every}; {vtk} fields (U vorticity); surfaces {{\n{cut}        }} }}\n"
              f"    iso {{ type surfaces; libs (sampling); writeControl timeStep; writeInterval {every}; {vtk} fields (U);\n"
              f"        surfaces {{ eddies {{ type isoSurfaceTopo; isoField Q; isoValue QISO; interpolate true; }} }} }}\n")
    C.put(case, "system/controlDict", "application pimpleFoam;\nstartFrom latestTime;\nstartTime 0;\nstopAt endTime;\n"
          f"endTime {end:.9g};\ndeltaT {dt:.9g};\nwriteControl timeStep;\nwriteInterval {stop};\npurgeWrite 1;\nwriteFormat binary;\ntimePrecision 9;\nrunTimeModifiable false;\nfunctions\n{{\n{f}}}\n")


def read_vtk(fn):
    """points, triangles and point data of a legacy ASCII VTK surface"""
    with open(fn, encoding="utf-8") as f: t = f.read()
    def block(key, per):
        m = re.search(key, t); n = int(m.group(1)); return np.array(t[m.end():].split(None, n*per)[:n*per], float).reshape(n, per)
    P = block(r"POINTS (\d+) \w+\n", 3); D = {}
    m = re.search(r"POLYGONS (\d+) (\d+)\n", t)
    if not m or not len(P): return np.zeros((0, 3)), np.zeros((0, 3), int), {}
    v = np.array(t[m.end():].split(None, int(m.group(2)))[:int(m.group(2))], int); T = []; i = 0
    while i < len(v):
        k = v[i]; c = v[i + 1:i + 1 + k]; i += k + 1
        T += [(c[0], c[j], c[j + 1]) for j in range(1, k - 1)]
    for m in re.finditer(r"\n(\w+) (\d) (\d+) \w+\n", t):
        if int(m.group(3)) == len(P): n = int(m.group(2)); D[m.group(1)] = np.array(t[m.end():].split(None, n*len(P))[:n*len(P)], float).reshape(len(P), n)
    return P, np.array(T, int).reshape(-1, 3), D


# ---------------------------------------------------------------- pictures
def view(P, c, az=-128.0, el=32.0):
    """parallel projection: picture x, y and depth (towards the eye)"""
    a, e = np.radians(az), np.radians(el); P = P - c
    r = np.array([-np.sin(a), np.cos(a), 0]); n = np.array([np.cos(a)*np.cos(e), np.sin(a)*np.cos(e), np.sin(e)]); u = np.cross(n, r)
    return P @ r, P @ u, P @ n, n


def frame(job):
    """one picture -> PNG"""
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    from matplotlib.colors import LinearSegmentedColormap
    import plot_analysis as PA
    eddies, cuts, skin, out, tx, box, V = job; S, ST = skin; mir = np.array([1, -1, 1.0]); light = np.array([-0.35, -0.3, 0.88])
    P, T, D = read_vtk(eddies); P = P*1000; fig = plt.figure(figsize=(9.2, 8.6), dpi=92); ax = fig.add_axes([0.0, 0.42, 1.0, 0.53]); ax.set_axis_off()
    warm = LinearSegmentedColormap.from_list("w", ["#1c5cab", "#5d9ae0", "#e9edf2", "#f0a58c", "#b5371f"]); c = np.array([box["xm"], 0, box["zm"]]); Q, K, Z = [], [], []
    def put(X, t, col):                                                    # (eddies only where the cells are fine: outside them it is noise)
        for s in (1, -1):
            Y = X*mir if s < 0 else X; n = np.cross(Y[t[:, 1]] - Y[t[:, 0]], Y[t[:, 2]] - Y[t[:, 0]]); n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
            x, y, z, _ = view(Y, c); Q.append(np.stack([x[t], y[t]], axis=2)); Z.append(z[t].mean(1)); K.append(np.clip(col*(0.55 + 0.45*np.abs(n @ light))[:, None], 0, 1))
    put(S, ST, np.array([0.80, 0.82, 0.85]))
    if len(T):
        u = D["U"][T, 0].mean(1); q = P[T].mean(1); x0, x1, y1, z, hz = box["fine"]; m = (q[:, 0] > x0) & (q[:, 0] < x1) & (q[:, 1] < y1) & (np.abs(q[:, 2] - z) < hz); put(P, T[m], warm(np.clip((u[m] + 0.4)/1.8, 0, 1))[:, :3])
    Q, Z, K = np.concatenate(Q), np.concatenate(Z), np.concatenate(K); o = np.argsort(Z); ax.add_collection(PolyCollection(Q[o], facecolors=K[o], edgecolors=K[o], linewidths=0.2))
    ax.set_xlim(*box["px"]); ax.set_ylim(*box["py"]); ax.set_aspect("equal")
    fig.text(0.03, 0.965, tx["title"], fontsize=13, weight="bold", color=PA.INK); fig.text(0.03, 0.955, tx["sub"], fontsize=9, color=PA.INK2, va="top")
    for i, (fn, at) in enumerate(zip(cuts, tx["cuts"])):
        a = fig.add_axes([0.03 + 0.32*i, 0.10, 0.31, 0.26]); P, T, D = read_vtk(fn); x, z = P[:, 0]*1000, P[:, 2]*1000; w = np.linalg.norm(D["U"], axis=1); b = box["cut"][i]
        t = T[(x[T].max(1) > b[0]) & (x[T].min(1) < b[1]) & (z[T].max(1) > b[2]) & (z[T].min(1) < b[3])]
        im = a.tripcolor(x, z, t, w, cmap=warm, vmin=0, vmax=2, shading="gouraud", rasterized=True); a.set_xlim(b[0], b[1]); a.set_ylim(b[2], b[3]); a.set_aspect("equal"); a.set_xticks([]); a.set_yticks([])
        a.set_facecolor("#55585e"); a.set_title(at, fontsize=9, loc="left", color=PA.INK2)
        for s in a.spines.values(): s.set_visible(False)
    cb = fig.colorbar(im, cax=fig.add_axes([0.35, 0.06, 0.3, 0.014]), orientation="horizontal"); cb.set_ticks([0, 0.5, 1, 1.5, 2]); cb.set_label("speed / airspeed in the sections", fontsize=8, color=PA.INK2); cb.ax.tick_params(labelsize=8)
    fig.savefig(out); plt.close(fig); return out


def gif(pngs, fn, ms=70):
    """the pictures as one GIF with a common palette"""
    from PIL import Image
    im = [Image.open(p).convert("RGB") for p in pngs]; w = Image.new("RGB", (im[0].width, im[0].height*3))
    for i, k in enumerate((0, len(im)//2, len(im) - 1)): w.paste(im[k], (0, i*im[0].height))
    pal = w.quantize(160, method=Image.Quantize.MEDIANCUT); q = [x.quantize(palette=pal, dither=Image.Dither.NONE) for x in im]
    q[0].save(fn, save_all=True, append_images=q[1:], duration=ms, loop=0, optimize=False)


def film(case, out, a, V, h, skin, planes, c, cl, fine):
    """the sampled surfaces of a run -> GIF"""
    key = lambda p: float(os.path.basename(p)); d = os.path.join(case, "postProcessing"); ts = sorted(glob.glob(os.path.join(d, "iso", "*")), key=key)[-FRAMES:]; S = skin[0]
    box = dict(fine=fine, xm=S[:, 0].mean(), zm=S[:, 2].mean(), cut=[])
    B = np.concatenate([S, S + [800*c, 0, 300*c]]); x, y, _, _ = view(np.concatenate([B, B*[1, -1, 1]]), np.array([box["xm"], 0, box["zm"]]))
    box["px"], box["py"] = (x.min() - 10, x.max() + 10), (y.min() - 10, y.max() + 10); name = []
    for y in planes:
        m = np.abs(S[:, 1] - y*1000) < 0.03*h["span"]; x0, x1 = S[m, 0].min(), S[m, 0].max(); zc = S[m, 2].mean(); L = x1 - x0; box["cut"].append((x0 - 0.3*L, x1 + 1.1*L, zc - 0.75*L, zc + 1.25*L)); name.append(f"section at {100*y*2000/h['span']:.0f} % of the half span")
    tx = dict(title=f"{a:.0f}° angle of attack, {V:.1f} m/s", cuts=name, sub=f"eddies of the separated flow; blue: coming back, red: faster than the aircraft\n{FILM*c/V*1000:.0f} ms of flight in {FRAMES*0.07:.1f} s · mean CL {cl[0]:.2f}, CD {cl[1]:.2f}")
    tmp = os.path.join(case, "png"); shutil.rmtree(tmp, ignore_errors=True); os.makedirs(tmp)
    jobs = [(os.path.join(t, "eddies.vtk"), [os.path.join(d, "cut", os.path.basename(t), f"y{i}.vtk") for i in range(len(planes))], skin, os.path.join(tmp, f"{i:03d}.png"), tx, box, V) for i, t in enumerate(ts)]
    with ProcessPoolExecutor(min(8, OF.cores() if OF.cores() > 1 else 2)) as ex: pngs = list(ex.map(frame, jobs))
    gif(pngs, out); shutil.copyfile(pngs[len(pngs)//2], out[:-4] + ".png")


def angles(m, L, cg):
    """the two angles worth filming (deg): 4 and 9 deg beyond the VLM's stall (at the stall itself the flow in this simulation is still attached)"""
    cl = 0.5
    def stall(x):
        if not m.free: return m.perf(x, cg)["stall"]
        X = m.state(L, 2.0 + (x - float(L["base"]["CL"]))/float(L["da"]["CL"]), 0.0); return float(np.max(X["strip_cl"]/m.strips(L, X, m.V(x), 0.0)["clmax"]))
    for x in np.arange(0.5, 1.3, 0.02):
        try: ok = stall(float(x)) < 1
        except Exception: ok = False
        if not ok: break
        cl = float(x)
    a = 2.0 + (cl - float(L["base"]["CL"]))/float(L["da"]["CL"]); return [float(round(a + 4)), float(round(a + 9))], cl


def simulate(design, out, alphas=None, level="coarse", np_=None, keep=False, log=print):
    import cfd_mesh
    import vlm_wing as VW
    sw = C.Sweep(design, out, level, np_, keep, log); h = sw.h; m = VW.Model(design, 12); auto, cl = angles(m, m.lin(h["cg"]), h["cg"]); alphas = alphas or auto
    V = sw.speed(cl); nu = h["nu"]/V; c = sw.c; case = os.path.join(sw.dir, "flow"); res = []
    store = os.path.join(out, "flow.json"); old = {}
    if os.path.exists(store):
        with open(store, encoding="utf-8") as f: old = {r["alpha"]: r for r in json.load(f)["runs"] if r.get("key") == key and os.path.exists(os.path.join(out, r["gif"]))}
    X, T, S = sw.shape.grid(0.0)[:3]; key = hashlib.md5(np.round(X, 4).tobytes() + json.dumps([MODEL, level, STEP, WARM, FILM, FRAMES, sw.ref, round(V, 3)]).encode()).hexdigest()[:12]; planes = [f*h["span"]/2000 for f in (0.25, 0.5, 0.75)]; dt = STEP*c; every = max(1, round(FILM/STEP/FRAMES)); t0 = time.time()
    mesh = fine = None; sw.total = 3*len(alphas)
    for n, a in enumerate(alphas):
        fn = os.path.join(out, f"flow_{a:.0f}deg.gif")
        if a in old: res.append(old[a]); sw.total -= 3; continue
        if mesh is None:                                                  # finer above and behind the wing (the first quarter of the box's length)
            shutil.rmtree(case, ignore_errors=True); mac = h["mac"]; x0 = float(np.median(X[:, 0])) - 0.3*mac; L4 = 4*(X[:, 0].max() + 0.9*mac - x0)
            hz = (0.18 + 0.6*np.tan(np.radians(max(alphas))))*mac; fine = (x0, x0 + L4/4, 1.03*X[:, 1].max(), float(np.median(X[:, 2])) - 0.08*mac + hz, hz)      # (the separated flow rises from the wing at the angle of attack)
            mesh = cfd_mesh.build(sw.shape, (X, T, S), os.path.join(case, "constant", "polyMesh"), 0.02*min(1.0, 13.0/V), C.GROWTH, C.LAYERS, far=8.0,
                                  wake=(x0, x0 + L4, *fine[2:], FINE*mac), log=log)
            log(f"flow films of {os.path.basename(design)}: {mesh['cells']/1e3:.0f}k cells, {V:.1f} m/s, {len(alphas) - len(res)} angles", flush=True)
        t1 = time.time(); pa = mesh["patches"]
        for x in os.listdir(case):
            if x.startswith("processor") or x == "postProcessing": shutil.rmtree(os.path.join(case, x))
        C.setup(case, a, nu, sw.ref, pa, sw.np); flat = lambda: C.SCHEMES.replace("linearUpwind limited", "upwind")
        C.put(case, "constant/turbulenceProperties", "simulationType RAS;\nRAS { RASModel kOmegaSST; turbulence on; printCoeffs off; }\n")
        C.put(case, "system/fvSchemes", flat()); C.control(case, RANS, sw.ref, pa)
        if sw.np > 1: OF.run(case, "decomposePar", "-force")
        OF.run(case, "potentialFoam", "-initialiseUBCs", np=sw.np); OF.run(case, "simpleFoam", np=sw.np)
        sw.step(); shutil.rmtree(os.path.join(case, "postProcessing"), ignore_errors=True)
        C.put(case, "constant/turbulenceProperties", "simulationType LES;\nLES { LESModel kOmegaSSTDDES; turbulence on; printCoeffs off; delta maxDeltaxyz; maxDeltaxyzCoeffs { deltaCoeff 1; } }\n")
        C.put(case, "system/fvSolution", PIMPLE)
        start = float(RANS); t_w, t_f = start + WARM*c, start + (WARM + FILM)*c
        controls(case, t_w, dt, 0, sw.ref, pa, planes, RANS + round(WARM/STEP))
        C.put(case, "system/fvSchemes", UNSTEADY); OF.run(case, "pimpleFoam", np=sw.np, log="log.warm"); H = C.forces(case, pa, whole=False)[pa[0]]
        if not np.isfinite(H).all() or np.abs(H[:, 1:4]).max() > 100: raise RuntimeError("the forces grow without limit")
        d0 = os.path.join(case, "processor0") if sw.np > 1 else case
        if max(float(x) for x in os.listdir(d0) if re.fullmatch(r"[\d.]+", x)) < t_w - dt: raise RuntimeError("the run-in did not write its last step")
        sw.step()
        controls(case, t_f, dt, every, sw.ref, pa, planes, RANS + round((WARM + FILM)/STEP)); p = os.path.join(case, "system", "controlDict")
        with open(p, encoding="utf-8") as f: s = f.read()
        with open(p, "w", encoding="utf-8") as f: f.write(s.replace("QISO", f"{QISO/c**2:.6g}"))
        OF.run(case, "pimpleFoam", np=sw.np, log="log.film")
        F = C.forces(case, pa, whole=False); H = sum(C.coeffs(r, a, sw.S, c)[:, :3] for r in F.values()); tt = F[pa[0]][:, 0]; w = tt > t_w
        r = dict(key=key, alpha=a, V=V, CL=float(H[w, 0].mean()), CD=float(H[w, 1].mean()), Cm=float(H[w, 2].mean()), sdCL=float(H[w, 0].std()), cells=mesh["cells"], gif=os.path.basename(fn), ms=FILM*c/V*1000)
        film(case, fn, a, V, h, (X, T), planes, c, (r["CL"], r["CD"]), fine); res.append(r); sw.step()
        with open(store, "w", encoding="utf-8") as f: json.dump(dict(model=MODEL, design=design, runs=sorted({**old, **{q["alpha"]: q for q in res}}.values(), key=lambda q: q["alpha"])), f, indent=1)
        log(f"    alpha {a:5.1f}  CL {r['CL']:.3f} ± {r['sdCL']:.3f}  CD {r['CD']:.4f}  ({time.time() - t1:.0f} s) -> {os.path.basename(fn)}", flush=True)
    if not keep: shutil.rmtree(case, ignore_errors=True)
    return res


QISO = 4.0                                        # the eddies' surface: Q (c/V)^2


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("design"); ap.add_argument("--out", default=None); ap.add_argument("--alpha", default=None, help="comma list (deg); default: 4 and 9 deg beyond the stall")
    ap.add_argument("--level", choices=["coarse", "medium"], default="coarse"); ap.add_argument("--np", type=int, default=None); ap.add_argument("--keep", action="store_true")
    a = ap.parse_args(); out = a.out or os.path.join(C.ROOT, "output", os.path.splitext(os.path.basename(a.design))[0], "report"); os.makedirs(out, exist_ok=True)
    if not (OF.found() and OF.gmsh_found()): return print(f"flow films: {OF.HOW}: skipped", file=sys.stderr)
    simulate(a.design, out, [float(x) for x in a.alpha.split(",")] if a.alpha else None, a.level, a.np, a.keep)


if __name__ == "__main__":
    main()
