#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Service loads and conditions: vibration (propeller vs the structure's modes), belly landing, hand launch, the motor
mount, heat.

  1  Resonance (powered designs). The wing's modes (the aeroelastic model of tools/aeroelastic.py in vacuo: symmetric
     and antisymmetric, with the rigid-body freedoms) and the motor on its tail cone (a cantilever of the cone's ribbed
     double wall, the motor + prop at its end) against the propeller's excitation: once per revolution (residual
     imbalance) and the blade passing (2 per revolution), over the rpm from loiter to full throttle (propulsion.json:
     the design's own setup and the recommended one). A mode within +-10 % of an order over the cruise / loiter rpm
     is flagged: a dwell there shakes the airframe (servo wear, the elevon hinges, the IMU of the flight controller).
  2  Belly landing. The fuselage stops, the wing's own mass loads the wing (no lift): the FEM half wing (models A and
     B as tools/fem_wing.py) with the inertia of its structure, rods, elevons and winglets at load factor n: the n
     the wing carries at the ultimate (rods / shell / root glue), and the sink speed that gives at a stopping distance
     of --land-stop mm (grass, the belly's crush): n = 1 + v^2 / (2 g d).
  3  Hand launch. A throw accelerates the aircraft forward at --launch-g; the wing's mass loads it aft (chordwise
     bending of the rods and the shell): the acceleration the wing carries.
  4  Motor mount. Static thrust and torque (propulsion.json), the gyroscopic moment of the prop in a pitch / yaw rate,
     the residual imbalance, and the motor's weight in a belly landing on the tail cone (its base section, the ribbed
     double wall, LW-PLA printed standing on its end: axial stresses across the layers).
  5  Heat. LW-PLA and TPU soften well below their glass transition (PLA ~ 55-60 C): stiffness and strength retention
     (ASSUMED, typical DMA of PLA) at 40 and 50 C. Flutter re-run with the soft shell and hinges; the structural load
     factors scaled where printed parts govern.

Writes output/<design>/report/service.md (+ service_*.png, service.json).

usage: .venv/bin/python tools/service_loads.py designs/wing1860_fin_motor.scad [--land-stop 10 --launch-g 4]
"""
import argparse, json, math, os, re, sys
import numpy as np
from shapely.geometry import Polygon

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fem_wing as F                                          # noqa: E402
import vlm_wing as VW                                         # noqa: E402
import aeroelastic as AE                                      # noqa: E402

ROOT = F.ROOT; MAT = F.MAT; G0 = 9.81
PAL = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
# retention of stiffness / strength (ASSUMED: PLA-family DMA, LW-PLA alike; TPU 95A)
HEAT = [(23, 1.0, 1.0, 1.0), (40, 0.85, 0.8, 0.8), (50, 0.55, 0.55, 0.65)]

EXPORT = r"""
include <@DESIGN@>
part = "none";
echo(str("SVJSON ", [motor ? 1 : 0, tail_x, CONE_X1, CONE_X2, cone_d, cone_wall, body_lw, motor ? motor_mass : 0,
  motor ? motor_bolts : [0, 0], motor ? motor_bolt_d : 0,
  [for (k = [0:4]) let(X = tail_x + 2 + (CONE_X1 - tail_x - 2)*k/4) [X, cone_ring(X), cone_cav(X)]]]));
"""


def style(ax):
    ax.grid(alpha=.25); ax.spines[["top", "right"]].set_visible(False)


def export_cone(design):
    scad = os.path.join(AE.TMP, re.sub(r"\W", "_", design) + "_sv.scad"); echo = scad[:-5] + ".echo"
    open(scad, "w").write(EXPORT.replace("@DESIGN@", os.path.join(ROOT, design)))
    m = re.search(r"SVJSON (\[.*\])\"", AE.engine(scad, echo))
    if not m:
        return None
    v = json.loads(m.group(1))
    return dict(motor=v[0], tail_x=v[1], X1=v[2], X2=v[3], cone_d=v[4], cone_wall=v[5], lw=v[6], m_motor=v[7], bolts=v[8], bolt_d=v[9],
                rings=v[10])


def cone_section(ring, cav, lw):
    """the cone's ribbed double wall as two thin-walled rings (ribs ignored): I about the horizontal axis, J, c, Ae"""
    o = F.thin_wall(ring, lw); i = F.thin_wall(cav, lw)
    yc = (o["A"]*o["yc"] + i["A"]*i["yc"])/(o["A"] + i["A"])
    I = o["Iz"] + o["A"]*(o["yc"] - yc)**2 + i["Iz"] + i["A"]*(i["yc"] - yc)**2
    Iy = o["Iy"] + i["Iy"]
    return dict(A=o["A"] + i["A"], I=I, Iy=Iy, c=max(p[1] for p in ring) - yc, cx=max(abs(p[0]) for p in ring), Ae=o["Ae"], Ae_i=i["Ae"],
                J=o["J"] + i["J"])


# ---------------------------------------------------------------- 1 modes
def wing_modes(D, m, surfs, hs, a, rods, nm=30):
    out = []
    for mode in ("sym", "anti"):
        mdl = AE.Aeroelastic(D, m, surfs, hs, a, mode=mode, rods=rods)
        w, Phi = mdl.modes(nm)
        for j, wj in enumerate(w):
            f = wj/(2*math.pi)
            if f > 0.5:
                out.append(dict(f=f, name=AE.mode_name(mdl.classify(Phi[:, j])), sym=mode))
    return sorted(out, key=lambda r: r["f"])


# ---------------------------------------------------------------- 2/3 inertia load cases on the wing
def inertia_case(D, a, dof):
    """unit inertia load (1 g) of the wing's own mass in -FY (belly landing) or -FZ... returns the ultimate load factor
    (rods on model B, shell / root glue on model A) and what governs"""
    sc = D.sc; s = D.s; ds = np.gradient(s)
    rods = AE.rods_of(D)
    loads = []
    for k in range(len(s)):
        f = -G0*D.m_lin[k]*ds[k]
        if dof == "FY":
            xm = D.st[k]["xle"] + 0.45*D.st[k]["c"]
            loads += [(f"S{k}", "FY", f), (f"S{k}", "MX", (xm - D.xax[k])*f)]
        else:                                                 # aft: GZ = -x, so an aft load is -FZ
            loads.append((f"S{k}", "FZ", f))
    loads.append((f"S{len(s) - 1}", dof, -G0*D.tip_mass))
    for (do, di), end, tag in ((rods[0], sc["main_end"], "M"), (rods[1], sc["rear_end"], "R")):
        gpm = MAT["cfrp"]["rho"]*F.rod_sec(do, di)["A"]
        for k in range(len(s)):
            if s[k] <= end + 1e-6:
                loads.append((f"{tag}{k}", dof, -G0*gpm*ds[k]/1000))
    res = {}
    for shell_k in (1.0, 0.1):
        mdl, rr = F.wing_model(D, rods[0], rods[1], sc["main_end"], sc["rear_end"], shell_k, (), extra={"I1": loads})
        res[shell_k] = F.wing_results(D, mdl, rr, "I1", shell_k)
    A, B = res[1.0], res[0.1]
    comp = [("main rod", F.rod_ratio(B, "M", 1)), ("rear rod", F.rod_ratio(B, "R", 1)),
            ("shell, tension across the layers", float(A["sig_shell"].max()/MAT["lwpla"]["st_z"])),
            ("root face glue joint", float(A["sig_shell"][0]/MAT["glue_lw"]["st"])),
            ("shell shear (torsion)", float(A["tau_shell"].max()/MAT["lwpla"]["tau"]))]
    g = max(comp, key=lambda c: c[1])
    return dict(n_ult=1/max(g[1], 1e-9), gov=g[0], comp=comp, tip=abs(A["tip_dy"] if dof == "FY" else A["tip_dz"]))


# ---------------------------------------------------------------- report
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design"); ap.add_argument("--out", default=None)
    ap.add_argument("--nlim", type=float, default=5.0); ap.add_argument("--nneg", type=float, default=2.5)
    ap.add_argument("--sf", type=float, default=1.5); ap.add_argument("--vd", type=float, default=25.0)
    ap.add_argument("--clmin", type=float, default=-0.35)
    ap.add_argument("--servo-torque", type=float, default=0.2); ap.add_argument("--servo-deg", type=float, default=3.0)
    ap.add_argument("--zeta-s", type=float, default=0.01); ap.add_argument("--margin", type=float, default=1.2)
    ap.add_argument("--land-stop", type=float, default=10.0, help="stopping distance of a belly landing (mm, ASSUMED: grass + crush)")
    ap.add_argument("--launch-g", type=float, default=4.0, help="forward acceleration of a hand launch (g, ASSUMED)")
    ap.add_argument("--imbalance", type=float, default=0.5, help="residual prop imbalance (g mm, ASSUMED: a folding prop)")
    ap.add_argument("--body-rate", type=float, default=4.0, help="pitch / yaw rate for the gyroscopic moment (rad/s)")
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    import design_io; design_io.need_controls(a.design)  # noqa: E702
    name = os.path.splitext(os.path.basename(a.design))[0]
    a.out = a.out or os.path.join(ROOT, "output", name, "report"); os.makedirs(a.out, exist_ok=True)
    rep = os.path.join(ROOT, "output", name, "report")
    D = F.Design(a.design, argparse.Namespace(**dict(vars(a), out=rep))); sc = D.sc
    m = VW.Model(a.design, 12, 40)
    AEx = AE.export_ae(a.design)
    mk_surfs = lambda: [AE.Surface(D, AEx, "el", a)] + ([AE.Surface(D, AEx, "fp", a)] if sc.get("flaperon") else [])
    surfs = mk_surfs()
    hs = {S.surf: sorted(S.hs) for S in surfs}
    rods = AE.rods_of(D)
    cone = export_cone(a.design)
    pj = os.path.join(rep, "propulsion.json")
    prop = json.load(open(pj)) if os.path.exists(pj) else None
    powered = bool(cone and cone["motor"]) and prop is not None
    print(f"{name}: modes ...", flush=True)
    modes = wing_modes(D, m, surfs, hs, a, rods)
    # ---- motor on the tail cone
    MM = None
    if cone and cone["motor"]:
        r0 = cone["rings"][0]; sec0 = cone_section(r0[1], r0[2], cone["lw"])
        r4 = cone["rings"][-1]; sec4 = cone_section(r4[1], r4[2], cone["lw"])
        L = cone["X2"] - r0[0] + 15.0                                   # to the motor's centre of mass (~15 mm aft of the firewall)
        # cantilever with a varying section: flexibility from the five sections
        Xs = np.array([r[0] for r in cone["rings"]] + [cone["X2"] + 15.0])
        secs = [cone_section(r[1], r[2], cone["lw"]) for r in cone["rings"]] + [sec4]
        x = np.linspace(Xs[0], Xs[-1], 60); EI = MAT["lwpla"]["E"]*np.interp(x, Xs, [s_["I"] for s_ in secs])
        flex = np.trapezoid((Xs[-1] - x)**2/EI, x)                    # mm / N
        mtot = (cone["m_motor"])/1000
        f_mm = math.sqrt(1/(flex/1000)/mtot)/(2*math.pi)              # N/m
        MM = dict(L=L, sec0=sec0, sec4=sec4, f=f_mm, k=1/flex, m=cone["m_motor"])
    # ---- excitation
    setups = []
    if powered:
        for tag, key in (("design's own", "own"), ("recommended", "best")):
            r = prop.get(key)
            if not r: continue
            lo = r.get("rpm_loiter") or 0.4*r["rpm0"]; cr = r.get("rpm_cruise") or 0.5*r["rpm0"]
            if setups and abs(setups[0]["rpm0"] - r["rpm0"]) < 1 and setups[0]["prop"] == r["prop"]:
                continue
            setups.append(dict(tag=tag, motor=r["motor"], prop=r["prop"], rpm0=r["rpm0"], lo=lo, cr=cr, T0=r["T0"], P0=r["P0"],
                               d_in=r["d_in"], m_prop=r.get("m_prop") or 1.5 + 0.22*r["d_in"]**2*0.4))
    hits = []
    # the airframe's global modes (energy mostly in wing bending / torsion: the lowest four per symmetry) and the motor
    # mount; the control surfaces' own modes on their hinges are listed apart (the TPU hinges damp them)
    glob = []
    for sym in ("sym", "anti"):
        glob += [md for md in modes if md["sym"] == sym and md["name"].split(" ")[0] in ("bending", "torsion")][:4]
    glob = sorted(glob, key=lambda r: r["f"])
    local = [md for md in modes if md not in glob and md["name"].split(" ")[0] in ("elevon", "flaperon")]
    allm = glob + ([dict(f=MM["f"], name="motor on the tail cone", sym="mount")] if MM else [])
    for su in setups:
        for md in allm:
            for order in (1, 2):
                rpm_hit = md["f"]*60/order
                if 0.9*su["lo"] <= rpm_hit <= 1.1*su["rpm0"]:
                    dwell = abs(rpm_hit - su["cr"])/su["cr"] < 0.07 or abs(rpm_hit - su["lo"])/su["lo"] < 0.07
                    hits.append(dict(setup=su["tag"], mode=md["name"], sym=md["sym"], f=md["f"], order=order, rpm=rpm_hit, dwell=dwell))
    # ---- belly landing, hand launch
    print("  belly landing, hand launch ...", flush=True)
    BL = inertia_case(D, a, "FY"); HL = inertia_case(D, a, "FZ")
    d = a.land_stop/1000
    n_land = BL["n_ult"]/a.sf
    v_sink = math.sqrt(max(0.0, 2*G0*d*(n_land - 1)))
    # ---- motor mount loads
    MT = []
    if MM:
        for su in setups:
            w = su["rpm0"]*2*math.pi/60
            Q = 0.80*su["P0"]/max(w, 1)                                  # shaft torque, N m (motor efficiency ~0.8)
            R = su["d_in"]*0.0254/2; Ip = su["m_prop"]/1000*R*R/3     # prop polar inertia (2 blades as rods)
            Mg = Ip*w*a.body_rate*1000                                  # N mm
            Fimb = a.imbalance*1e-6*w*w                                 # N
            Mw = cone["m_motor"]/1000*G0*n_land*MM["L"]                 # N mm: the motor's weight in a belly landing
            s0 = MM["sec0"]
            sig_b = (Mw + Mg)*s0["c"]/s0["I"]
            tau = Q*1000/(2*(s0["Ae"] + s0["Ae_i"])*cone["lw"])
            sig_t = su["T0"]/s0["A"]
            rb = min(cone["bolts"])/2 if cone["bolts"] else 8.0
            bolt = Q*1000/(4*rb)                                        # N per screw (4 screws)
            MT.append(dict(setup=su["tag"], Q=Q, Mg=Mg, Fimb=Fimb, Mw=Mw, sig_b=sig_b, tau=tau, sig_t=sig_t, bolt=bolt,
                           u=max((sig_b + sig_t)/MAT["lwpla"]["st_z"], tau/MAT["lwpla"]["tau"])))
    # ---- heat
    print("  heat ...", flush=True)
    fj = os.path.join(rep, "fem.json"); fem = json.load(open(fj)) if os.path.exists(fj) else None
    Vs = np.arange(2.0, 2*a.vd + 0.01, 1.0)
    HT = []
    E_tpu0 = MAT["tpu"]["E"]
    try:
        for T, e, st, et in HEAT:
            MAT["tpu"]["E"] = E_tpu0*et
            sf_ = mk_surfs()
            row = dict(T=T, E=e, st=st)
            for mode in ("sym", "anti"):
                mdl = AE.Aeroelastic(D, m, sf_, hs, a, mode=mode, rods=rods, shell_k=e)
                f0, names, res = AE.pk(mdl, Vs)
                fc = AE.first_crossing(Vs, res, names, a.zeta_s)
                row[mode] = fc[0] if fc else float("inf")
            if fem:
                prt = lambda g: any(k in g for k in ("shell", "glue", "joiner", "skin"))
                row["n_pos"] = fem["n_pos"]*(st if prt(fem["gov_pos"]) else 1.0)
                row["n_neg"] = fem["n_neg"]*(st if prt(fem["gov_neg"]) else 1.0)
                row["wrinkle"] = [x*e for x in fem["wrinkle"]]
            HT.append(row)
            print(f"  {T} C: flutter {row['sym']:.0f} / {row['anti']:.0f} m/s", flush=True)
    finally:
        MAT["tpu"]["E"] = E_tpu0
    write(a, D, glob, local, MM, setups, hits, BL, HL, n_land, v_sink, MT, HT, fem, cone)


def write(a, D, modes, local, MM, setups, hits, BL, HL, n_land, v_sink, MT, HT, fem, cone):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    sc = D.sc; name = D.name; out = a.out; vreq = a.margin*a.vd
    if setups:
        fig, ax = plt.subplots(figsize=(8.5, 5))
        rmax = 1.15*max(s["rpm0"] for s in setups)
        r = np.linspace(0, rmax, 50)
        fmax = 2*rmax/60*1.1
        for md in modes:
            if md["f"] < fmax:
                ax.axhline(md["f"], color="#b8c1cc", lw=1)
                ax.text(rmax, md["f"], f"{md['name']} ({md['sym']}) ", ha="right", va="bottom", fontsize=6.5, color="#66727f")
        if MM and MM["f"] < fmax:
            ax.axhline(MM["f"], color=PAL[3], lw=2, label=f"motor on the tail cone {MM['f']:.0f} Hz")
        for i, su in enumerate(setups[:2]):
            ax.axvspan(su["lo"], su["rpm0"], color=PAL[i], alpha=0.07)
            for order, ls in ((1, "-"), (2, "--")):
                ax.plot(r, order*r/60, color=PAL[i], lw=1.8, ls=ls, label=f"{su['tag']} {su['prop']}: {order} × rpm")
            ax.axvline(su["cr"], color=PAL[i], lw=1, ls=":")
        for h in hits:
            ax.plot(h["rpm"], h["f"], "o", ms=8, mfc="none", mec="#ec4647", mew=2 if h["dwell"] else 1)
        ax.set(xlabel="propeller rpm", ylabel="frequency (Hz)", ylim=(0, fmax), xlim=(0, rmax),
               title="Campbell diagram: the airframe's modes (grey) against the prop's orders (shaded: loiter … full throttle; dotted: cruise)")
        ax.title.set_fontsize(9); ax.legend(fontsize=7); style(ax)
        fig.tight_layout(); fig.savefig(os.path.join(out, "service_campbell.png"), dpi=120); plt.close(fig)
    fig, ax = plt.subplots(figsize=(6.5, 3.6))
    T = [h["T"] for h in HT]
    ax.plot(T, [min(h["sym"], 2*a.vd) for h in HT], color=PAL[0], lw=2, marker="o", label="symmetric flutter")
    ax.plot(T, [min(h["anti"], 2*a.vd) for h in HT], color=PAL[1], lw=2, marker="o", label="antisymmetric flutter")
    ax.axhline(vreq, color="#66727f", lw=1, ls="--"); ax.text(T[0], vreq, f" required {vreq:.0f} m/s", va="bottom", fontsize=8, color="#66727f")
    ax.set(xlabel="temperature (°C)", ylabel="m/s", title="Flutter speed of the warm wing"); ax.legend(fontsize=8); style(ax)
    fig.tight_layout(); fig.savefig(os.path.join(out, "service_heat.png"), dpi=120); plt.close(fig)

    hot = HT[-1]
    fv = lambda v: "none below %.0f" % (2*a.vd) if not math.isfinite(v) else f"{v:.0f}"
    Lm = [f"# {name}: service loads", "",
          "Generated by `tools/service_loads.py`. Back to the [design report](README.md) · [FEM](fem.md) · [aeroelastics](aeroelastic.md).", "",
          "## Summary", "", "| check | result | judgement |", "|---|---|---|"]
    if setups:
        dw = [h for h in hits if h["dwell"]]
        Lm.append(f"| resonance with the prop | {len(hits)} mode crossings between loiter and full throttle, {len(dw)} near the cruise / loiter rpm | "
                  + ("**" + "; ".join(f"{h['mode']} {h['f']:.0f} Hz at {h['rpm']:.0f} rpm ({h['order']}×)" for h in dw[:3]) + "**" if dw else "no dwell on a resonance") + " |")
    Lm.append(f"| belly landing | the wing carries {BL['n_ult']:.0f} g ultimate ({n_land:.0f} g limit; {BL['gov']}): sink up to **{v_sink:.1f} m/s** "
              f"with {a.land_stop:g} mm to stop | " + ("ok" if v_sink >= 1.5 else "**fragile**: land slowly, flare") + " |")
    Lm.append(f"| hand launch | the wing carries {HL['n_ult']:.0f} g forward ultimate ({HL['gov']}) | "
              + ("ok" if HL["n_ult"]/a.sf >= a.launch_g else f"**below the {a.launch_g:g} g of a hard throw**") + " |")
    for t in MT:
        Lm.append(f"| motor mount ({t['setup']}) | tail cone at {t['u']*100:.0f} % of its strength (belly landing + gyroscopic); torque "
                  f"{t['Q']:.2f} N m, {t['bolt']:.0f} N per screw | " + ("ok" if t["u"] <= 1 else "**too weak**") + " |")
    Lm.append(f"| heat ({hot['T']} °C) | flutter {fv(hot['sym'])} / {fv(hot['anti'])} m/s"
              + (f"; load factors +{hot['n_pos']:.1f} / −{hot['n_neg']:.1f} g" if "n_pos" in hot else "") + " | "
              + ("**do not fly a sun-warmed wing fast; never leave it in a car**" if min(hot["sym"], hot["anti"]) < vreq else "ok") + " |")
    if setups:
        Lm += ["", "## 1 Vibration: the prop against the structure", "", "![campbell](service_campbell.png)", "",
               f"The airframe's global modes in vacuo (the aeroelastic model: FEM wing, elevons on their hinges and servos, rigid-body freedoms; the lowest four bending / torsion modes per symmetry) and the motor on "
               f"its tail cone (cantilever {MM['L']:.0f} mm, the ribbed double wall, LW-PLA: {MM['k']:.1f} N/mm with {MM['m']:.0f} g: "
               f"**{MM['f']:.0f} Hz**). Excitation: 1 × rpm (residual imbalance, ASSUMED {a.imbalance:g} g mm) and 2 × rpm (blade passing).", "",
               "| setup | prop | rpm loiter / cruise / full | 1 × (Hz) | 2 × (Hz) |", "|---|---|---|---|---|"]
        for su in setups:
            Lm.append(f"| {su['tag']} ({su['motor']}) | {su['prop']} | {su['lo']:.0f} / {su['cr']:.0f} / {su['rpm0']:.0f} | "
                      f"{su['lo']/60:.0f}–{su['rpm0']/60:.0f} | {2*su['lo']/60:.0f}–{2*su['rpm0']/60:.0f} |")
        Lm += ["", "| setup | mode | Hz | order | at rpm | near cruise / loiter |", "|---|---|---:|---:|---:|:---:|"]
        for h in sorted(hits, key=lambda h: (not h["dwell"], h["rpm"]))[:14]:
            Lm.append(f"| {h['setup']} | {h['mode']} ({h['sym']}) | {h['f']:.0f} | {h['order']} | {h['rpm']:.0f} | {'**yes**' if h['dwell'] else ''} |")
        if local:
            Lm += ["", f"Control surfaces on their hinges (own modes, damped by the TPU hinges; excited through the hinge line): "
                   + ", ".join(f"{md['name']} {md['f']:.0f} Hz" for md in local[:6]) + ". A loose linkage or a sloppy hinge lets them buzz."]
        Lm += ["", "* Passing through a resonance while throttling is harmless; dwelling on one is not. Balance the prop (and the spinner) and "
               "soft-mount the flight controller (foam / gel pads) whatever this shows. The model's higher modes (> ~100 Hz) are rough: "
               "few stations, no fuselage or tail-cone flexibility in the wing model.", ""]
    Lm += ["## 2 Belly landing", "",
           f"The fuselage stops; the wing's own mass (structure, rods, elevons, winglets) bends it down at the touchdown's deceleration. "
           f"Ultimate load factor the wing carries: **{BL['n_ult']:.1f} g** ({BL['gov']}), limit {n_land:.1f} g (/ {a.sf:g}). With "
           f"{a.land_stop:g} mm to stop (`--land-stop`: grass and the belly's crush; ASSUMED), n = 1 + v² / (2 g d): "
           f"**sink rate up to {v_sink:.1f} m/s**; on hard ground (3 mm) {math.sqrt(max(0, 2*G0*0.003*(n_land - 1))):.1f} m/s. Tip deflection per g "
           f"{BL['tip']:.1f} mm.", "", "| component | ratio at 1 g |", "|---|---:|"]
    for c, r in BL["comp"]:
        Lm.append(f"| {c} | {r:.4f} |")
    Lm += ["", "## 3 Hand launch", "",
           f"A throw accelerates the aircraft forward; the wing's mass loads it aft (chordwise bending, model A/B). The wing carries "
           f"**{HL['n_ult']:.0f} g** ultimate ({HL['gov']}); a hard throw is ≈ {a.launch_g:g} g (`--launch-g`, ASSUMED). The grip on the "
           "fuselage (squeezing the vase wall) is not modelled: hold it at the battery bay's ribs, not at a hatch.", ""]
    if MT:
        s0 = MM["sec0"]
        Lm += ["## 4 Motor mount and tail cone", "",
               f"Tail cone base section (X {cone['rings'][0][0]:.0f}): outer wall + cavity wall ({cone['lw']:g} mm lines, ribs ignored): "
               f"I {s0['I']:.0f} mm⁴, A {s0['A']:.0f} mm². Bending: the motor's weight at the belly landing's {n_land:.0f} g and the prop's "
               f"gyroscopic moment at {a.body_rate:g} rad/s pitch / yaw rate; torsion: the motor torque at full throttle.", "",
               "| setup | torque (N m) | gyroscopic (N mm) | imbalance at full rpm (N) | landing moment (N mm) | bending + thrust (MPa) | shear (MPa) | per screw (N) | utilisation |",
               "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
        for t in MT:
            Lm.append(f"| {t['setup']} | {t['Q']:.2f} | {t['Mg']:.0f} | {t['Fimb']:.2f} | {t['Mw']:.0f} | {t['sig_b'] + t['sig_t']:.2f} | {t['tau']:.2f} | "
                      f"{t['bolt']:.0f} | {t['u']:.2f} |")
        Lm += ["", f"*Strength across the layers {MAT['lwpla']['st_z']:g} MPa, shear {MAT['lwpla']['tau']:g} MPa (the cone prints standing on its end). "
               "The firewall's heat-set inserts take the screw loads easily; a prop strike (not modelled) is the case that breaks cones.*", ""]
    Lm += ["## 5 Heat", "", "![heat](service_heat.png)", "",
           "LW-PLA softens well before its glass transition (~55–60 °C): a wing in the sun reaches 40–50 °C, in a car more. Stiffness / strength "
           "retention ASSUMED from typical DMA of PLA; TPU hinges soften too.", "",
           "| °C | E / E₂₃ | strength / s₂₃ | flutter sym (m/s) | flutter anti (m/s) | load factors (limit) | skin wrinkles at |", "|---:|---:|---:|---:|---:|---|---|"]
    for h in HT:
        Lm.append(f"| {h['T']} | {h['E']:.2f} | {h['st']:.2f} | {fv(h['sym'])} | {fv(h['anti'])} | "
                  + (f"+{h['n_pos']:.1f} / −{h['n_neg']:.1f} g | +{h['wrinkle'][0]:.1f} / −{h['wrinkle'][1]:.1f} g" if "n_pos" in h else "– | –") + " |")
    Lm += ["", "* Flutter: the shell's stiffness scaled (shell_k), the TPU hinges softened; rods unchanged. Load factors: scaled by the strength "
           "where a printed part governs (shell, glue, joiner), unchanged where the carbon rods do.",
           "* Creep: a warm wing resting on its tips or a spar under load deforms permanently: store it flat, out of the sun.", ""]
    open(os.path.join(out, "service.md"), "w").write("\n".join(Lm) + "\n")
    fin = lambda v: v if math.isfinite(v) else None
    json.dump(dict(design=name, f_motor=MM["f"] if MM else None, hits=hits, dwell=[h for h in hits if h["dwell"]],
                   belly=dict(n_ult=BL["n_ult"], gov=BL["gov"], v_sink=v_sink), launch=dict(n_ult=HL["n_ult"], gov=HL["gov"], need=a.launch_g),
                   mount=[dict(setup=t["setup"], u=t["u"]) for t in MT],
                   heat=[dict(T=h["T"], sym=fin(h["sym"]), anti=fin(h["anti"]), n_pos=h.get("n_pos"), n_neg=h.get("n_neg")) for h in HT],
                   vreq=vreq, sf=a.sf), open(os.path.join(out, "service.json"), "w"), indent=1, default=float)
    print(f"service -> {out}/service.md (+ service_*.png, service.json)")


if __name__ == "__main__":
    main()
