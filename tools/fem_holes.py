#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Lightening holes in the rib webs: strength vs weight (FEM study) -> holes.md, holes.json, holes_*.png

Every rib segment of the wing parts is a hole candidate (lib/holes.scad: hole_cands): its position, the local airfoil
depth t and the room e the margins leave (part ends, spar tubes, hinge webs, hinge zone, nose box). The study replays
lib/holes.scad's hole_list for a sweep of
    hole_len    (hole length / rib segment length)        0.6 .. 0.9
    hole_height (hole height / local depth)               0.5 .. 0.8
    hole_shrink (shortest hole where the room is short)   1 (full length only) .. 0.35
and weighs each layout:
  mass      the hexagon areas x the web (2 lines) x rho_wing, both wings;
  strength  a plane-stress FE (4-node quads, mesh lw/2) of one rib web panel between two grid nodes (length ribgrid/sqrt2,
            height t, 2 lines thick) with its hexagon hole, the skins as its long edges (flanges ASSUMED 10 lines wide):
              press  the skins pushed together (bottom edge held, the crossing ribs at the ends hold the panel), a line
                     load q on the top edge: the support stiffness k = q / deflection the panel gives the skin, and the
                     stresses per N/mm. Loads: the shell's bending crush (Brazier, p = sigma^2 t_skin / (E y), sigma the
                     ultimate model-A shell stress), the suction peak (q at V_D x |Cp| x sf, ASSUMED |Cp| 2) on the
                     diamond each web panel holds (q = p b/2, b = ribgrid/sqrt2), and handling (a thumb press, ASSUMED
                     20 N on one diamond: 4 webs, sf 1);
              shear  the skins sliding along the rib (ends held vertically): the webs' share of the wing's shear force,
                     as an upper bound all of it (tau = V ribgrid / (2 t_web A_section), the shell carries most of it);
            stresses against LW-PLA across the layers (tension, the web lies at 45 deg to the print axis) and in
            compression; the support stiffness against the stiffness that keeps the skin's buckling node on the rib
            (column on a mid support, k_req = 2 pi^2 D / b^3); the posts beside the hole as the outstanding flanges of
            the cruciform the two crossing ribs form at a node (k = 0.425 + (w/l)^2);
  crash     the progressive crushing of the LE at mid span (tools/fem_wing.py le_crush) with the holes' share of the rib
            webs taken out between the nose box and the main spar: the energy to the spar;
  print     the rim between hole and skin and the posts beside it >= 3 lines (ASSUMED), the shortest hole >= 6 mm long.
The lightest layout that passes everything with every load <= 0.8 of its allowable is the recommendation (the design
report README.md links holes.md).
"""
import argparse, json, math, os, re, shutil, subprocess, sys
from fwrun import run          # subprocess.run that reports failed commands
import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spl

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fem_wing as F

S2 = math.sqrt(2)
HEXPORT = r"""
include <@DESIGN@>
part = "none";
HX_P = concat(one_sec ? [] : [["root", hole_cands(0, s1, [0, 0], CH_ROOT, undef, sec_face(0), cable = true)]],
  [for (k = [0:1:MIDN - 1]) [mid_name(k), hole_cands(mid_s(k), mid_s(k + 1), [0, 0], ch_mid(k), undef, sec_face(k + 1), cable = true)]],
  [[one_sec ? "wing" : two_sec ? "outer" : "flap", hole_cands(s2, FL_END, servo_cell() - [ribgrid/2, 0], CH_FLAP, SV_CELL, true, cable = true)]],
  two_sec ? [] : [["tip", hole_cands(s3, S - TCAP, [0, 0], CH_TIP, undef, true)]]);
echo(str("HOLEJSON ", [[holes ? 1 : 0, hole_len, hole_height, hole_min_t, hole_shrink, ribgrid, line_width, rho_wing, hole_rim],
  [for (q = HX_P) [q[0], len(HOLES_LIST_OF(q[0])), q[1]]]]));
"""
# the as-built hole count per part (a cross-check of the replay)
HEXPORT = HEXPORT.replace("len(HOLES_LIST_OF(q[0]))",
    "len(q[0] == \"root\" ? HOLES_ROOT : q[0] == \"tip\" ? HOLES_TIP : (q[0] == \"flap\" || q[0] == \"outer\" || q[0] == \"wing\") ? HOLES_FLAP "
    ": HOLES_MIDS[q[0] == \"mid\" ? 0 : ord(q[0][3]) - ord(\"1\")])")

LIM = dict(rim_lines=3, post_lines=3, a_min=3.0, crash_keep=0.90, press_N=20.0, cp=2.0, flange_lines=10, margin=0.8)   # ASSUMED limits / loads
HL = [0.6, 0.7, 0.75, 0.8, 0.85, 0.9]
HH = [0.5, 0.6, 0.7, 0.8]
SHR = [1.0, 0.7, 0.5, 0.35]


def export(design):
    scad = os.path.join(F.TMP, "holes_" + re.sub(r"\W", "_", design) + ".scad"); echo = scad[:-5] + ".echo"
    open(scad, "w").write(HEXPORT.replace("@DESIGN@", os.path.join(F.ROOT, design)))
    js = os.environ.get("FW_ENGINE", "js") == "js" and shutil.which("node")
    cmd = ["node", os.path.join(F.ROOT, "web", "cli.mjs"), scad, "-o", echo] if js else ["openscad", "-o", echo, scad]
    run(cmd, capture_output=True, cwd=F.ROOT)
    m = re.search(r"HOLEJSON (\[.*\])\"", open(echo).read())
    if not m:
        sys.exit(f"hole export of {design} failed, see {echo}")
    par, parts = json.loads(m.group(1).replace("undef", "null"))
    keys = ["holes", "hole_len", "hole_height", "hole_min_t", "hole_shrink", "ribgrid", "lw", "rho", "hole_rim"]
    return dict(zip(keys, par)), parts


# ---------------------------------------------------------------- hole layout (lib/holes.scad hole_list, replayed)
def layout(parts, g, hl, hh, hmin, shrink, rim, lw):
    """[(part, x, y, s, t, a, b, family)] as hole_list builds it for these parameters"""
    ex = hl*g/S2/2/S2
    out = []
    for name, _, cands in parts:
        for x, y, s, t, e, fam, cor, e0, tb in cands:
            e = min([e0] + [r for r, zend in tb if zend is not None and s <= zend + ex + 2])
            a = min(ex, e)*S2; b = min(hh*t/2, 0.8*a, t/2 - rim)
            if t >= hmin and b >= lw and (e > ex or (not cor and shrink < 1 and e >= shrink*ex)):
                out.append((name, x, y, s, t, a, b, fam))
    return out


def hole_area(a, b):
    return 4*a*b - 2*b*b


# ---------------------------------------------------------------- rib web panel FE (plane stress, Q4)
def q4(dx, dy, E, nu, tw):
    C = E/(1 - nu*nu)*np.array([[1, nu, 0], [nu, 1, 0], [0, 0, (1 - nu)/2]])
    def B(xi, eta):
        dxi = 0.25*np.array([-(1 - eta), (1 - eta), (1 + eta), -(1 + eta)])*2/dx
        deta = 0.25*np.array([-(1 - xi), -(1 + xi), (1 + xi), (1 - xi)])*2/dy
        b = np.zeros((3, 8)); b[0, 0::2] = dxi; b[1, 1::2] = deta; b[2, 0::2] = deta; b[2, 1::2] = dxi
        return b
    g = 1/math.sqrt(3); K = np.zeros((8, 8))
    for xi in (-g, g):
        for eta in (-g, g):
            b = B(xi, eta); K += b.T @ C @ b*tw*dx*dy/4
    return K, C @ B(0, 0)


def smooth(v, act, nx, ny, n):
    """mean over n x n elements (the active ones) of an element field"""
    from scipy.ndimage import uniform_filter
    if n <= 1:
        return v
    g = np.zeros(nx*ny); g[act] = v; m = act.astype(float)
    num = uniform_filter(g.reshape(nx, ny), n, mode="nearest"); den = uniform_filter(m.reshape(nx, ny), n, mode="nearest")
    return (num/np.maximum(den, 1e-9)).ravel()[act]


def web_fe(L, t, a, b, tw, E, h, nu=0.35, flange=0.0, lw=0.45):
    """the panel L x t with the hexagon (half length a along the panel, half height b) in its middle, the skins as
    flanges of area `flange` (mm2) along the long edges (in the edge element rows); unit line loads
    (N/mm) on the top edge: press (down; ends held) and shear (along; ends held vertically). Returns the top edge's
    largest deflection under press, the element stresses (centroids) of both cases and the mesh"""
    nx, ny = max(24, int(round(L/h))), max(12, int(round(t/h))); dx, dy = L/nx, t/ny
    smooth_n = max(1, int(round(2*lw/dx)) | 1)
    Ke, Se = q4(dx, dy, E, nu, tw)
    I, J = np.meshgrid(np.arange(nx), np.arange(ny), indexing="ij")
    cx = (I + 0.5)*dx - L/2; cy = (J + 0.5)*dy - t/2
    hole = (np.abs(cy) < b) & (np.abs(cx) < a - np.abs(cy)) if a > 0 else np.zeros_like(cx, bool)
    act = ~hole.ravel()
    n = lambda i, j: j*(nx + 1) + i
    en = np.stack([n(I, J), n(I + 1, J), n(I + 1, J + 1), n(I, J + 1)], -1).reshape(-1, 4)[act]
    ed = np.stack([2*en, 2*en + 1], -1).reshape(-1, 8)
    rows = np.repeat(ed, 8, 1).ravel(); cols = np.tile(ed, (1, 8)).ravel()
    nd = 2*(nx + 1)*(ny + 1)
    edge = ((J == 0) | (J == ny - 1)).ravel()[act]                 # the skin rows: web + flange
    fac = np.where(edge, 1 + flange/(dy*tw), 1.0)
    K = sp.coo_matrix(((fac[:, None]*Ke.ravel()[None, :]).ravel(), (rows, cols)), shape=(nd, nd)).tocsr()
    used = np.zeros(nd, bool); used[ed.ravel()] = True
    ii = np.arange(nx + 1)
    top = n(ii, ny); bot = n(ii, 0); jj = np.arange(ny + 1); ends = np.r_[n(0, jj), n(nx, jj)]
    w = np.full(nx + 1, dx); w[[0, -1]] = dx/2                 # nodal share of the line load
    res = {}
    for case in ("press", "shear"):
        fix = np.zeros(nd, bool); fix[~used] = True
        fix[2*bot] = fix[2*bot + 1] = True
        fix[2*ends + 1] = True
        if case == "press":
            fix[2*ends] = True
        f = np.zeros(nd)
        if case == "press":
            f[2*top + 1] = -w
        else:
            f[2*top] = w
        fr = ~fix; u = np.zeros(nd)
        u[fr] = spl.spsolve(K[fr][:, fr].tocsc(), f[fr])
        s = (Se @ u[ed].T).T                                    # sx, sy, txy per element
        c, r = (s[:, 0] + s[:, 1])/2, np.hypot((s[:, 0] - s[:, 1])/2, s[:, 2])
        res[case] = dict(s1=c + r, s3=c - r, tau=r, s=s)
        # the peaks away from the held ends (the web goes on there), averaged over ~2 lines (the staircase edge of the
        # mesh has steps a printed line does not: a 1-element peak is the mesh's)
        inner = ((I > 1) & (I < nx - 2)).ravel()[act]
        res[case].update(s1i=smooth(c + r, act, nx, ny, smooth_n)[inner], s3i=smooth(c - r, act, nx, ny, smooth_n)[inner])
        if case == "press":
            res["k"] = 1/np.abs(u[2*top + 1]).max()
    res["mesh"] = (nx, ny, dx, dy, act)
    return res


def web_table(L, T, a, bfun, tw, E, h, flange):
    """per depth t: press k and stresses, shear stresses per unit line load"""
    out = []
    for t in T:
        b = bfun(t); r = web_fe(L, t, a, b, tw, E, h, flange=flange, lw=tw/2)
        out.append(dict(t=t, a=a, b=b, k=r["k"], p_s1=r["press"]["s1i"].max(), p_s3=-r["press"]["s3i"].min(),
                        s_s1=r["shear"]["s1i"].max(), s_s3=-r["shear"]["s3i"].min()))
    return out


def interp(tab, key, t):
    return float(np.interp(t, [r["t"] for r in tab], [r[key] for r in tab]))


# ---------------------------------------------------------------- study
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design"); ap.add_argument("--out", default=None)
    ap.add_argument("--nlim", type=float, default=5.0); ap.add_argument("--nneg", type=float, default=2.5)
    ap.add_argument("--sf", type=float, default=1.5); ap.add_argument("--vd", type=float, default=25.0)
    ap.add_argument("--clmin", type=float, default=-0.35); ap.add_argument("--vcrash", type=float, default=10.0)
    ap.add_argument("--quick", action="store_true", help="coarser FE mesh (lw) and fewer depths")
    a = ap.parse_args()
    import design_io; design_io.need_controls(a.design)  # noqa: E702
    name = os.path.splitext(os.path.basename(a.design))[0]
    a.out = a.out or os.path.join(F.ROOT, "output", name, "report")
    os.makedirs(a.out, exist_ok=True)
    D = F.Design(a.design, a); sc = D.sc
    P, parts = export(a.design)
    g, lw, rho = P["ribgrid"], P["lw"], P["rho"]/1000            # mm, mm, g/mm3
    tw = 2*lw; Lw = g/S2; E = F.MAT["lwpla"]["E"]; nu = 0.35
    st_z, s_c = F.MAT["lwpla"]["st_z"], F.MAT["lwpla"]["sc"]

    # the replay must give the as-built holes
    RIM = P["hole_rim"]; LY = lambda hl, hh, shr: layout(parts, g, hl, hh, P["hole_min_t"], shr, RIM, lw)
    asb = LY(P["hole_len"], P["hole_height"], P["hole_shrink"])
    cnt = {nm: sum(1 for q in asb if q[0] == nm) for nm, _, _ in parts}
    ref = {nm: n for nm, n, _ in parts}
    if P["holes"] and cnt != ref:
        sys.exit(f"hole replay differs from lib/holes.scad: {cnt} vs {ref}")

    # ---- loads along the span (model A: the shell alone carries the wing; the ultimate cases)
    env = F.envelope(D, a); cases = F.cases_for(D, a, env)
    def bore(d, gpm):
        A = gpm/(F.MAT["cfrp"]["rho"]*1000)
        return math.sqrt(max(0.0, d*d - 4*A/math.pi)) if A < 0.9*math.pi/4*d*d else 0.0
    mA, rA = F.wing_model(D, (sc["main_d"], bore(sc["main_d"], sc["main_gpm"])), (sc["rear_d"], bore(sc["rear_d"], sc["rear_gpm"])),
                          sc["main_end"], sc["rear_end"], 1.0, cases)
    RA = [F.wing_results(D, mA, rA, c) for c, _, _ in cases]
    ss = RA[0]["s"]
    sig = np.max([np.abs(r["sig_shell"]) for r in RA], 0)
    V = np.max([np.abs(np.gradient(r["Mz"], ss)) for r in RA], 0)
    cy = np.array([D.secs[k]["cy"] for k in range(len(ss))]); Ae = np.array([D.secs[k]["Ae"] for k in range(len(ss))])
    p_br = sig**2*lw/(E*cy)                                      # N/mm2
    p_ae = D.q(a.vd)*LIM["cp"]*a.sf
    q_press = lambda s: (np.interp(s, ss, p_br) + p_ae)*Lw/2     # N/mm on the web's top edge
    q_shear = lambda s: np.interp(s, ss, V*g/(2*tw*Ae))*tw
    q_hand = LIM["press_N"]/4/Lw
    Dsk = E*lw**3/(12*(1 - nu*nu)); k_req = 2*math.pi**2*Dsk/Lw**3

    # ---- crash: LE crushing at mid span (the stations of fem_wing.py)
    kmid = int(np.argmin(abs(D.s - 0.5*sc["S"])))
    smid = D.s[kmid]; foil = np.array(D.st[kmid]["foil"])
    m_all = sc["AUW"]/1000; me = F.m_eff(m_all, D.I[2], (sc["bw"] + smid)/1000)
    def keep_fn(holes):
        band = [q for q in holes if abs(q[3] - smid) <= g]
        if not band:
            return None
        ile = int(np.argmin(foil[:, 0])); up = foil[:ile + 1][::-1]; lo = foil[ile:]
        up = up[np.argsort(up[:, 0])]; lo = lo[np.argsort(lo[:, 0])]
        def keep(x):
            h = np.interp(x, up[:, 0], up[:, 1]) - np.interp(x, lo[:, 0], lo[:, 1])
            if h <= 0:
                return 1.0
            cut = sum(2*max(0.0, min(b, a_ - S2*abs(x - xc))) for _, xc, _, _, _, a_, b, _ in band)
            return max(0.0, 1 - cut/h/(2*g*2/g))                  # 2/g webs per mm of span over the band 2g
        return keep
    E0 = F.le_crush(D, kmid)["E_all"]
    crash = lambda holes: F.le_crush(D, kmid, web_keep=keep_fn(holes))["E_all"]/E0

    # ---- rib web mass (all candidate segments: the ribs as built without holes) and the empty mass
    m_ribs = 2*sum(Lw*q[3]*tw*rho for _, _, c in parts for q in c)
    h_fe = lw if a.quick else lw/2
    tall = [q[3] for _, _, c in parts for q in c if q[3] >= P["hole_min_t"]]
    T = np.linspace(P["hole_min_t"], max(tall), 3 if a.quick else 5) if tall else [P["hole_min_t"]]
    fl = LIM["flange_lines"]*lw*lw                               # the skin's effective flange: flange_lines x lw wide, 1 line
    ref_tab = web_table(Lw, T, 0.0, lambda t: 0.0, tw, E, h_fe, fl)

    print(f"{name}: {sum(len(c) for _, _, c in parts)} candidates, rib webs {m_ribs:.1f} g, sweep ...", flush=True)
    rows = []
    for hl in HL:
        for hh in HH:
            ex = hl*g/S2/2/S2; afull = ex*S2
            tab = web_table(Lw, T, afull, lambda t: max(0.0, min(hh*t/2, 0.8*afull, t/2 - RIM)), tw, E, h_fe, fl)
            for shr in SHR:
                H = LY(hl, hh, shr)
                if not H:
                    rows.append(dict(hl=hl, hh=hh, shr=shr, n=0, mass=0.0, ok=True, why=[], r_str=0, r_hand=0, r_k=1e9,
                                     r_buck=0, rim=99, post=Lw/2 - afull, a_min=0, crash=1.0))
                    continue
                mass = 2*sum(hole_area(q[5], q[6]) for q in H)*tw*rho
                r_str = r_hand = r_buck = 0.0; r_k = 1e9; rmin = 1e9
                for nm, x, y, s, t, a_, b, fam in H:              # full-size panel values at this depth (shorter holes: less)
                    qp, qs = q_press(s), q_shear(s)
                    r_str = max(r_str, (interp(tab, "p_s1", t)*qp + interp(tab, "s_s1", t)*qs)/st_z,
                                (interp(tab, "p_s3", t)*qp + interp(tab, "s_s3", t)*qs)/s_c)
                    r_hand = max(r_hand, interp(tab, "p_s1", t)*q_hand/st_z, interp(tab, "p_s3", t)*q_hand/s_c)
                    r_k = min(r_k, interp(tab, "k", t)/k_req)
                    w = max(Lw/2 - a_, 1e-3); l = 2*b
                    scr = (0.425 + (w/l)**2)*math.pi**2*E/(12*(1 - nu*nu))*(tw/w)**2
                    r_buck = max(r_buck, (qp + q_hand)*Lw/2/(w*tw)/scr)
                    rmin = min(rmin, (t - 2*b)/2)
                post = Lw/2 - afull; amin = min(q[5] for q in H)
                cr = crash(H)
                why = []
                if r_str > 1: why.append("web stress")
                if r_hand > 1: why.append("handling")
                if r_k < 1: why.append("skin support")
                if r_buck > 1: why.append("post buckling")
                if rmin < LIM["rim_lines"]*lw - 1e-6: why.append("rim")
                if post < LIM["post_lines"]*lw: why.append("posts")
                if amin < LIM["a_min"]: why.append("small holes")
                if cr < LIM["crash_keep"]: why.append("crash energy")
                rows.append(dict(hl=hl, hh=hh, shr=shr, n=len(H), mass=mass, ok=not why, why=why, r_str=r_str, r_hand=r_hand,
                                 r_k=r_k, r_buck=r_buck, rim=rmin, post=post, a_min=amin, crash=cr))
            print(f"  hole_len {hl}, hole_height {hh}: " + ", ".join(f"{r['shr']}: {r['n']} holes {r['mass']:.1f} g"
                                                                   f"{'' if r['ok'] else ' (' + ', '.join(r['why']) + ')'}"
                                                                   for r in rows[-len(SHR):]), flush=True)
    cur = next((r for r in rows if abs(r["hl"] - P["hole_len"]) < 1e-6 and abs(r["hh"] - P["hole_height"]) < 1e-6
                and abs(r["shr"] - P["hole_shrink"]) < 1e-6), None)
    if cur is None:                                              # the design's own values off the sweep grid
        H = asb; cur = dict(hl=P["hole_len"], hh=P["hole_height"], shr=P["hole_shrink"], n=len(H),
                            mass=2*sum(hole_area(q[5], q[6]) for q in H)*tw*rho, ok=None, why=["(not swept)"], crash=crash(H))
    okr = [r for r in rows if r["ok"]]
    gov = lambda r: max(r["r_str"], r["r_hand"], r["r_buck"], 1/max(r["r_k"], 1e-9))
    best = max(okr, key=lambda r: (round(r["mass"], 1), -gov(r))) if okr else None
    # the recommendation: the lightest layout that passes with the margin LIM["margin"] on every load (the loads are
    # partly ASSUMED); ties: the larger margin
    okm = [r for r in okr if gov(r) <= LIM["margin"]]
    pick = max(okm, key=lambda r: (round(r["mass"], 1), -gov(r))) if okm else best
    report(D, a, P, parts, rows, cur, best, pick, dict(m_ribs=m_ribs, k_req=k_req, q_hand=q_hand, p_ae=p_ae, E0=E0, smid=smid,
           p_br=float(p_br.max()), V=float(V.max()), T=list(map(float, T)), ref=ref_tab, Lw=Lw, tw=tw, h_fe=h_fe, me=me), h_fe)


def report(D, a, P, parts, rows, cur, best, pick, X, h_fe):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    sc = D.sc; out = a.out; name = D.name; lw = P["lw"]
    m_emp = sc["M_EMPTY"]
    # ---- plots: mass saved vs crash energy kept, per shrink; the web stress map of the pick
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.6))
    mk = {1.0: "o", 0.7: "s", 0.5: "^", 0.35: "v"}
    gr = lambda r: max(r.get("r_str", 0), r.get("r_hand", 0), r.get("r_buck", 0), 1/max(r.get("r_k", 1e9), 1e-9))
    for r in rows:
        ax[0].scatter(r["mass"], gr(r), marker=mk[r["shr"]], s=28, c="tab:green" if r["ok"] else "tab:red", alpha=0.7)
    for r, lbl in ((cur, "as built"), (pick, "recommended")):
        if r and "r_str" in r:
            ax[0].annotate(lbl, (r["mass"], gr(r)), xytext=(8, 8), textcoords="offset points", fontsize=8,
                           arrowprops=dict(arrowstyle="-", lw=0.6))
    ax[0].axhline(1, color="k", ls=":", lw=0.8)
    ax[0].set(xlabel="mass saved, both wings (g)", ylabel="governing load / allowable (web stress, thumb, posts)",
              title="hole layouts (green: pass all, red: fails one; o s ^ v: shrink 1, 0.7, 0.5, 0.35)")
    ax[0].grid(alpha=0.3)
    if pick:
        ex = pick["hl"]*P["ribgrid"]/S2/2
        t = float(np.median([q[4] for q in layout(parts, P["ribgrid"], pick["hl"], pick["hh"], P["hole_min_t"], pick["shr"],
                                                  P["hole_rim"], lw)] or [P["hole_min_t"]]))
        b = max(0.0, min(pick["hh"]*t/2, 0.8*ex, t/2 - P["hole_rim"]))
        r = web_fe(X["Lw"], t, ex, b, X["tw"], F.MAT["lwpla"]["E"], h_fe, flange=LIM["flange_lines"]*lw*lw, lw=lw)
        nx, ny, dx, dy, act = r["mesh"]
        v = np.full(nx*ny, np.nan); v[act] = r["press"]["s3"]*X["q_hand"]
        im = ax[1].imshow(v.reshape(nx, ny).T, origin="lower", extent=[0, X["Lw"], 0, t], cmap="viridis", aspect="equal")
        plt.colorbar(im, ax=ax[1], shrink=0.8, label="min principal stress (MPa)")
        ax[1].set(xlabel="along the rib (mm)", ylabel="depth (mm)",
                  title=f"rib web, thumb press {LIM['press_N']:.0f} N (recommended hole, t {t:.0f} mm)")
    fig.tight_layout(); fig.savefig(os.path.join(out, "holes_study.png"), dpi=110); plt.close(fig)

    f = lambda x, n=1: f"{x:.{n}f}"
    L = [f"# Lightening holes: strength vs weight - {name}", "",
         "Generated by tools/fem_holes.py (FEM: a plane-stress model of one rib web panel with its hole, the wing's shell",
         "loads from tools/fem_wing.py model A, the LE crash model of fem.md). ASSUMED values are marked.", "",
         f"- rib webs without holes: {f(X['m_ribs'])} g (both wings, {f(100*X['m_ribs']/m_emp, 0)} % of the empty mass {f(m_emp, 0)} g); "
         f"web panel {f(X['Lw'])} mm between the grid nodes, {f(X['tw'], 2)} mm thick (2 lines)",
         f"- as built: hole_len {P['hole_len']}, hole_height {P['hole_height']}, hole_shrink {P['hole_shrink']}: "
         f"{cur['n']} holes per side, {f(cur['mass'])} g saved, crash energy {f(100*cur['crash'], 0)} %",
         ]
    if pick:
        L += [f"- **recommended: hole_len {pick['hl']}, hole_height {pick['hh']}, hole_shrink {pick['shr']}**: {pick['n']} holes per side, "
              f"{f(pick['mass'])} g saved ({f(pick['mass'] - cur['mass'], 1)} g more than now), crash energy {f(100*pick['crash'], 0)} %"
              + (f" (the lightest passing layout, hole_len {best['hl']}, hole_height {best['hh']}, shrink {best['shr']}: {f(best['mass'])} g; "
                 f"the recommendation keeps every load <= {LIM['margin']} of its allowable)" if best is not pick else "")]
    L += ["", "## Loads on a rib web", "",
          f"- shell bending crush (Brazier, ultimate, model A): up to {X['p_br']*1e3:.3f} kPa; suction peak at V_D {a.vd:.0f} m/s "
          f"(|Cp| {LIM['cp']} ASSUMED, x sf {a.sf}): {X['p_ae']*1e3:.3f} kPa; per web q = p b/2",
          f"- thumb press (ASSUMED {LIM['press_N']:.0f} N on one diamond, 4 webs, sf 1): {f(X['q_hand'], 3)} N/mm per web - the largest load",
          f"- shear (upper bound: all of the wing's shear force in the ribs): V up to {f(X['V'], 1)} N",
          f"- skin support: a node line needs k >= 2 pi^2 D / b^3 = {X['k_req']:.4f} N/mm2 (skin 1 line)",
          "", "Web panel without a hole (FE reference, per N/mm on the top edge):", "",
          "| depth t (mm) | k (N/mm2) | press: tension / compression (MPa) | shear: tension / compression (MPa) |", "|---|---|---|---|"]
    L += [f"| {f(r['t'], 0)} | {f(r['k'], 1)} | {f(r['p_s1'], 2)} / {f(r['p_s3'], 2)} | {f(r['s_s1'], 2)} / {f(r['s_s3'], 2)} |" for r in X["ref"]]
    L += ["", "## Sweep", "",
          f"Limits: ultimate stress <= strength (tension across the layers {F.MAT['lwpla']['st_z']} MPa, compression {F.MAT['lwpla']['sc']} MPa), "
          f"support stiffness >= k_req, posts do not buckle, rim and posts >= {LIM['rim_lines']} lines (ASSUMED), holes >= "
          f"{2*LIM['a_min']:.0f} mm long (ASSUMED), LE crash energy to the spar >= {100*LIM['crash_keep']:.0f} % of the ribs without holes "
          f"(ASSUMED). Ratios: load / allowable (k: stiffness / required). Mesh {f(h_fe, 2)} mm (stress peaks at the hexagon's corners "
          "are mesh values: a corner sharper than a line width does not print).", "",
          "| hole_len | hole_height | shrink | holes/side | saved (g) | web stress | thumb | k / k_req | posts buckling | rim (mm) | posts (mm) | crash | |",
          "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in sorted(rows, key=lambda r: -r["mass"]):
        tag = ("**recommended**" if r is pick else "as built" if r is cur else "") or ("" if r["ok"] else ", ".join(r["why"]))
        if r is cur and not r["ok"]:
            tag = "as built: " + ", ".join(r["why"])
        L.append(f"| {r['hl']} | {r['hh']} | {r['shr']} | {r['n']} | {f(r['mass'])} | {f(r['r_str'], 3)} | {f(r['r_hand'], 2)} | "
                 f"{f(min(r['r_k'], 9999), 0)} | {f(r['r_buck'], 3)} | {f(r['rim'], 2)} | {f(r['post'], 1)} | {f(100*r['crash'], 0)} % | {tag} |")
    L += ["", "![hole study](holes_study.png)", "",
          "Reading: the loads a rib web carries in flight are small (kPa); even the thumb press stresses a web with a hole to a",
          "fraction of the strength, and the posts keep the skin's buckling node on the rib with a wide margin. What limits the",
          "holes is printing (the rim between hole and skin, the posts beside it) and the crash energy the rib webs between the",
          "nose box and the main spar take; shorter holes where a full one does not fit (hole_shrink < 1) add holes at the spar",
          "tubes, the hinge zone and the part ends."]
    open(os.path.join(out, "holes.md"), "w").write("\n".join(L) + "\n")
    js = dict(design=name, as_built=cur, recommended=pick, lightest=best, limits=LIM,
              loads=dict(p_brazier=X["p_br"], p_aero=X["p_ae"], q_thumb=X["q_hand"], V=X["V"], k_req=X["k_req"]),
              m_ribs=X["m_ribs"], rows=rows)
    json.dump(js, open(os.path.join(out, "holes.json"), "w"), indent=1, default=float)
    print(f"holes -> {os.path.join(out, 'holes.md')} (+ holes_study.png, holes.json)" +
          (f"; recommended hole_len {pick['hl']}, hole_height {pick['hh']}, hole_shrink {pick['shr']}: {pick['mass']:.1f} g "
           f"(as built {cur['mass']:.1f} g)" if pick else "; no layout passes"))


if __name__ == "__main__":
    main()
