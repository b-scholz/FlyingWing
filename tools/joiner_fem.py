#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Spar joiner and the centre fuselage as one FE model (called by tools/fem_wing.py, section 6 of fem.md).

The wing model of tools/fem_wing.py is clamped at the root face. Here the root is what it really is: the wing's root
loads (the support reactions of the clamped wing model, per rod and the shell, both sides) go into
  * the carbon rods, from the root face through the fuselage side wall (a bearing in the spar channel) into the
    joiner's V sleeves to the centre line (the left and right rods butt there, not joined);
  * the joiner (one PLA part): the main and rear sleeves as beams on their swept axes (the real section of each
    station: the sleeve hulled up to the flat top, trimmed by the cavity, the bore taken out), tied by the three
    longitudinal ribs under the top plate; the rods sit in the sleeves on elastic bearings (Winkler foundation,
    modulus ~ the printed PLA's E, per tributary length);
  * the fuselage between the root faces as a box beam spanning Y (its longitudinal section at each Y over the root
    chord's X range: skin + cavity line = 2 lines, the hatch opening taken out where it is), carrying the shell's
    root load (glued root face) and holding the joiner where it fills the cavity (glued to the floor / top wall
    and the side wall: elastic ties, glue on LW-PLA).
The fuselage's own load (its weight x n less the body's lift) balances the vertical resultant, spread over its
span; a support at the centre takes what is left (the pitching moment). The left and right halves are modelled.
Model B (the wing's shell at 10 %, the rods take the root moment) gives the joiner's loads; model A the share the
fuselage takes through the glued root face.

Results: stresses in the sleeves and ribs (PLA, printed: 0.6 of the solid's stiffness and strength), the rods'
bearing in the sleeves and in the side wall, the glue between the joiner and the cavity, the fuselage box, the
share of the root moment the joiner carries across the centre line, the root's rotation (what the clamped wing
model leaves out).
"""
import math
import numpy as np
from shapely.geometry import Point, Polygon, box
from shapely.ops import unary_union
from Pynite import FEModel3D

PRINT_K = 0.6           # printed PLA (4 walls, 30 % infill): fraction of the solid's E and strength (ASSUMED)
KF_BEAR = 1.0           # bearing (Winkler) modulus of a rod in a printed bore, x E of the material round it (ASSUMED)


def poly_props(P):
    """area, centroid, I about the horizontal (Iz) and vertical (Iy) centroidal axes, extreme fibres of a shapely
    (multi)polygon in (u, v) = (horizontal, vertical)"""
    A = P.area
    if A <= 1e-9:
        return None
    c = P.centroid
    def ring_I(coords, horiz):
        x, y = np.asarray(coords).T
        x, y = x - c.x, y - c.y
        if not horiz:
            x, y = y, x
        return np.sum((x[:-1]*y[1:] - x[1:]*y[:-1])*(y[:-1]**2 + y[:-1]*y[1:] + y[1:]**2))/12
    Iz = Iy = 0.0
    for p in getattr(P, "geoms", [P]):
        Iz += abs(ring_I(p.exterior.coords, True)) - sum(abs(ring_I(h.coords, True)) for h in p.interiors)
        Iy += abs(ring_I(p.exterior.coords, False)) - sum(abs(ring_I(h.coords, False)) for h in p.interiors)
    x0, y0, x1, y1 = P.bounds
    return dict(A=A, u=c.x, v=c.y, Iz=Iz, Iy=Iy, J=0.5*(Iy + Iz), cz=max(y1 - c.y, c.y - y0), cy=max(x1 - c.x, c.x - x0))


def line_props(segs, t):
    """thin-walled section of line segments [(p, q), ...] in (X, z), wall t; closed: Bredt J of the enclosed area"""
    L = np.array([math.dist(p, q) for p, q in segs]); P = np.array([p for p, q in segs]); Q = np.array([q for p, q in segs])
    A = t*L.sum()
    xc = t*np.sum(L*(P[:, 0] + Q[:, 0])/2)/A; yc = t*np.sum(L*(P[:, 1] + Q[:, 1])/2)/A
    Iz = t*np.sum(L*(P[:, 1]**2 + P[:, 1]*Q[:, 1] + Q[:, 1]**2)/3) - A*yc*yc
    Iy = t*np.sum(L*(P[:, 0]**2 + P[:, 0]*Q[:, 0] + Q[:, 0]**2)/3) - A*xc*xc
    zs = np.r_[P[:, 1], Q[:, 1]]; xs = np.r_[P[:, 0], Q[:, 0]]
    return dict(A=A, xc=xc, yc=yc, Iz=Iz, Iy=Iy, J=np.sum(L)*t**3/3, cz=max(zs.max() - yc, yc - zs.min()), cy=max(xs.max() - xc, xc - xs.min()))


class Joiner:
    """geometry of the joiner and the centre fuselage from the export (fem_wing.JOINER_EXPORT)"""
    def __init__(self, D, J, rods):
        g = J["geo"]                                       # (named keys: the JOINERJSON export of fem_wing.py)
        (self.T, self.a, d0, d1, dir0, dir1, p00, p01, self.rib, self.rib_h, self.rib_y, self.plate, self.hx0, self.hx1,
         self.hatch_w, self.wall, self.blw, self.xle0, self.xte0, self.bw, self.clear, self.drop, top, self.jb_w, self.jb_x,
         self.jb_zt, self.zb, self.js_p, self.js_grip, self.gap, self.jb_t, self.screw, self.x0, self.x1) = (g[k] for k in
            "T a d0 d1 dir0 dir1 p00 p01 rib rib_h rib_y plate hx0 hx1 hatch_w wall blw xle0 xte0 bw clear drop hang jb_w jb_x "
            "jb_zt zb js_p js_grip gap jb_t screw x0 x1".split())
        self.hang = bool(top)                              # the base: on the floor, or (drop bay) hanging under the sleeves
        self.pad = g.get("pad", [999, 999])                # |Y| from which each sleeve's outer foot stands on the cavity floor
        self.d = [d0, d1]; self.dir = [np.array(dir0), np.array(dir1)]; self.p0 = [np.array(p00), np.array(p01)]
        self.rods = rods                                   # [(do, di) main, (do, di) rear]
        self.rows = []
        for r in J["stations"]:                                     # (stations closer than 0.3 mm merged)
            if not self.rows or r[0] - self.rows[-1][0] > 0.3:
                self.rows.append(r)
        self.Y = np.array([r[0] for r in self.rows])
        self.dlen = [float(np.linalg.norm(v)) for v in self.dir]   # axis length per mm of Y
        # sleeve sections per spar and station (None where the sleeve has ended)
        self.sl = [[self.sleeve(i, r) for r in self.rows] for i in (0, 1)]
        self.fus = [self.fus_sec(r) for r in self.rows]
        # third part: per station its thickness (on the floor: flat top over it; hanging: constant), its X length
        self.jb_L = self.jb_x[1] - self.jb_x[0]
        self.jb_tk = [self.jb_t if self.hang else max(self.jb_t, self.jb_zt - float(np.mean(r[3]))) for r in self.rows]

    def sleeve(self, i, row):
        Y = row[0]; P, flo, cei, ca = row[1][i]
        if Y > self.a + 1e-6 or Y > ca - 0.3:
            return None
        r = (self.d[i] + 4)/2; z = P[2]
        feet = Y <= self.jb_w/2 + 1e-6        # over the base the sleeve reaches down to it
        pad = Y >= self.pad[i] - 1e-6; zb = -1e9 if pad else self.zb
        lo, hi = max(flo + 0.3, zb), min(cei - 0.3, self.T)
        shape = unary_union([Point(0, z).buffer(r, 48), box(-r, z, r, self.T)] + ([box(-r, self.zb, r, z)] if feet else [])
                            + ([box(-r, min(lo, z), r, z)] if pad else []))
        band = box(-r - 1, lo, r + 1, hi)
        S = shape.intersection(band).difference(Point(0, z).buffer((self.d[i] + self.clear)/2, 48))
        q = poly_props(S)
        if q is None:
            return None
        q["P"] = np.array(P); q["zc"] = q["v"] - z
        q["contact"] = int(pad or (z - r < flo + 0.3 - 1e-6 and flo + 0.3 >= self.zb - 1e-6)) + int(self.T > hi + 1e-6)   # faces glued to the floor / top wall
        q["w"] = 2*r
        return q

    def fus_sec(self, row):
        Y, pts = row[0], row[2]
        X = np.array([p[0] for p in pts]); up = np.array([p[1] for p in pts]); lo = np.array([p[2] for p in pts])
        sel = (X >= self.xle0 - 1e-6) & (X <= self.xte0 + 1e-6)
        if sel.sum() < 3:
            sel = np.ones(len(X), bool)
        X, up, lo = X[sel], up[sel], lo[sel]
        hatch = Y < self.hatch_w/2
        segs = []
        for k in range(len(X) - 1):
            if not (hatch and self.hx0 <= (X[k] + X[k + 1])/2 <= self.hx1):
                segs.append(((X[k], up[k]), (X[k + 1], up[k + 1])))
            segs.append(((X[k], lo[k]), (X[k + 1], lo[k + 1])))
        t = 2*self.blw
        if hatch:
            q = line_props(segs, t)
        else:
            segs += [((X[0], lo[0]), (X[0], up[0])), ((X[-1], lo[-1]), (X[-1], up[-1]))]
            q = line_props(segs, t)
            ring = np.r_[np.c_[X, up], np.c_[X[::-1], lo[::-1]]]
            p = ring; qq = np.roll(p, -1, 0)
            Ae = abs(np.sum(p[:, 0]*qq[:, 1] - qq[:, 0]*p[:, 1]))/2
            q["J"] = 4*Ae*Ae*t/sum(math.dist(a, b) for a, b in segs)
        q["open"] = hatch
        return q


def build(D, G, MAT, loads, wall=True):
    """the FE model; loads: {combo: {"L": {...}, "R": {...}}} with per side "M", "R", "S": (point (X, Z), F (3), M (3)) in
    the joiner frame (GX = Y aircraft, GY = Z, GZ = X)"""
    pla, lw = MAT["pla"], MAT["lwpla"]
    m = FEModel3D()
    Ej = pla["E"]*PRINT_K
    m.add_material("pla", Ej, pla["G"]*PRINT_K, 0.35, 1e-9)
    m.add_material("lw", lw["E"], lw["G"], 0.35, 1e-9)
    m.add_material("cf", MAT["cfrp"]["E"], MAT["cfrp"]["G"], 0.3, 1e-9)
    m.add_material("rig", 2e5, 8e4, 0.3, 1e-9)
    m.add_section("arm", 500.0, 1e6, 1e6, 2e6)
    m.add_material("tie", 1000.0, 400.0, 0.3, 1e-9)
    ties = []                                             # (member, kind, side, spar, k index, length, contact info)
    nid = lambda *a: "_".join(str(x) for x in a)
    Ys = G.Y; n = len(Ys)
    sides = (1, -1)
    pt = lambda Y, Z, X: (Y, Z, X)
    def tie(name, i_node, j_node, k, L, release_j):
        A = k*L/1000.0; I = k*L**3/((3.0 if release_j else 12.0)*1000.0)
        m.add_section(name, A, I, I, 2*I)
        m.add_member(name, i_node, j_node, "tie", name)
        if release_j:
            m.def_releases(name, Rxj=True, Ryj=True, Rzj=True)
    # ---- fuselage box beam
    fn = {}
    # (the box's axis straight through the mean centroid: a kinked axis would turn the root's pitching moment into bending)
    fx, fz = np.mean([q["xc"] for q in G.fus]), np.mean([q["yc"] for q in G.fus])
    for sg in sides:
        for k in range(n):
            if sg < 0 and k == 0:
                fn[(sg, k)] = fn[(1, 0)]; continue
            q = G.fus[k]; name = nid("F", sg, k)
            m.add_node(name, *pt(sg*Ys[k], fz, fx)); fn[(sg, k)] = name
        for k in range(n - 1):
            a, b = G.fus[k], G.fus[k + 1]; sec = nid("fs", sg, k)
            m.add_section(sec, (a["A"] + b["A"])/2, (a["Iy"] + b["Iy"])/2, (a["Iz"] + b["Iz"])/2, (a["J"] + b["J"])/2)
            m.add_member(nid("FM", sg, k), fn[(sg, k)], fn[(sg, k + 1)], "lw", sec)
    m.def_support(fn[(1, 0)], True, True, True, True, True, True)
    # ---- sleeves, rods, ties
    sn = {}
    for i in (0, 1):
        tag = "MR"[i]
        ks = [k for k in range(n) if G.sl[i][k] is not None and Ys[k] >= G.gap/2 - 1e-6]   # each half from its butt face
        kmax = max(ks)
        G.kmin = ks[0]
        for sg in sides:
            for k in ks:
                q = G.sl[i][k]; P = q["P"]; zc = q["zc"] if abs(q["zc"]) >= 0.5 else 0.5
                q["zt"] = zc
                name = nid("J", tag, sg, k); m.add_node(name, *pt(sg*Ys[k], P[2] + zc, P[0])); sn[(i, sg, k)] = name
            for k in ks[:-1]:
                a, b = G.sl[i][k], G.sl[i][k + 1]; sec = nid("js", tag, sg, k)
                m.add_section(sec, (a["A"] + b["A"])/2, (a["Iy"] + b["Iy"])/2, (a["Iz"] + b["Iz"])/2, (a["J"] + b["J"])/2)
                m.add_member(nid("JM", tag, sg, k), sn[(i, sg, k)], sn[(i, sg, k + 1)], "pla", sec)
            # rod: from Y 0.5 to the root face
            rs = dict(zip(("A", "I"), (math.pi/4*(G.rods[i][0]**2 - G.rods[i][1]**2), math.pi/64*(G.rods[i][0]**4 - G.rods[i][1]**4))))
            m.add_section(nid("rd", tag), rs["A"], rs["I"], rs["I"], 2*rs["I"]) if sg == 1 else None
            kr = [k for k in range(n) if Ys[k] >= 0.5 - 1e-9]
            for k in kr:
                P = G.p0[i] + Ys[k]*G.dir[i]
                m.add_node(nid("R", tag, sg, k), *pt(sg*Ys[k], P[2], P[0]))
            for a, b in zip(kr[:-1], kr[1:]):
                m.add_member(nid("RM", tag, sg, a), nid("R", tag, sg, a), nid("R", tag, sg, b), "cf", nid("rd", tag))
            # rod <-> sleeve bearing ties (the innermost one also holds the rod's rotation: glued, it cannot spin)
            for k in [k for k in kr if k in ks]:
                lt = (Ys[min(k + 1, kmax)] - Ys[max(k - 1, 0)])/2*G.dlen[i]
                kb = KF_BEAR*Ej*lt
                name = nid("TB", tag, sg, k)
                tie(name, sn[(i, sg, k)], nid("R", tag, sg, k), kb, abs(G.sl[i][k]["zt"]), k != kr[0])
                ties.append(dict(m=name, kind="bear", i=i, sg=sg, k=k, lt=lt))
            # joiner <-> cavity glue (where the sleeve fills the cavity, and its end face on the side wall)
            for k in ks:
                q = G.sl[i][k]
                if not (q["contact"] or k == kmax):
                    continue
                lt = (Ys[min(k + 1, kmax)] - Ys[max(k - 1, 0)])/2*G.dlen[i]
                if k == kmax:
                    lt = max(lt, 1.0)
                h = nid("G", tag, sg, k); P = q["P"]
                m.add_node(h, *pt(sg*Ys[k], P[2] + q["zt"] - 1.0, P[0]))
                m.add_member(nid("GA", tag, sg, k), fn[(sg, k)], h, "rig", "arm")
                kg = lw["E"]*lt*max(1, q["contact"])
                name = nid("TG", tag, sg, k); tie(name, h, sn[(i, sg, k)], kg, 1.0, False)
                ties.append(dict(m=name, kind="glue", i=i, sg=sg, k=k, lt=lt, faces=q["contact"], w=q["w"], A=q["A"], end=k == kmax))
            # side wall: the spar channel's bearing
            if not wall:
                continue
            kw = int(np.argmin(abs(Ys - (G.bw - G.wall/2))))
            P = G.p0[i] + Ys[kw]*G.dir[i]; h = nid("W", tag, sg)
            m.add_node(h, *pt(sg*Ys[kw], P[2] + 1.0, P[0]))
            m.add_member(nid("WA", tag, sg), fn[(sg, kw)], h, "rig", "arm")
            name = nid("TW", tag, sg); tie(name, h, nid("R", tag, sg, kw), KF_BEAR*lw["E"]*G.wall, 1.0, True)
            ties.append(dict(m=name, kind="wall", i=i, sg=sg, k=kw, lt=G.wall))
        # the halves butt on the centre line (glued): forces only, no moment (conservative: the moment across goes
        # through the butt and the third part as a couple)
        # (each sleeve's own face plus half the web between them: the plate and the centre rib, down to the base)
        k0 = ks[0]
        web = (G.p0[1][0] - G.p0[0][0] - G.d[0]/2 - G.d[1]/2 - 4)*(G.plate + max(G.rib_h, G.T - G.plate - G.zb))
        Ab = G.sl[i][k0]["A"] + max(0.0, web)/2
        name = nid("TT", tag); tie(name, sn[(i, -1, k0)], sn[(i, 1, k0)], Ej*Ab/1.0, 2*Ys[k0], True)
        ties.append(dict(m=name, kind="butt", i=i, sg=1, k=k0, A=Ab))
    # ---- the third part: base on the floor (glued to it) or hanging under the sleeves; tied to each half's feet
    kb = [k for k in range(n) if Ys[k] <= G.jb_w/2 + 1e-6]
    xb = (G.jb_x[0] + G.jb_x[1])/2
    bn = {}
    for sg in sides:
        for k in kb:
            if sg < 0 and k == 0:
                bn[(sg, k)] = bn[(1, 0)]; continue
            t = G.jb_tk[k]; z = G.jb_zt - t/2
            name = nid("B", sg, k); m.add_node(name, *pt(sg*Ys[k], z, xb)); bn[(sg, k)] = name
        for a, b in zip(kb[:-1], kb[1:]):
            t = (G.jb_tk[a] + G.jb_tk[b])/2; L = G.jb_L; sec = nid("bs", sg, a)
            m.add_section(sec, L*t, t*L**3/12, L*t**3/12, L*t**3/3)
            m.add_member(nid("BM", sg, a), bn[(sg, a)], bn[(sg, b)], "pla", sec)
    zif = G.jb_zt                                         # the interface plane
    for sg in sides:
        for k in kb:
            if Ys[k] < G.gap/2 - 1e-6:
                continue
            lt = (Ys[kb[min(kb.index(k) + 1, len(kb) - 1)]] - Ys[kb[max(kb.index(k) - 1, 0)]])/2
            for i in (0, 1):
                if (i, sg, k) not in sn:
                    continue
                q = G.sl[i][k]; P = q["P"]
                h = nid("H", i, sg, k); m.add_node(h, *pt(sg*Ys[k], zif, P[0]))
                m.add_member(nid("HA", i, sg, k), bn[(sg, k)], h, "rig", "arm")
                zn = P[2] + q["zt"]; hh = max(1.0, abs(zn - zif))
                Af = 2*(G.d[i] + 4)/2*lt*G.dlen[i]
                name = nid("TF", i, sg, k); tie(name, h, sn[(i, sg, k)], Ej*Af/hh, hh, False)
                ties.append(dict(m=name, kind="foot", i=i, sg=sg, k=k, A=Af))
            if not G.hang:                                 # base glued to the floor
                h = nid("FB", sg, k); t = G.jb_tk[k]
                m.add_node(h, *pt(sg*Ys[k], G.jb_zt - t - 1.0, xb))
                m.add_member(nid("FA", sg, k), fn[(sg, k)], h, "rig", "arm")
                Afl = G.jb_L*(lt if k else lt/2)
                name = nid("TL", sg, k); tie(name, h, bn[(sg, k)], lw["E"]*Afl/1.0, 1.0, False)
                ties.append(dict(m=name, kind="floor", i=0, sg=sg, k=k, A=Afl))
    G.kb = kb
    # ---- ribs under the plate (centre, on each half, and +- rib_y), main sleeve -> rear sleeve
    kc = [G.kmin, int(np.argmin(abs(Ys - G.rib_y)))]
    for k in kc:
        for sg in sides:
            if (0, sg, k) not in sn or (1, sg, k) not in sn:
                continue
            bf = G.rib_y/2 + G.rib
            S = unary_union([box(-bf/2, -G.plate, bf/2, 0), box(-G.rib/2, -G.plate - G.rib_h, G.rib/2, -G.plate)])
            q = poly_props(S); sec = nid("rb", sg, k)
            m.add_section(sec, q["A"], q["Iy"], q["Iz"], q["A"]*min(bf, G.plate)**2/3)
            m.add_member(nid("RB", sg, k), sn[(0, sg, k)], sn[(1, sg, k)], "pla", sec)
            G.ribsec = q
    # ---- loads
    for c, LD in loads.items():
        fy = 0.0
        for sg, side in ((1, "R"), (-1, "L")):
            kr = n - 1
            for key, i in (("M", 0), ("R", 1)):
                if key not in LD[side]:
                    continue
                _, F, M_ = LD[side][key]; node = nid("R", "MR"[i], sg, kr)
                for dof, v in zip(("FX", "FY", "FZ", "MX", "MY", "MZ"), list(F) + list(M_)):
                    m.add_node_load(node, dof, v, case=c)
                fy += F[1]
            (X, Z), F, M_ = LD[side]["S"]
            h = nid("SR", sg)
            if h not in m.nodes:
                m.add_node(h, *pt(sg*G.bw, Z, X)); m.add_member(nid("SA", sg), fn[(sg, n - 1)], h, "rig", "arm")
            for dof, v in zip(("FX", "FY", "FZ", "MX", "MY", "MZ"), list(F) + list(M_)):
                m.add_node_load(h, dof, v, case=c)
            fy += F[1]
        # the fuselage's own load balances the vertical resultant, spread over its span
        nodes = sorted(set(fn.values()))
        for nd in nodes:
            m.add_node_load(nd, "FY", -fy/len(nodes), case=c)
        m.add_load_combo(c, {c: 1.0})
    m.analyze_linear(check_stability=False, check_statics=False)
    return m, ties, sn, fn


def wing_root_loads(wm, rods, combo, side):
    """the clamped wing model's root reactions as loads on the fuselage, in the joiner frame (side "L": the model's own
    wing, "R": mirrored)"""
    def tr(nd):
        F = np.array([nd.RxnFX[combo], nd.RxnFY[combo], nd.RxnFZ[combo]])
        M = np.array([nd.RxnMX[combo], nd.RxnMY[combo], nd.RxnMZ[combo]])
        F, M = -F, -M                                      # what the wing does to the fuselage
        if side == "L":
            return np.array([-F[0], F[1], -F[2]]), np.array([-M[0], M[1], -M[2]])
        return np.array([F[0], F[1], -F[2]]), np.array([-M[0], -M[1], M[2]])
    out = {}
    for tag in ("M", "R"):
        if tag in rods:
            nd = wm.nodes[f"{tag}{rods[tag]['ks'][0]}"]
            out[tag] = (None,) + tr(nd)
    nd = wm.nodes["S0"]
    out["S"] = ((-nd.Z, nd.Y),) + tr(nd)                  # (X, Z) of the shell's root axis point
    return out


def analyse(D, wm, wr, cases, rods_dd, MAT, joiner_export, wall=True):
    """the joiner model for the wing model wm (clamped root, its rods wr) at the combos cases; rods_dd: [(do, di)] x 2.
    Returns per combo the components' stress / strength ratios and details"""
    G = Joiner(D, joiner_export, rods_dd)
    loads = {c: {s: wing_root_loads(wm, wr, c, s) for s in ("L", "R")} for c in cases}
    m, ties, sn, fn = build(D, G, MAT, loads, wall)
    pla, lw, glue, gp = MAT["pla"], MAT["lwpla"], MAT["glue_lw"], MAT["glue_pla"]
    n = len(G.Y)
    res = {}
    for c in cases:
        R = dict(sleeve=0.0, sleeve_at=None, rib=0.0, bear=0.0, bear_at=None, wall=0.0, glue=0.0, glue_at=None, fus=0.0, fus_at=None, rod=0.0,
                 butt=0.0, base=0.0, feet=0.0, screws=0.0, floor=0.0)
        prof = dict(Y=G.Y, fus=np.zeros(n), sl=[np.full(n, np.nan), np.full(n, np.nan)], rod=[np.full(n, np.nan), np.full(n, np.nan)],
                    sig_sl=[np.full(n, np.nan), np.full(n, np.nan)], bear=[np.full(n, np.nan), np.full(n, np.nan)], glue=[np.full(n, np.nan), np.full(n, np.nan)])
        for name, mb in m.members.items():
            if name.startswith("BM_"):
                f = mb.f(c).flatten(); k = int(name.split("_")[2]); t = G.jb_tk[k]; L = G.jb_L
                Nn = max(abs(f[0]), abs(f[6])); Mz = max(abs(f[5]), abs(f[11])); My = max(abs(f[4]), abs(f[10]))
                sig = Nn/(L*t) + Mz*(t/2)/(L*t**3/12) + My*(L/2)/(t*L**3/12)
                R["base"] = max(R["base"], sig/(PRINT_K*pla["st_in"]))
                R["base_N"] = max(R.get("base_N", 0.0), Nn)
                continue
            if name.startswith("JM_") or name.startswith("RB_") or name.startswith("FM_") or name.startswith("RM_"):
                f = mb.f(c).flatten()
                Nn = max(abs(f[0]), abs(f[6])); T = max(abs(f[3]), abs(f[9]))
                My = max(abs(f[4]), abs(f[10])); Mz = max(abs(f[5]), abs(f[11]))
                parts = name.split("_")
                if name.startswith("JM_"):
                    i = "MR".index(parts[1]); sg = int(parts[2]); k = int(parts[3]); q = G.sl[i][k]
                    sig = Nn/q["A"] + Mz*q["cz"]/q["Iz"] + My*q["cy"]/q["Iy"]
                    r_ = sig/(PRINT_K*pla["st_in"])
                    if sg == 1:
                        prof["sl"][i][k] = f[5]; prof["sig_sl"][i][k] = sig
                    if r_ > R["sleeve"]:
                        R["sleeve"], R["sleeve_at"] = r_, ("main" if i == 0 else "rear", G.Y[k])
                elif name.startswith("RB_"):
                    q = G.ribsec
                    sig = Nn/q["A"] + Mz*q["cz"]/q["Iz"] + My*q["cy"]/q["Iy"]
                    R["rib"] = max(R["rib"], sig/(PRINT_K*pla["st_in"]))
                elif name.startswith("FM_"):
                    sg = int(parts[1]); k = int(parts[2]); q = G.fus[k]
                    sig = Nn/q["A"] + Mz*q["cz"]/q["Iz"] + My*q["cy"]/q["Iy"]
                    if sg == 1:
                        prof["fus"][k] = f[5]
                    r_ = sig/lw["st_in"]
                    if r_ > R["fus"]:
                        R["fus"], R["fus_at"] = r_, G.Y[k]
                else:
                    i = "MR".index(parts[1]); sg = int(parts[2]); k = int(parts[3]); do, di = rods_dd[i]
                    I = math.pi/64*(do**4 - di**4); A = math.pi/4*(do**2 - di**2)
                    sig = Nn/A + math.hypot(My, Mz)*do/2/I
                    if sg == 1:
                        prof["rod"][i][k] = f[5]
                    R["rod"] = max(R["rod"], sig/MAT["cfrp"]["sc"])
        for t in ties:
            f = m.members[t["m"]].f(c).flatten()
            F = math.sqrt(f[0]**2 + f[1]**2 + f[2]**2)
            i, k = t["i"], t["k"]; d = rods_dd[i][0]
            if t["kind"] == "bear":
                p = F/(d*t["lt"]); r_ = p/(PRINT_K*pla["sc"])
                if t["sg"] == 1:
                    prof["bear"][i][k] = p
                if r_ > R["bear"]:
                    R["bear"], R["bear_at"] = r_, ("main" if i == 0 else "rear", G.Y[k])
            elif t["kind"] == "butt":
                # tie local x = along Y (the butt's normal): + tension
                Nb = f[6]; p = abs(Nb)/t["A"]
                r_ = p/(PRINT_K*pla["sc"]) if Nb <= 0 else p/gp["st"]
                if r_ > R["butt"]:
                    R["butt"], R["butt_N"] = r_, Nb
            elif t["kind"] == "foot":
                fe = R.setdefault("fe", {}).setdefault(t["sg"], [0.0, 0.0]); fe[0] += F; fe[1] += t["A"]
            elif t["kind"] == "floor":
                fl = R.setdefault("fl", [0.0, 0.0]); fl[0] += F; fl[1] += t["A"]
            elif t["kind"] == "wall":
                p = F/(d*t["lt"]); R["wall"] = max(R["wall"], p/lw["sc"])
                R.setdefault("wall_p", 0.0); R["wall_p"] = max(R["wall_p"], p)
            else:
                Aface = t["A"] if t["end"] and not t["faces"] else t["w"]*t["lt"]*max(1, t["faces"])
                if t["sg"] == 1:
                    prof["glue"][i][k] = F/Aface
                gl = R.setdefault("gl", {}).setdefault((i, t["sg"]), [0.0, 0.0, 0.0])
                gl[0] += F; gl[1] += Aface; gl[2] = max(gl[2], F/Aface)
        # halves on the third part: mean glue shear over the feet; the screws alone (the glue let go): the larger of
        # the interface force per screw against an M2 in printed PLA
        nsc = max(1, len(G.js_p)//2)
        for sg, (F, A) in R.pop("fe", {}).items():
            R["feet"] = max(R["feet"], F/A/gp["tau"])
            R["screws"] = max(R["screws"], F/nsc/MAT["screw_m2"]["F"])
            R["feet_F"] = max(R.get("feet_F", 0.0), F)
        if "fl" in R:
            F, A = R.pop("fl"); R["floor"] = F/A/glue["tau"]; R["floor_A"] = A
        # glue: the mean stress over each sleeve end's glued area (a short joint: little shear lag), and the peak
        for (i, sg), (F, A, pk) in R.pop("gl", {}).items():
            r_ = F/A/min(glue["tau"], glue["st"])
            if r_ > R["glue"]:
                R["glue"], R["glue_at"], R["glue_area"], R["glue_peak"] = r_, "main" if i == 0 else "rear", A, pk
        # share of the vertical bending moment the joiner carries across the centre line (sleeves vs the fuselage box)
        # (at the halves' first station: what the butt + base couple carries across, against the fuselage box)
        k0 = G.kmin
        mf = abs(m.members[f"FM_1_{k0}"].f(c).flatten()[5])
        mj = sum(abs(m.members[f"JM_{t}_1_{k0}"].f(c).flatten()[5]) for t in "MR" if f"JM_{t}_1_{k0}" in m.members)
        R["share"] = mj/max(mj + mf, 1e-9)
        # root rotation (about the aircraft X axis) at the rod's root-face node, right side
        nd = m.nodes[f"R_M_1_{n - 1}"]
        R["root_rot"] = math.degrees(nd.RZ[c])
        R["root_dy"] = nd.DY[c]
        R["prof"] = prof
        res[c] = R
    return G, res
