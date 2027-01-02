#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Volume mesh round the aircraft's surface grid (tools/cfd_geom.py) for OpenFOAM: boundary-layer cells marched from the surface,
tetrahedra outside them (Gmsh), a symmetry plane at Y = 0 and a hemisphere as far field.

Prisms (march): every layer moves the front along its smoothed vertex normals, so the lines fan out at convex edges (LE, blunt TE) and close
up gently in corners (fin on the fuselage, tail cone beside the base, the winglet's bend). A step that would fold a cell is retried with
smoother normals and a shorter local step. Nodes on the symmetry plane stay on it. Units mm; the file is in m.
"""
import os
import pickle
import subprocess
import sys
import tempfile

import numpy as np
from scipy.spatial import cKDTree


def _edges(T):
    E = np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]]); return np.unique(np.sort(E, axis=1), axis=0)


def _unit(v):
    return v/np.maximum(np.linalg.norm(v, axis=1), 1e-30)[:, None]


def _vnormals(P, T, S):
    """angle-weighted vertex normals, in the symmetry plane for its nodes; unit face normals"""
    a, b, c = P[T[:, 0]], P[T[:, 1]], P[T[:, 2]]; fn = _unit(np.cross(b - a, c - a)); N = np.zeros_like(P)
    for k in range(3):
        p, q, r = P[T[:, k]], P[T[:, (k + 1) % 3]], P[T[:, (k + 2) % 3]]
        w = np.arccos(np.clip(np.einsum("ij,ij->i", _unit(q - p), _unit(r - p)), -1, 1)); np.add.at(N, T[:, k], fn*w[:, None])
    N[S, 1] = 0.0
    return _unit(N), fn


def _prism_ok(P, Q, T, f=0.05):
    """per triangle: all corner volumes of the prism P -> Q positive (against the mean); the smallest relative one"""
    p, q = P[T], Q[T]; v = []
    for k in range(3):
        i, j = (k + 1) % 3, (k + 2) % 3
        v += [np.einsum("ij,ij->i", np.cross(p[:, i] - p[:, k], p[:, j] - p[:, k]), q[:, k] - p[:, k]),
              np.einsum("ij,ij->i", np.cross(q[:, i] - q[:, k], q[:, j] - q[:, k]), q[:, k] - p[:, k])]
    v = np.array(v); m = np.abs(v).mean(0); return v.min(0) > f*m, v.min(0)/np.maximum(m, 1e-30)


def _hex_ok(P, Q, C, f=0.02):
    """per quad of C: every face of the cell P -> Q, as OpenFOAM sees it (fans round the face's middle), faces away from the cell's middle"""
    p, q = P[C], Q[C]; m = (p.mean(1) + q.mean(1))/2; v = []
    for F in [(p[:, 3], p[:, 2], p[:, 1], p[:, 0]), (q[:, 0], q[:, 1], q[:, 2], q[:, 3])] + [(p[:, i], p[:, (i + 1) % 4], q[:, (i + 1) % 4], q[:, i]) for i in range(4)]:
        F = np.array(F); c = F.mean(0); A = np.zeros_like(c); ce = np.zeros_like(c); w = np.zeros(len(c))
        for i in range(4): a = np.cross(F[i] - c, F[(i + 1) % 4] - c)/2; A += a
        u = _unit(A)
        for i in range(4): a = np.einsum("ij,ij->i", np.cross(F[i] - c, F[(i + 1) % 4] - c)/2, u); ce += a[:, None]*(F[i] + F[(i + 1) % 4] + c)/3; w += a
        v.append(np.einsum("ij,ij->i", A, ce/np.maximum(w, 1e-30)[:, None] - m)/3)
    v = np.array(v); return v.min(0) > f*np.abs(v).mean(0)


def split(P, Q, C):
    """the better diagonal of the tops Q[C] of the cells P -> Q: both triangles face away from the cell's middle, and flat to each other.
    -> True where it is 0-2 (else 1-3), the smaller triangle's distance from the middle against the cell's height (<= 0: none works)"""
    q = Q[C]; m = (P[C].mean(1) + q.mean(1))/2; h = np.maximum(np.linalg.norm(q.mean(1) - P[C].mean(1), axis=1)/2, 1e-30); v = []
    for a, b in (((0, 1, 2), (0, 2, 3)), ((0, 1, 3), (1, 2, 3))):
        n = [_unit(np.cross(q[:, t[1]] - q[:, t[0]], q[:, t[2]] - q[:, t[0]])) for t in (a, b)]
        v.append(np.minimum(*[np.einsum("ij,ij->i", x, q[:, t].mean(1) - m)/h for x, t in zip(n, (a, b))]) + 0.2*np.einsum("ij,ij->i", *n) - 0.2)
    return v[0] >= v[1], np.maximum(*v)


def see(M, T, fn, S, lim=0.35, rounds=12):
    """turn the directions M that hardly see one of their faces towards that face's normal"""
    M = M.copy()
    for _ in range(rounds):
        d = np.einsum("fki,fi->fk", M[T], fn); f, k = np.where(d < lim)
        if not len(f): break
        o = np.argsort(d[f, k])[::-1]; f, k = f[o], k[o]; w = np.full(len(M), -1); w[T[f, k]] = f      # (the worst face is written last)
        b = np.where(w >= 0)[0]; M[b] += 0.25*fn[w[b]]; M[S, 1] = 0; M[b] = _unit(M[b])
    return M


def fair(V, T, S, lim=0.12, rounds=150):
    """ease corners no boundary layer can start from (a vertex normal nearly square to one of its faces: the foot of a servo bulge beside
    the tail cone): these nodes and their neighbours move towards their neighbours' mean. -> nodes, the largest move (mm)"""
    from scipy.sparse import coo_matrix
    E = _edges(T); N_ = len(V); A = coo_matrix((np.ones(len(E)*2), (np.r_[E[:, 0], E[:, 1]], np.r_[E[:, 1], E[:, 0]])), (N_, N_)).tocsr()
    A = A.multiply(1/np.maximum(A.sum(1), 1)).tocsr(); P = V.copy()
    for _ in range(rounds):
        N, fn = _vnormals(P, T, S); N = see(N, T, fn, S); d = np.einsum("fki,fi->fk", N[T], fn); b = np.zeros(N_)
        np.maximum.at(b, T.ravel(), np.repeat(d.min(1) < lim, 3).astype(float))
        if not b.any(): break
        b = np.maximum(b, 0.5*((A @ b) > 0)); b[S] = 0; P = P + 0.5*b[:, None]*(A @ P - P)
    return P, float(np.linalg.norm(P - V, axis=1).max())


def room(V, N, far, chunk=400):
    """per node the radius of the ball resting on it that touches another part of the surface ahead of it (a corner's other wall), at most far"""
    r = np.full(len(V), float(far))
    for i in range(0, len(V), chunk):
        d = V[None] - V[i:i + chunk, None]; q = np.einsum("ijk,ijk->ij", d, d); a = np.einsum("ijk,ik->ij", d, N[i:i + chunk])
        m = (a > 0.3*np.sqrt(q)) & (q > 0)
        r[i:i + chunk] = np.minimum(far, np.where(m, q/np.maximum(2*a, 1e-12), far).min(1))
    return r


def growth_for(total, h1, n, gmax):
    """growth rates that stack n layers from h1 to the heights total (at most gmax)"""
    lo, hi = np.full_like(total, 0.5), np.full_like(total, gmax); f = lambda g: np.where(np.abs(g - 1) < 1e-6, n, (g**n - 1)/np.where(np.abs(g - 1) < 1e-6, 1, g - 1))*h1
    for _ in range(50):
        m = (lo + hi)/2; up = f(m) < total; lo, hi = np.where(up, m, lo), np.where(up, hi, m)
    return hi


def crossing(F, T, chunk=200000):
    """nodes of the triangles T of the surface F that are cut by an edge of another one (sharing no node)"""
    E = _edges(T); p, q = F[E[:, 0]], F[E[:, 1]]; m, rm = (p + q)/2, np.linalg.norm(q - p, axis=1)/2
    c = F[T].mean(1); rc = np.linalg.norm(F[T] - c[:, None], axis=2).max(1); out = []
    for lo, hi in zip((0, *np.quantile(rc, (0.5, 0.8, 0.95))), (*np.quantile(rc, (0.5, 0.8, 0.95)), rc.max() + 1)):   # by size: fewer pairs to look at
        t = np.where((rc >= lo) & (rc < hi))[0]
        if not len(t): continue
        hit = cKDTree(c[t]).query_ball_point(m, rm + rc[t].max()); n = np.array([len(h) for h in hit])
        if not n.sum(): continue
        e = np.repeat(np.arange(len(E)), n); f = t[np.concatenate([np.asarray(h, int) for h in hit if len(h)])]
        ok = (T[f][:, :, None] != E[e][:, None, :]).all((1, 2)) & (np.linalg.norm(m[e] - c[f], axis=1) < rm[e] + rc[f]); e, f = e[ok], f[ok]
        for i in range(0, len(e), chunk):
            a, b = e[i:i + chunk], f[i:i + chunk]; A, B, C = (F[T[b, k]] for k in range(3)); P, D = p[a], q[a] - p[a]
            vol = lambda x, y, z: np.einsum("ij,ij->i", np.cross(x, y), z)
            n_ = np.cross(B - A, C - A); s0, s1 = np.einsum("ij,ij->i", P - A, n_), np.einsum("ij,ij->i", P + D - A, n_)
            u, v, w = vol(A - P, B - P, D), vol(B - P, C - P, D), vol(C - P, A - P, D)
            x = (s0*s1 < 0) & (((u > 0) & (v > 0) & (w > 0)) | ((u < 0) & (v < 0) & (w < 0))); out += [T[b[x]].ravel(), E[a[x]].ravel()]
    return np.unique(np.concatenate(out)) if out else np.zeros(0, int)


def tops(L, cells, flip=()):
    """the front's triangles: the tops of the last layer, each quad along its better diagonal (the quads flip: the other one)"""
    a, b, c, e = (Q := np.array([c for c in cells if len(c) == 4])).T; d = split(L[-2], L[-1], Q)[0]; d[list(flip)] ^= True
    return np.concatenate([np.array([c for c in cells if len(c) == 3], int).reshape(-1, 3), np.where(d, [a, b, c], [a, b, e]).T, np.where(d, [a, c, e], [b, c, e]).T])


def march(V, T, S, h1, growth, n, log=print, edges=None, width=1.0, tries=40, test=None, quads=None, cells=None, most=None):
    """_march; where cells fold although the normals give way, the layers are made lower there and the march starts again. most: the layers' greatest height per node"""
    full = h1*(growth**n - 1)/(growth - 1); N0, _ = _vnormals(V, T, S); E = _edges(T)
    cap = np.minimum(full, 1.5*width + 0.6*room(V, N0, 3*full)); cap = cap if most is None else np.minimum(cap, np.maximum(most, 2*h1)); L_ = np.linalg.norm(V[E[:, 0]] - V[E[:, 1]], axis=1)
    for t in range(tries):
        for _ in range(60):                                              # the height changes by at most 0.6 mm per mm along the surface
            c0 = cap.copy(); np.minimum.at(cap, E[:, 0], c0[E[:, 1]] + 0.6*L_); np.minimum.at(cap, E[:, 1], c0[E[:, 0]] + 0.6*L_)
        out, bad = _march(V, T, S, h1, growth, n, cap, edges, width, T if test is None else test, quads)
        if not len(bad) and cells is not None: bad = crossing(out[-1], tops(out, cells))    # (two parts of the front have run into each other)
        if not len(bad): return out, 0
        b = np.zeros(len(V), bool); b[bad] = True
        for _ in range(2): b[E[b[E].any(axis=1)].ravel()] = True
        cap = np.where(b, np.maximum(cap*0.6, 2*h1), cap)
    log(f"{len(bad)} nodes of folded boundary-layer cells near " + str(V[bad[:3]].round(1).tolist())); return out, len(bad)


def _march(V, T, S, h1, growth, n, cap, edges, width, TC, quads=None):
    """n layers of prisms on the surface (V, T), S: nodes on Y = 0. h1: first height; cap: the layers' height per node; edges: the neighbours the smoothing
    uses (the quads' sides, without diagonals); width: the cell width in the corners (mm) - the normals are smoothed over about as many cells
    as the layer is thick; TC: the triangles whose cells are tested (every corner of the quads); -> list of node arrays (n + 1), the nodes of folded cells"""
    E = _edges(T) if edges is None else edges; N_ = len(V); deg = np.bincount(E.ravel(), minlength=N_).astype(float)
    se = S[E].all(axis=1); ES = E[se]; degs = np.bincount(ES.ravel(), minlength=N_).astype(float)
    from scipy.sparse import coo_matrix, diags
    A = coo_matrix((np.ones(len(E)*2), (np.r_[E[:, 0], E[:, 1]], np.r_[E[:, 1], E[:, 0]])), (N_, N_)).tocsr()
    As = coo_matrix((np.ones(len(ES)*2), (np.r_[ES[:, 0], ES[:, 1]], np.r_[ES[:, 1], ES[:, 0]])), (N_, N_)).tocsr()
    A = diags(np.where(S, 0, 1/np.maximum(deg, 1))) @ A + diags(np.where(S, 1/np.maximum(degs, 1), 0)) @ As
    avg = lambda x: A @ x                                                  # mean over the neighbours (symmetry nodes: those in the plane)
    gv = growth_for(cap, h1, n, growth)
    P = V.copy(); out = [P.copy()]; loc = np.ones(N_); soft = np.zeros(N_)
    for k in range(n):
        Nv, fn = _vnormals(P, T, S)
        hk = h1*gv**k
        tot = h1*(growth**(k + 1) - 1)/(growth - 1); ns = int(np.clip(1.5*(tot/width)**2, 2 + min(10, k), 120)); ok = False
        for attempt in range(10):
            M = Nv.copy()
            for _ in range(ns*(1 + min(attempt, 4))):
                M = 0.5*M + 0.5*avg(M); M[S, 1] = 0; M = _unit(M)
            M = see(M, T, fn, S)
            # height: keep the distance to the faces in corners (the normal leans), at most 1.6
            dmin = np.full(N_, 1.0); dd = np.einsum("fki,fi->fk", M[T], fn); np.minimum.at(dmin, T.ravel(), dd.ravel())
            lean = np.clip(1/np.maximum(dmin, 0.4), 1, 1.6)
            # concave corners: shorter steps once the layer is as thick as the cells are wide
            a = avg(P); cv = np.einsum("ij,ij->i", a - P, M)            # > 0: the neighbours lie ahead (concave)
            lim = np.where(cv > 0, np.clip(1 - 0.9*cv/hk*0.5, 0.35, 1), 1.0) if k else np.ones(N_)
            H = hk*loc*lean*lim
            for _ in range(6): H = np.minimum(H*1.15, 0.5*H + 0.5*avg(H))
            Q = P + M*H[:, None]
            if k >= 4:                                                   # even out the front (not at its first layers)
                w = min(0.25, 0.02*(k - 3)); d = avg(Q) - Q; d -= np.einsum("ij,ij->i", d, M)[:, None]*M
                l = np.linalg.norm(d, axis=1); d *= np.minimum(1, 0.5*H/np.maximum(l, 1e-12))[:, None]; Q = Q + w*d
            if soft.any():                                               # nodes that folded: towards their neighbours' mean
                for _ in range(2):
                    d = avg(Q) - Q; l = np.linalg.norm(d, axis=1); Q = Q + (soft*np.minimum(1, 0.6*H/np.maximum(l, 1e-12)))[:, None]*d
            Q[S, 1] = 0.0; Q[~S, 1] = np.maximum(Q[~S, 1], 1e-3)
            good, rel = _prism_ok(P, Q, TC)
            b = np.zeros(N_); b[TC[~good].ravel()] = 1.0
            if quads is not None: b[quads[~_hex_ok(P, Q, quads)].ravel()] = 1.0
            if quads is not None and k == n - 1: b[quads[split(P, Q, quads)[1] < 0.1].ravel()] = 1.0        # (its tops are split for the tetrahedra)
            if not b.any(): ok = True; break
            worst = np.where(b)[0]
            for _ in range(3): b = np.maximum(b, 0.85*(A @ b > 0)*np.maximum(A @ b, 0.3*(A @ b > 0)))
            soft = np.minimum(1, soft + 0.35*b); loc = loc*(1 - 0.25*b)
        if not ok: return out, worst
        loc = np.minimum(1, loc*1.08); soft = np.where(soft > 0.02, 0.8*soft, 0); P = Q; out.append(P.copy())
    return out, np.zeros(0, int)


def _loop(T, S):
    """the boundary edges of the surface (all on the symmetry plane), in order"""
    E = np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]]); key = np.sort(E, axis=1)
    _, i, c = np.unique(key, axis=0, return_index=True, return_counts=True); B = E[i[c == 1]]
    nx = {int(a): int(b) for a, b in B}; s = int(B[0, 0]); o = [s]
    while nx[o[-1]] != s: o.append(nx[o[-1]])
    if len(o) != len(B): raise RuntimeError("the surface has more than one edge loop on the symmetry plane")
    return o


class Hole(RuntimeError):
    """the tetrahedra do not end at the front everywhere; tris: the front's triangles they miss"""
    def __init__(self, tris):
        super().__init__(f"Gmsh left {len(tris)} triangles of the boundary open"); self.tris = tris


def _open(K, T):
    """the triangles of T that are not the outside of the tetrahedra K"""
    f = np.sort(np.concatenate([K[:, q] for q in ((1, 2, 3), (0, 2, 3), (0, 1, 3), (0, 1, 2))]), axis=1)
    u, c = np.unique(f, axis=0, return_counts=True); u = set(map(tuple, u[c == 1].tolist())); return [t for t in map(tuple, np.sort(T, axis=1).tolist()) if t not in u]


def tets(F, T, S, R, wake, scale, log=print):
    """tetrahedra between the front (F, T) and the hemisphere of radius R; wake: (x0, x1, half span, z, half height, size).
    -> nodes (the front's first), tets, symmetry triangles, far-field triangles"""
    import gmsh
    gmsh.initialize(interruptible=False); g = gmsh.model
    try:
        gmsh.option.setNumber("General.Terminal", 0); gmsh.option.setNumber("General.NumThreads", 4)
        loop = _loop(T, S); c = np.array([(F[:, 0].min() + F[:, 0].max())/2, 0, 0.0])
        ed = np.linalg.norm(F[T] - F[np.roll(T, 1, axis=1)], axis=2).mean(1); lf = np.zeros(len(F)); ct = np.zeros(len(F))
        for k in range(3): np.add.at(lf, T[:, k], ed); np.add.at(ct, T[:, k], 1)
        lf /= np.maximum(ct, 1)
        # --- 1. the symmetry plane and the hemisphere, conforming with the front's edge loop
        g.add("outer"); geo = g.geo
        pt = {i: geo.addPoint(*F[i], lf[i]) for i in loop}
        ln = [geo.addLine(pt[a], pt[b]) for a, b in zip(loop, loop[1:] + loop[:1])]
        lc = R/6; C = geo.addPoint(c[0], 0, c[2], lc)
        cp = [geo.addPoint(c[0] + R*np.cos(a), 0, c[2] + R*np.sin(a), lc) for a in np.arange(4)*np.pi/2]; top = geo.addPoint(c[0], R, c[2], lc)
        arc = [geo.addCircleArc(cp[k], C, cp[(k + 1) % 4]) for k in range(4)]; rib = [geo.addCircleArc(cp[k], C, top) for k in range(4)]
        sph = [geo.addSurfaceFilling([geo.addCurveLoop([arc[k], rib[(k + 1) % 4], -rib[k]])]) for k in range(4)]
        sy = geo.addPlaneSurface([geo.addCurveLoop(arc), geo.addCurveLoop(ln)]); geo.synchronize()
        # size field: the distance from the front, the wake box
        def field(gm, pts):
            fd = gm.mesh.field; d = fd.add("Distance"); fd.setNumbers(d, "PointsList", pts)
            # size = s0 + 0.2 x distance, at most lc (not as a formula: Gmsh 4.15 waits for itself for ever where a MathEval field uses another one)
            m = fd.add("Threshold"); s0 = float(1.3*np.median(lf))
            for k, v in dict(InField=d, SizeMin=s0, SizeMax=lc, DistMin=0, DistMax=(lc - s0)/0.2).items(): fd.setNumber(m, k, v)
            x0, x1, yb, z, hz, s = wake; bx = []
            for q, (gx, gy, gz, sz) in enumerate(((0.25, 1.0, 1.0, s), (1.0, 1.1, 2.5, 2.2*s))):
                b = fd.add("Box")
                for k, v in dict(VIn=sz, VOut=1e6, XMin=x0, XMax=x0 + gx*(x1 - x0), YMin=-1, YMax=yb*gy, ZMin=z - hz*gz, ZMax=z + hz*gz, Thickness=40*sz).items(): fd.setNumber(b, k, v)
                bx.append(b)
            mn = fd.add("Min"); fd.setNumbers(mn, "FieldsList", [m] + bx); fd.setAsBackgroundMesh(mn)
        for o, v in (("Mesh.MeshSizeExtendFromBoundary", 0), ("Mesh.MeshSizeFromPoints", 0), ("Mesh.MeshSizeFromCurvature", 0), ("Mesh.Algorithm", 5)): gmsh.option.setNumber(o, v)
        sub = np.unique(np.r_[np.arange(0, len(F), 3), loop])
        gp = [pt[i] if i in pt else geo.addPoint(*F[i]) for i in sub]; geo.synchronize(); field(g, gp)
        for l in ln: g.mesh.setTransfiniteCurve(l, 2)
        g.mesh.generate(2)
        tag, xyz, _ = g.mesh.getNodes(); xyz = xyz.reshape(-1, 3); pos = {int(t): i for i, t in enumerate(tag)}
        gi = {}
        for i in loop: gi[int(g.mesh.getNodes(0, pt[i])[0][0])] = i
        nodes = [F]; cnt = len(F); mp = dict(gi)
        def tri_of(s):
            nonlocal cnt
            et, _, en = g.mesh.getElements(2, s); q = en[list(et).index(2)].astype(int).reshape(-1, 3); new = [t for t in np.unique(q) if int(t) not in mp]
            for t in new: mp[int(t)] = cnt; cnt += 1
            nodes.append(xyz[[pos[int(t)] for t in new]]); return np.array([[mp[int(a)] for a in r] for r in q])
        ts = tri_of(sy); tf = np.concatenate([tri_of(s) for s in sph]); X = np.concatenate(nodes); X[ts.ravel(), 1] = 0.0
        # --- 2. the closed surface as discrete entities, filled with tetrahedra
        g.add("volume"); sf = []
        allt = np.concatenate([T, ts, tf]); used = np.unique(allt)
        s = g.addDiscreteEntity(2); g.mesh.addNodes(2, s, (used + 1).tolist(), X[used].ravel().tolist())
        g.mesh.addElementsByType(s, 2, [], (allt + 1).ravel().tolist()); sf.append(s)
        gp = [g.geo.addPoint(*F[i]) for i in sub[::2]]
        v = g.geo.addVolume([g.geo.addSurfaceLoop(sf)]); g.geo.synchronize(); field(g, gp)
        gmsh.option.setNumber("Mesh.Algorithm3D", 10); gmsh.option.setNumber("Mesh.OptimizeThreshold", 0.3)
        g.mesh.generate(3)
        et, _, en = g.mesh.getElements(3, v)
        if 4 not in list(et): raise RuntimeError("Gmsh made no tetrahedra (the front folds)")
        # (Gmsh may renumber: the nodes of the closed surface are found again by their place)
        K = en[list(et).index(4)].astype(np.int64).reshape(-1, 4); tg, xy, _ = g.mesh.getNodes(); xy = xy.reshape(-1, 3); tg = tg.astype(np.int64)
        on = np.unique(K); ix = np.full(int(tg.max()) + 1, -1); ix[tg] = np.arange(len(tg)); pk = xy[ix[on]]
        dist, j = cKDTree(X[used]).query(pk); hit = dist < 1e-7*R; lut = np.full(int(tg.max()) + 1, -1)
        lut[on[hit]] = used[j[hit]]; lut[on[~hit]] = len(X) + np.arange((~hit).sum())
        if hit.sum() != len(used): raise RuntimeError(f"Gmsh changed the boundary: {hit.sum()} of {len(used)} nodes found")
        K = lut[K]; X = np.concatenate([X, pk[~hit]])
        if o := _open(K, allt): raise Hole(o)
        return X, K, ts, tf
    finally:
        gmsh.finalize()


def tets_any(*a, log=print):
    """tets, in the Python that has Gmsh (openfoam.gmsh_python)"""
    import openfoam as OF
    py = OF.gmsh_python()
    if py == sys.executable: return tets(*a, log=log)
    with tempfile.TemporaryDirectory(prefix="fwmesh_") as d:
        with open(os.path.join(d, "in"), "wb") as f: pickle.dump(a, f)
        r = subprocess.run([py, os.path.abspath(__file__), d], capture_output=True, text=True, env={k: v for k, v in os.environ.items() if not k.startswith("PYTHON")})
        if r.returncode: raise RuntimeError("Gmsh failed: " + (r.stderr or r.stdout)[-800:])
        with open(os.path.join(d, "out"), "rb") as f: ok, v = pickle.load(f)
    if not ok: raise Hole(v)
    return v


def _faces(cells_quads, cells_tris):
    return np.concatenate([cells_quads, np.c_[cells_tris, np.full(len(cells_tris), -1)]]) if len(cells_tris) else cells_quads


def _foam(fn, cls, obj, head, *blobs):
    with open(fn, "wb") as f:
        f.write((f'FoamFile\n{{\n    version 2.0;\n    format {"binary" if blobs else "ascii"};\n    arch "LSB;label=32;scalar=64";\n    class {cls};\n'
                 f'    location "constant/polyMesh";\n    object {obj};\n}}\n\n' + head).encode())
        for n, b in blobs: f.write(f"{n}\n(".encode()); f.write(b.tobytes()); f.write(b")\n")


def write_foam(d, X, layers, cells, parts, T, K, ts, tf, scale=1e-3):
    """OpenFOAM polyMesh in the folder d. X: nodes, the layers first (layers x N nodes each, then the front); cells: the surface's quads and
    triangles, one column of boundary-layer cells on each; T: the front's triangles (the outermost cells' tops are split into them),
    K: tetrahedra, ts / tf: triangles on the symmetry plane / far field. Patches: body, wing, winglet, fin, vtail (as present), symmetry, far"""
    os.makedirs(d, exist_ok=True); N = len(X) if not layers else int(cells_max(cells)) + 1
    C = np.array([list(c) + [-1]*(4 - len(c)) for c in cells]); nc = len(C); n = layers; off = n*N
    own = []; F = []; kind = []                                          # outward faces of every cell
    def put(f, o, k=0): F.append(f); own.append(o); kind.append(np.full(len(f), k))
    ids = np.arange(nc)
    def rev(f):                                                          # reversed order, the padding stays last
        t = f[:, 3] < 0; r = f[:, ::-1].copy(); r[t] = np.c_[f[t][:, [2, 1, 0]], np.full(t.sum(), -1)]; return r
    shift = lambda f, k: np.where(f < 0, -1, f + k*N)
    names = [p for p in ("body", "wing", "winglet", "fin", "vtail") if (parts == p).any()]
    pk = np.array([names.index(p) + 1 for p in parts])
    F.append(rev(C)); own.append(ids); kind.append(pk)                   # the wall
    for k in range(1, n):
        put(shift(C, k), ids + (k - 1)*nc); put(rev(shift(C, k)), ids + k*nc)
    # the outermost tops: the front's triangles, each on its cell
    lut = {}
    for i, c in enumerate(cells):
        if len(c) == 3: lut[tuple(sorted(c))] = i
        else:
            for q in ((0, 1, 2), (0, 2, 3), (0, 1, 3), (1, 2, 3)): lut[tuple(sorted(c[a] for a in q))] = i
    tc = np.array([lut[tuple(sorted(t))] for t in T.tolist()]); put(np.c_[T + off, np.full(len(T), -1)], tc + (n - 1)*nc)
    # sides
    for a in range(4):
        i = C[:, a]; m = i >= 0; j = np.where((a == 3) | (C[:, min(a + 1, 3)] < 0), C[:, 0], C[:, min(a + 1, 3)]) if a < 3 else C[:, 0]
        for k in range(n): put(np.c_[i, j, j + N, i + N][m] + k*N, ids[m] + k*nc)
    nl = n*nc; t = np.arange(len(K)) + nl
    for q in ((1, 2, 3), (0, 3, 2), (0, 1, 3), (0, 2, 1)): put(np.c_[K[:, q], np.full(len(K), -1)], t)
    F, own, kind = np.concatenate(F), np.concatenate(own), np.concatenate(kind); key = np.sort(F, axis=1)
    o = np.lexsort((own, key[:, 0], key[:, 1], key[:, 2], key[:, 3])); ks = key[o]; same = (ks[1:] == ks[:-1]).all(axis=1)
    w = np.where(same[1:] & same[:-1])[0]
    if len(w): raise RuntimeError(f"{len(w)} mesh faces with more than two cells, near {X[F[o[w[0]]]].round(2).tolist()} {F[o[w[0]:w[0] + 3]].tolist()} {own[o[w[0]:w[0] + 3]].tolist()} of {nl} layer cells, {N} x {n}")
    i1 = o[:-1][same]; i2 = o[1:][same]                                   # (own[i1] < own[i2] by the sort)
    s = np.lexsort((own[i2], own[i1])); i1, i2 = i1[s], i2[s]
    b = np.ones(len(F), bool); b[i1] = b[i2] = False; b = np.where(b)[0]
    far = set(map(tuple, np.sort(tf, axis=1).tolist())); q = b[kind[b] == 0]
    isf = np.array([F[x, 3] < 0 and tuple(sorted(F[x, :3].tolist())) in far for x in q]); kind[q] = np.where(isf, len(names) + 2, len(names) + 1)
    sy = q[~isf]; yy = np.abs(np.where(F[sy] >= 0, X[F[sy], 1], 0)).max()
    if yy > 1e-6: raise RuntimeError(f"open mesh: a boundary face {yy:.3g} mm off the symmetry plane")
    b = b[np.lexsort((own[b], kind[b]))]; order = np.r_[i1, b]; FF = F[order]; ln = np.where(FF[:, 3] < 0, 3, 4)
    flat = FF.ravel(); flat = flat[flat >= 0].astype("<i4"); of = np.r_[0, np.cumsum(ln)].astype("<i4")
    _foam(f"{d}/points", "vectorField", "points", "", (len(X), (X*scale).astype("<f8")))
    _foam(f"{d}/faces", "faceCompactList", "faces", "", (len(of), of), (len(flat), flat))
    note = f'    note "nPoints:{len(X)} nCells:{nl + len(K)} nFaces:{len(FF)} nInternalFaces:{len(i1)}";\n'
    for nm, v in (("owner", own[order]), ("neighbour", own[i2])): _foam(f"{d}/{nm}", "labelList", nm, "", (len(v), v.astype("<i4")))
    stacked(d, own[i1], own[i2], nc, nl); st = len(i1); out = []
    for a, nm in enumerate(names + ["symmetry", "far"]):
        c = int((kind[b] == a + 1).sum()); ty = "wall" if nm in names else "symmetry" if nm == "symmetry" else "patch"
        out.append(f"    {nm}\n    {{\n        type {ty};\n" + ("        inGroups (wall aircraft);\n" if ty == "wall" else "") + f"        nFaces {c};\n        startFace {st};\n    }}\n"); st += c
    _foam(f"{d}/boundary", "polyBoundaryMesh", "boundary", f"{len(out)}\n(\n" + "".join(out) + ")\n")
    return dict(cells=nl + len(K), layer_cells=nl, tets=len(K), points=len(X), patches=names)


def stacked(d, own, nei, nc, nl):
    """the face zone "stacked": the faces between the boundary-layer cells of one column. These cells are up to a thousand times longer than high and
    hang together strongly across such a face: where two processes share a column the pressure solution blows up, so decomposePar keeps
    it whole (tools/cfd.py: DECOMPOSE)"""
    z = np.where((nei < nl) & (own % nc == nei % nc))[0]
    _foam(f"{d}/faceZones", "regIOobject", "faceZones", "1\n(\n    stacked\n    {\n        type faceZone;\n        faceLabels List<label> " + f"{len(z)}\n(\n" + "\n".join(map(str, z.tolist()))
          + f"\n);\n        flipMap List<bool> {len(z)}{{0}};\n    }}\n)\n")
    return z


def cells_max(cells):
    return max(max(c) for c in cells)


def build(shape, grid, d, h1, growth=1.2, n=28, far=10.0, wake_size=None, wake=None, log=print):
    """surface grid (V, T, S of cfd_geom.Shape.grid) -> OpenFOAM polyMesh folder d; h1: first cell height (mm), far: radius / span. -> summary"""
    V, T, S = grid; h = shape.h; span, mac = h["span"], h["mac"]
    ed = np.unique(np.sort(np.array([(c[i], c[(i + 1) % len(c)]) for c in shape.cells for i in range(len(c))]), axis=1), axis=0)
    tc = np.array([[c[(i + k) % len(c)] for k in (0, 1, 2)] for c in shape.cells for i in range(len(c) if len(c) == 4 else 1)])
    quads = np.array([c for c in shape.cells if len(c) == 4])
    V, moved = fair(V, tc, S)                                             # (every corner of the quads, not only the triangles' diagonals)
    most = None
    if getattr(shape, "corner", None) is not None:                        # a V-tail's mount on the thin tail cone: full layers from both sides of that
        C, k = shape.corner; most = 2.5*span/1000 + 0.6*np.min([np.linalg.norm(V - q, axis=1) for q in C], axis=0)      # corner would meet in needles of cells
        most[k:] = np.minimum(most[k:], 0.08*shape.vee["c0"])             # (its panels' boundary layer is some 0.03 chords thick)
    L, bad = march(V, tc, S, h1, growth, n, most=most, log=log, edges=ed, width=1.2*span/1000, test=tc, quads=quads, cells=shape.cells)
    if bad: raise RuntimeError(f"{bad} nodes of folded boundary-layer cells")
    T = tops(L, shape.cells)
    F = L[-1]; N = len(V); ws = wake_size or 0.1*mac; x1 = V[:, 0].max()
    wake = wake or (x1 - 0.5*mac, x1 + 3*span, 1.08*V[:, 1].max(), float(np.median(V[:, 2])), 0.2*mac, ws)
    flip = set()
    for t in range(6):
        try: X, K, ts, tf = tets_any(F, T, S, far*span, wake, 1.0, log=log); break
        except Hole as e:                                                 # Gmsh cut a front quad's diagonal: that quad is split the other way
            if t == 5: raise
            bad = [set(x) for x in e.tris]; flip ^= {q for q in range(len(quads)) if any(b <= set(quads[q].tolist()) for b in bad)}; T = tops(L, shape.cells, flip)
    X = np.concatenate([np.concatenate(L[:-1]), X]); K, ts, tf = K + n*N, ts + n*N, tf + n*N
    # drop nodes no cell uses (the field points Gmsh was given)
    a, b, c, e = (X[K[:, i]] for i in range(4)); vol = np.einsum("ij,ij->i", np.cross(b - a, c - a), e - a); K = np.where((vol < 0)[:, None], K[:, [0, 2, 1, 3]], K)
    use = np.zeros(len(X), bool); use[:(n + 1)*N] = True; use[K.ravel()] = True; lut = np.cumsum(use) - 1
    r = write_foam(d, X[use], n, shape.cells, shape.parts, T, lut[K], lut[ts], lut[tf])
    r.update(moved=moved, height=float(np.median(np.linalg.norm(F - V, axis=1))), surface=len(shape.cells)); return r


if __name__ == "__main__":                                               # (tets_any)
    with open(os.path.join(sys.argv[1], "in"), "rb") as f_: a_ = pickle.load(f_)
    try: o_ = True, tets(*a_)
    except Hole as e_: o_ = False, e_.tris
    with open(os.path.join(sys.argv[1], "out"), "wb") as f_: pickle.dump(o_, f_, protocol=4)
