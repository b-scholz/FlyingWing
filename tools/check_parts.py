#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Checks of the exported parts (the STLs as they go to the slicer), with a diagram.

geometry   every STL: not empty, closed and consistently oriented (each edge in exactly two triangles,
           once in each direction; pairs of the same triangle facing both ways cancel), positive volume, lying on the bed (z min = 0), print height and
           footprint within the bed (straight or turned 45 deg); plus every fit / print check of the
           design report (TOO TALL, DOES NOT FIT, TOO THIN, TOO SMALL, UNSTABLE, FAIL; OUTSIDE = warning)
vase       every vase-mode part: sliced every --step mm over its print height, at the middle of the slicer's layers; each
           layer's outline, shrunk by half the part's extrusion width (as the slicers place their line: corners mitred, shrink()),
           must be ONE island, otherwise spiral mode cannot print it with one continuous line (one or two layers that lose less than
           SPECK mm2 of it pass); and it must stand on
           the layer below (spiral mode prints the outline only - a line one extrusion width wide along it):
             overhang          the line's band outside the band below grown by step x tan(--overhang, 45 deg) + half a
                               line (a line resting on half the line below holds), more than --overhang-area mm2
                               (~ 2 mm of line) in a layer; specks and jogs narrower than 3/4 line are ignored, and
                               so are short bridges, listed but not failed: an unsupported stretch held at both ends
                               <= --bridge-max (9 mm) long (a staggered slit wall stepping sideways, a rib web that
                               starts across the section), or at one end <= 4 line widths (a short cantilever: a
                               staggered web leaving the skin); the fuselage's root-face caps (beyond |Y| = bw: cut
                               off) are not checked
             enclosed void     spiral mode prints a layer's outline only: a void closed all round gets no wall. More than
                               VOID_AREA mm2 above the first 3 mm fails (a socket or a tube without its wall)
             unsupported island  a piece of the layer that touches nothing of the layer below (starts in the air)

usage: python tools/check_parts.py [geometry] [vase] [--stl stl] [--design designs/wing1860_fin_motor.scad]
                                   [--report stl/report.txt] [--out analysis] [--step 0.5] [--jobs 8]
Writes <out>/geometry_check.txt, <out>/vase_check.txt, <out>/checks.png and, for failing vase layers,
<out>/vase_failures.png (the section with its islands); exit code 1 on any failure.
"""
import argparse, concurrent.futures as cf, os, re, struct, subprocess, tempfile
import design_io as D
from functools import reduce

import numpy as np

# vase-mode parts (the part list itself comes from the design: its PARTS echo, lib/parts.scad)
VASE = ["wing", "root", "mid", "flap", "outer", "elevon", "elevon_tip", "tip", "body_nose", "body_mid", "body_tail", "body_end",
        "hatch_nose", "hatch_tail", "drop_door", "fin", "vtail", "winglet_root", "winglet"]
VASE_RE = re.compile(r"^(mid|flaperon|elevon)\d*$")       # mid2, mid3, ...; flaperon, flaperon2, ...; elevon2, ...
BODY_LW = ("body_", "hatch_", "drop_")                       # these use body_lw, every other vase part line_width
REPORT_FAIL = re.compile(r"TOO [A-Z]+|DOES NOT FIT|TOUCHES|OVERLAPS|UNSTABLE|\bFAIL")
REPORT_WARN = re.compile(r"OUTSIDE")
OVERHANG_DEG = 45.0       # largest printable overhang from vertical
OVERHANG_AREA = None      # mm2 of unsupported line per layer that counts (default: 2 mm of line, 2 lw)


def is_vase(name):
    return name in VASE or bool(VASE_RE.match(name))


def base(name):
    return re.sub(r"_(left|right)$", "", name)


def load_stl(path):
    d = open(path, "rb").read()
    if d[:5] == b"solid" and b"facet" in d[:300]:
        v = np.array(re.findall(rb"vertex\s+(\S+)\s+(\S+)\s+(\S+)", d), dtype=float)
        return v.reshape(-1, 3, 3)
    n = struct.unpack("<I", d[80:84])[0]
    a = np.frombuffer(d, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
    v = a["v"]
    # (the WebAssembly OpenSCAD writes facets that single precision has folded onto an edge: they bound nothing)
    folded = (v[:, 0] == v[:, 1]).all(1) | (v[:, 1] == v[:, 2]).all(1) | (v[:, 0] == v[:, 2]).all(1)
    return v[~folded].astype(float)


def design_params(design):
    v, _ = D.evaluate(design, {"p": "[bed, line_width, body_lw, bw]", "parts": "ALL_PARTS"})
    bed, lw, blw, bw = v["p"]
    # every printable part: sided ones as <name>_left / _right
    parts = [f"{n}_{s}" if sided else n for n, sided in v["parts"] for s in (("left", "right") if sided else ("",))]
    return [float(x) for x in bed], float(lw), float(blw), parts, float(bw)


# ---------------------------------------------------------------- geometry
def cancel_pairs(F):
    """The faces without pairs of the same triangle facing both ways (a flap without volume the exporter leaves
    where two surfaces touch along a sliver): such a pair bounds nothing, slicers drop it too."""
    k = np.argmin(F, axis=1)[:, None]
    R = np.take_along_axis(F, (k + np.arange(3)) % 3, axis=1)          # rotated: smallest vertex first, orientation kept
    fwd = R[:, 1] < R[:, 2]
    U, inv = np.unique(np.sort(F, axis=1), axis=0, return_inverse=True)
    inv = inv.ravel()
    nf, nb = np.bincount(inv[fwd], minlength=len(U)), np.bincount(inv[~fwd], minlength=len(U))
    if not np.minimum(nf, nb).any():
        return F
    keep = np.ones(len(F), bool)
    for t in np.nonzero(np.minimum(nf, nb))[0]:
        a, b = np.nonzero((inv == t) & fwd)[0], np.nonzero((inv == t) & ~fwd)[0]
        n = min(len(a), len(b))
        keep[a[:n]] = keep[b[:n]] = False
    return F[keep]


def geometry(name, path, bed):
    if not os.path.exists(path):
        return dict(name=name, ok=False, msg="missing")
    T = load_stl(path)
    if len(T) == 0:
        return dict(name=name, ok=False, msg="empty")
    # exact vertex identity (the exporter writes shared vertices bit-identical; rounding would merge the
    # sub-micron edges a mesh legitimately has and report them as open)
    V, idx = np.unique(T.reshape(-1, 3), axis=0, return_inverse=True)
    F = cancel_pairs(idx.reshape(-1, 3))
    E = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    # closed: every edge is run through as often one way as the other. (More than twice in all: bodies that touch along the edge,
    # or a body inside the part that the WebAssembly OpenSCAD wrote twice; slicers fill both.)
    lo_, hi_ = E.min(1), E.max(1)
    _, ie = np.unique(np.stack([lo_, hi_], 1), axis=0, return_inverse=True)
    turn = np.bincount(ie.ravel(), weights=np.where(E[:, 0] < E[:, 1], 1.0, -1.0))
    open_e = int((turn != 0).sum())
    vol = np.einsum("ij,ij->i", T[:, 0], np.cross(T[:, 1], T[:, 2])).sum()/6
    lo, hi = T.reshape(-1, 3).min(0), T.reshape(-1, 3).max(0)
    w, t, h = hi - lo
    fit = "straight" if (w <= bed[0] and t <= bed[1]) or (t <= bed[0] and w <= bed[1]) else \
          "turned 45°" if (w + t)/np.sqrt(2) <= min(bed[0], bed[1]) else "NO"
    errs = []
    if open_e:
        errs.append(f"not closed: {open_e} open or flipped edges")
    if vol <= 0:
        errs.append(f"volume {vol:.1f} mm³ (normals inward)")
    if abs(lo[2]) > 0.01:
        errs.append(f"not on the bed (z min {lo[2]:.2f})")
    if h > bed[2]:
        errs.append(f"too tall ({h:.1f} > {bed[2]:g})")
    if fit == "NO":
        errs.append(f"footprint {w:.0f} x {t:.0f} does not fit")
    if not is_vase(base(name)):
        gap = [z for z in np.arange(0.1, h - 0.2, 0.2) if not ((T[:, :, 2].min(1) - lo[2] < z) & (T[:, :, 2].max(1) - lo[2] > z)).any()]
        if gap:
            errs.append(f"nothing to print at {gap[0]:.1f} mm: what is above hangs in the air")
    return dict(name=name, ok=not errs, msg="; ".join(errs) or "ok", tris=len(T), vol=vol/1000, size=(w, t, h), fit=fit)


# ---------------------------------------------------------------- vase slices
def slice_loops(T, z):
    """Closed loops of the section of the closed mesh T at height z. Robust against vertices on the plane
    (they count as above it, so every cut triangle yields exactly one segment), shared edges give
    bit-identical points (computed from the lower vertex up) and every segment is oriented by its face's
    vertex order, so the loops are walked edge by edge without ambiguity where outlines touch."""
    above = T[:, :, 2] >= z
    S = T[above.any(1) & ~above.all(1)]
    if len(S) == 0:
        return []
    up = S[:, :, 2] >= z
    pts = np.zeros((len(S), 2, 2))
    for a, b in ((0, 1), (1, 2), (2, 0)):
        c = up[:, a] != up[:, b]
        A, B = S[:, a], S[:, b]
        lo = np.where((A[:, 2] < B[:, 2])[:, None], A, B); hi = np.where((A[:, 2] < B[:, 2])[:, None], B, A)
        u = (z - lo[:, 2])/np.where(c, hi[:, 2] - lo[:, 2], 1)
        P = lo[:, :2] + u[:, None]*(hi[:, :2] - lo[:, :2])
        # round the face (counter-clockwise from outside) one edge leaves the plane downwards, one upwards: the segment runs from
        # the first to the second, material on the left (no normal needed: that of a sliver is noise)
        pts[c & up[:, a], 0] = P[c & up[:, a]]; pts[c & up[:, b], 1] = P[c & up[:, b]]
    out = {}
    for p, q in zip(map(tuple, pts[:, 0]), map(tuple, pts[:, 1])):
        if p != q:
            out.setdefault(p, []).append(q)
    loops = []
    while out:
        start = next(iter(out)); loop = [start]; cur = start
        while True:
            nx = out.get(cur)
            if not nx:
                break
            q = nx.pop()
            if not nx:
                del out[cur]
            if q == start:
                break
            loop.append(q); cur = q
        if len(loop) >= 3:
            loops.append(loop)
    return loops


MITRE = 3                  # the slicers' (Clipper's) limit: a corner is mitred up to this many times the offset, a sharper one cut square


def shrink(g, d):
    """g shrunk by d the way the slicers place the line (Clipper, mitred corners): at a corner that points into the material the
    line keeps clear of the mitre's tip as well, which can pinch a wall that a round or bevelled offset leaves whole."""
    from shapely import union_all
    from shapely.geometry import Polygon
    from shapely.geometry.polygon import orient
    h = g.simplify(0.005)                               # (corners of slivers a few um long are none: the slicers simplify the outline too)
    g = h if h.is_valid and not h.is_empty else g
    s = g.buffer(-d, join_style="bevel")
    if s.is_empty:
        return s
    tips = []
    for q in getattr(g, "geoms", [g]):
        if q.geom_type != "Polygon":                    # (two outlines that only touch leave a line or a point)
            continue
        q = orient(q)                                   # material on the left of every ring
        for ring in [q.exterior, *q.interiors]:
            P = np.asarray(ring.coords)[:-1]
            P = P[np.hypot(*(P - np.roll(P, 1, 0)).T) > 1e-7]
            if len(P) < 3:
                continue
            e = np.roll(P, -1, 0) - P; e /= np.hypot(*e.T)[:, None]      # edge i: P[i] -> P[i + 1]
            a = np.roll(e, 1, 0); cr = a[:, 0]*e[:, 1] - a[:, 1]*e[:, 0]; dt = np.einsum("ij,ij->i", a, e)
            for i in np.where((cr < 0) & (np.arctan2(-cr, dt) > np.radians(10)))[0]:   # (turning right: the corner points into the material)
                n0, n1 = np.array([-a[i, 1], a[i, 0]]), np.array([-e[i, 1], e[i, 0]])
                m = n0 + n1; w = np.hypot(*m)
                if w*MITRE >= 2:                         # tip at d/cos(half the turn), w = 2 cos(half the turn)
                    c = [P[i] + 2*d*m/w**2]
                else:                                    # square: a flat side at the distance d
                    u = a[i] - e[i]; u /= np.hypot(*u); k = d*np.tan(np.arctan2(-cr[i], dt[i])/4)
                    c = [P[i] + d*n0 + k*a[i], P[i] + d*n1 - k*e[i]]
                k = Polygon([P[i], P[i] + d*n0, *c, P[i] + d*n1])
                if k.is_valid and k.area > 0:
                    tips.append(k)
    return s.difference(union_all(tips)) if tips else s


WAIST = 0.998              # of a line width: a waist this wide still counts as whole (rounding; Bambu Studio parts it at 0.99)


def layer(T, z):
    """The layer at z (even-odd filled), None if empty."""
    from shapely.geometry import Polygon
    polys = [Polygon(l).buffer(0) for l in slice_loops(T, z)]
    polys = [p for p in polys if p.area > 1e-6]
    return reduce(lambda a, b: a.symmetric_difference(b), sorted(polys, key=lambda p: -p.area)) if polys else None


def outline(g):
    """g without its enclosed voids: in spiral mode the slicers print a layer's outline only, no line goes round a void."""
    from shapely import union_all
    from shapely.geometry import Polygon
    return union_all([Polygon(q.exterior) for q in getattr(g, "geoms", [g])])


def pieces(g, lw):
    """The islands of g after shrinking by half the line width (specks no line can be laid in do not count)."""
    cut = lambda d: [q for e in [shrink(g, d)] for q in getattr(e, "geoms", [e]) if q.area > lw*lw]
    isl = cut(lw/2)
    if len(isl) > 1 and len(cut(WAIST*lw/2)) == 1:
        isl = cut(WAIST*lw/2)
    return isl


def lost(isl):
    """mm2 (of the shrunk area) of the islands beside the largest one: what spiral mode leaves out"""
    return sum(q.area for q in isl) - max((q.area for q in isl), default=0)


SPECK = 3.0                # mm2: a layer or two that lose less than this do not matter (the line above bridges it)


def broken(rows, losses):
    """The layers of rows (z, islands, area) that count as not one island: not those that only lose a SPECK, unless three or more in a row do."""
    out, run = [], []
    for r, a in [*zip(rows, losses), (None, 0)]:
        if r is not None and r[1] > 1:
            run.append((r[0], r[1], a))
            continue
        out += [(z, n) for z, n, a in run if len(run) >= 3 or a > SPECK]
        run = []
    return out


def section(T, z, lw):
    """The layer at z (even-odd filled) and its islands after shrinking by half the line width."""
    g = layer(T, z)
    return g, pieces(g, lw) if g is not None else []


def islands(T, z, lw):
    g, isl = section(T, z, lw)
    return len(isl), (g.area if g is not None else 0.0)


def band(g, lw):
    """the printed line of a vase layer: the band one line width wide inside the outline (incl. slit walls)"""
    return g.difference(g.buffer(-lw, join_style="bevel")) if g is not None else None


BRIDGE_MAX = 9.0          # mm: an unsupported stretch of line anchored at both ends up to this long is a bridge
                          # (e.g. a slit wall that steps sideways: its fused double line spans the hollow wall)


HAIR = 0.1                # mm: a short enclosed void up to this wide gets no line of its own


def without_specks(g, lw):
    """g without the enclosed voids no line goes round (the spiral prints the outline only): smaller than one line both ways
    (what a staggered slit leaves between two layers), a hair (0.02 mm) wide (two faces that should be one; slicers close
    gaps up to 0.05 mm), or at most HAIR wide and four lines long (a rib slit's end closed in on all sides). A longer
    enclosed slit stays: a rib that would not print"""
    from shapely.geometry import Polygon
    thin = lambda r, w: Polygon(r).buffer(0).buffer(-w/2).is_empty
    size = lambda r: max(r.bounds[2] - r.bounds[0], r.bounds[3] - r.bounds[1])
    small = lambda r: size(r) < lw or thin(r, 0.02) or (size(r) <= 4*lw and thin(r, HAIR))
    P = [q for q in getattr(g, "geoms", [g]) if hasattr(q, "exterior")]
    if not any(small(r) for q in P for r in q.interiors):
        return g
    from shapely.ops import unary_union
    return unary_union([Polygon(q.exterior, [r for r in q.interiors if not small(r)]) for q in P])


def support(g, gp, lw, step, deg=None, amin=None, bmax=None):
    """support_raw; an overhang is confirmed on outlines snapped to 0.1 um (the polygon difference of nearly coincident
    outlines can fail and return the whole layer as unsupported)"""
    if g is None or gp is None:
        return 0.0, 0, [], None
    g, gp = without_specks(g, lw), without_specks(gp, lw)
    r = support_raw(g, gp, lw, step, deg, amin, bmax)
    if r[0] > 0:
        from shapely import set_precision
        from shapely.errors import GEOSException
        for grid in (1e-4, 1e-3):                             # (GEOS can fail on one grid: then the next; on both: the overhang stands)
            try:
                q = support_raw(set_precision(g, grid), set_precision(gp, grid), lw, step, deg, amin, bmax)
            except GEOSException:
                continue
            if q[0] < r[0]:
                r = q
            break
    return r


def support_raw(g, gp, lw, step, deg=None, amin=None, bmax=None):
    """how the layer g stands on the layer gp below: (overhang area mm2 - unsupported line that is not a short
    bridge -, unsupported islands, bridges [span mm], the overhanging region for the diagram)"""
    deg = OVERHANG_DEG if deg is None else deg
    amin = (2*lw if OVERHANG_AREA is None else OVERHANG_AREA) if amin is None else amin
    bmax = BRIDGE_MAX if bmax is None else bmax
    from shapely.ops import unary_union
    b, bp = band(g, lw), band(gp, lw)
    allow = step*np.tan(np.radians(deg)) + lw/2      # (a line resting on half the line below holds)
    held = bp.buffer(allow, join_style="round")
    free = b.difference(held)
    sup = b.intersection(held)
    over, bridges = [], []
    for q in getattr(free, "geoms", [free]):
        if q.area <= 1e-3: continue
        r = q.minimum_rotated_rectangle
        xy = np.array(r.exterior.coords)[:4]
        sides = (np.linalg.norm(xy[1] - xy[0]), np.linalg.norm(xy[2] - xy[1]))
        span = float(max(sides))
        if q.area < lw*lw or q.area < 0.75*lw*span:      # a speck, or a jog / sliver narrower than 3/4 line (mean width
            continue                                     # area / span): the line still rests on the one below
        ends = q.buffer(lw/2).intersection(sup)
        n_end = len([e for e in getattr(ends, "geoms", [ends]) if e.area > 1e-4]) if not ends.is_empty else 0
        if n_end == 1:                                   # (one piece: held along a long edge too, which joins the two end
            k = int(np.argmax(sides))                    # anchors - count the support beyond either end along the span)
            u = (xy[k + 1] - xy[k])/sides[k]
            t = lambda G: np.array([c for e in getattr(G, "geoms", [G]) if hasattr(e, "exterior") for c in e.exterior.coords]) @ u
            tq, te = t(q), t(ends)
            n_end = int(te.min() < tq.min() - lw/4) + int(te.max() > tq.max() + lw/4)
        (bridges if (n_end >= 2 and span <= bmax) or (n_end >= 1 and span <= 4*lw) else over).append((q, span))   # (bridge / short cantilever)
    area = sum(q.area for q, _ in over)
    base = gp.buffer(allow)
    lone = [q for q in getattr(g, "geoms", [g]) if q.area > 2*lw*lw and not q.intersects(base)]
    show = unary_union([q for q, _ in over]) if area > amin else None
    return (area if area > amin else 0.0), len(lone), [sp for _, sp in bridges], show


VOID_AREA = 20.0          # mm2: an enclosed void this large above the first layers is a wall the design counts on


def vase(name, path, lw, step, deg=None, amin=None, bmax=None, xlim=None):
    from shapely.geometry import Polygon
    T = load_stl(path)
    z0, z1 = T[:, :, 2].min(), T[:, :, 2].max()
    zs = np.arange(z0 + 0.3, z1 - 0.3, step) + 1e-4            # (the slicers cut a layer at its middle: 0.1, 0.3, ... at 0.2 mm)
    rows, losses, ovh, lone, gp, worst_ov, brs, voids = [], [], [], [], None, None, [], []
    for z in zs:
        g = layer(T, z); isl = []
        if g is not None:
            h = max((Polygon(r).area for q in getattr(g, "geoms", [g]) for r in q.interiors), default=0)
            if h > 1: voids.append((z, h))
            g = outline(g); isl = pieces(g, lw)
        rows.append((z, len(isl), g.area if g is not None else 0.0)); losses.append(lost(isl))
        gs = g
        if xlim is not None and g is not None:            # (body parts: without the root-face caps beyond |Y| = bw, cut off)
            from shapely.geometry import box
            gs = g.intersection(box(-xlim, -1e4, xlim, 1e4))
            gs = gs if not gs.is_empty else None
        a_ov, n_lone, br, free = support(gs, gp, lw, step, deg, amin, bmax)
        if a_ov > 0: ovh.append((z, a_ov))
        if br: brs.append((z, len(br), max(br)))
        if n_lone: lone.append((z, n_lone))
        if free is not None and (worst_ov is None or a_ov > worst_ov[1]):
            worst_ov = (z, a_ov, g, free)
        gp = gs
    bad = broken(rows, losses)
    # (openings through the bottom layers - the rods' holes in the root face - are voids there: the layers above print their walls)
    void = [(z, a) for z, a in voids if a > VOID_AREA and z - z0 > 3]
    void = void if len(void)*step > 0.5 else []            # (one or two layers without it do not matter)
    v = dict(name=name, lw=lw, height=z1 - z0, z0=z0, rows=rows, bad=bad, overhang=ovh, unsupported=lone, bridges=brs, void=void,
             ok=not bad and not ovh and not lone and not void)
    if worst_ov is not None:                            # the worst overhang layer, for the failure diagram
        shape = lambda G: [list(q.exterior.coords) for q in getattr(G, "geoms", [G]) if q.area > 0]
        v["worst_overhang"] = dict(z=worst_ov[0] - z0, area=worst_ov[1], outline=shape(worst_ov[2]), free=shape(worst_ov[3]))
    if bad:                                             # the worst layer, for the failure diagram
        zb = max(bad, key=lambda r: r[1])[0]
        g, isl = section(T, zb, lw)
        shape = lambda G: [list(q.exterior.coords) for q in getattr(G, "geoms", [G])]
        holes = lambda G: [list(h.coords) for q in getattr(G, "geoms", [G]) for h in q.interiors]
        v["worst"] = dict(z=zb - z0, outline=shape(g), holes=holes(g), islands=[list(q.exterior.coords) for q in isl])
    return v


# ---------------------------------------------------------------- output
def plot(G, Vs, bed, out):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    C1, OK, BAD, INK, INK2, MUTED, GRID, SURF = "#2a78d6", "#1baf7a", "#e34948", "#0b0b0b", "#52514e", "#8c8b86", "#e4e3df", "#fcfcfb"
    WARN = "#eb6834"
    plt.rcParams.update({"figure.facecolor": SURF, "axes.facecolor": SURF, "savefig.facecolor": SURF, "axes.edgecolor": GRID,
                         "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "xtick.labelsize": 8,
                         "ytick.labelsize": 8, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
                         "axes.axisbelow": True, "axes.spines.top": False, "axes.spines.right": False, "font.size": 9,
                         "axes.titlesize": 11, "axes.titleweight": "bold", "axes.titlelocation": "left",
                         "axes.titlecolor": INK})
    panels = [p for p in (G, Vs) if p]
    fig, ax = plt.subplots(1, len(panels), figsize=(6.2*len(panels), 0.32*max(len(G), len(Vs)) + 1.6), squeeze=False)
    ax = list(ax[0])
    if G:
        a = ax.pop(0)
        Gs = [g for g in G if "size" in g][::-1]
        y = np.arange(len(Gs))
        a.barh(y, [g["size"][2] for g in Gs], color=[C1 if g["ok"] else BAD for g in Gs], height=0.65,
               edgecolor=SURF, linewidth=2)
        a.axvline(bed[2], color=INK2, lw=1.2, ls="--")
        a.annotate(f"bed height {bed[2]:g} mm", (bed[2], 1.0), xycoords=("data", "axes fraction"), xytext=(-4, -2),
                   textcoords="offset points", ha="right", va="top", color=INK2, fontsize=7.5)
        a.set_yticks(y, [g["name"] for g in Gs]); a.grid(axis="y", visible=False)
        for k, g in enumerate(Gs):
            lab = ("✓ " if g["ok"] else "✗ ") + (f"{g['size'][0]:.0f}×{g['size'][1]:.0f}" + (", 45°" if g["fit"] == "turned 45°" else "")
                                                 if g["ok"] else g["msg"])
            a.annotate(lab, (g["size"][2], k), xytext=(3, 0), textcoords="offset points", va="center",
                       color=INK2 if g["ok"] else BAD, fontsize=7)
        nb = sum(not g["ok"] for g in G)
        a.set_xlim(0, bed[2]*1.35)
        a.set(xlabel="print height (mm); label: footprint mm", title=f"Geometry: {len(G) - nb} ok, {nb} failed"
              + " (closed, on the bed, fits)")
    if Vs:
        a = ax.pop(0)
        Vr = Vs[::-1]
        for k, v in enumerate(Vr):
            z = np.array([r[0] for r in v["rows"]]); n = np.array([r[1] for r in v["rows"]])
            z = z - z.min() if len(z) else z
            a.scatter(z[n == 1], np.full((n == 1).sum(), k), s=4, color=OK, marker="|", linewidths=1)
            a.scatter(z[n == 0], np.full((n == 0).sum(), k), s=4, color=MUTED, marker="|", linewidths=1)
            a.scatter(z[n > 1], np.full((n > 1).sum(), k), s=40, color=BAD, marker="|", linewidths=2)
            zo = [q[0] - v["z0"] for q in v["overhang"]] + [q[0] - v["z0"] for q in v["unsupported"]]
            a.scatter(zo, np.full(len(zo), k), s=40, color=WARN, marker="|", linewidths=2)
            why = [f"{len(v['bad'])} layers with 2+ islands" if v["bad"] else "",
                   f"{len(v['overhang'])} overhanging" if v["overhang"] else "",
                   f"{len(v['unsupported'])} unsupported" if v["unsupported"] else "",
                   f"{len(v['void'])} with a void" if v["void"] else ""]
            lab = f"✓ {len(v['rows'])} layers" if v["ok"] else "✗ " + ", ".join(w for w in why if w)
            a.annotate(lab, (v["height"], k), xytext=(4, 0), textcoords="offset points", va="center",
                       color=INK2 if v["ok"] else BAD, fontsize=7)
        a.set_yticks(range(len(Vr)), [f"{v['name']} (lw {v['lw']:g})" for v in Vr]); a.grid(axis="y", visible=False)
        a.set_xlim(0, max(v["height"] for v in Vs)*1.35)
        nb = sum(not v["ok"] for v in Vs)
        a.set(xlabel="print height (mm): green one island, red two or more, orange overhang / unsupported, grey nothing left",
              title=f"Vase mode: {len(Vs) - nb} ok, {nb} failed (one island per layer, each layer on the one below)")
    fig.tight_layout(); fig.savefig(os.path.join(out, "checks.png"), dpi=130, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    # failing vase layers: the section and its islands, one panel per part (left/right mirror pairs shown once)
    F, seen = [], set()
    for v in Vs:
        if ("worst" in v or (v["overhang"] and "worst_overhang" in v)) and base(v["name"]) not in seen:
            seen.add(base(v["name"])); F.append(v)
    path = os.path.join(out, "vase_failures.png")
    if not F:
        if Vs and os.path.exists(path):           # vase check ran and passed: drop a stale failure diagram
            os.remove(path)
        return
    ISL = [C1, "#eb6834", "#6250d6", "#eda100"]
    fig, ax = plt.subplots(len(F), 1, figsize=(11, 3.2*len(F)), squeeze=False)
    for a, v in zip(ax[:, 0], F):
        if "worst" not in v:                       # overhang only: the layer and its unsupported line
            w = v["worst_overhang"]
            for o in w["outline"]:
                a.fill(*zip(*o), color=GRID, lw=0); a.plot(*zip(*o), color=MUTED, lw=0.6)
            for k, f in enumerate(w["free"]):
                a.fill(*zip(*f), color=WARN, lw=0, label="unsupported line" if k == 0 else None)
            a.set_aspect("equal"); a.grid(False); a.legend(loc="upper right", fontsize=7, frameon=False)
            a.set_title(f"{v['name']}: print height {w['z']:.2f} mm, {w['area']:.1f} mm2 of line over nothing "
                        f"(grey: the layer)")
            a.set(xlabel="mm", ylabel="mm")
            continue
        w = v["worst"]
        for o in w["outline"]:
            a.fill(*zip(*o), color=GRID, lw=0)
            a.plot(*zip(*o), color=MUTED, lw=0.6)
        for h in w["holes"]:
            a.fill(*zip(*h), color=SURF, lw=0); a.plot(*zip(*h), color=MUTED, lw=0.6)
        for k, isl in enumerate(w["islands"]):
            a.fill(*zip(*isl), color=ISL[k % len(ISL)], alpha=0.75, lw=0, label=f"island {k + 1}")
        a.set_aspect("equal"); a.grid(False)
        a.legend(loc="upper right", fontsize=7, frameon=False)
        a.set_title(f"{v['name']}: print height {w['z']:.2f} mm, {len(w['islands'])} islands after shrinking by "
                    f"{v['lw']/2:g} mm (grey: the layer)")
        a.set(xlabel="mm", ylabel="mm")
    fig.tight_layout(); fig.savefig(path, dpi=130, bbox_inches="tight", pad_inches=0.15); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", nargs="*", default=["geometry", "vase"])
    ap.add_argument("--stl", default="output/wing1860_fin_motor/stl"); ap.add_argument("--design", default="designs/wing1860_fin_motor.scad")
    ap.add_argument("--report", default=None); ap.add_argument("--out", default="output/wing1860_fin_motor/report")
    ap.add_argument("--step", type=float, default=0.5); ap.add_argument("--jobs", type=int, default=os.cpu_count())
    ap.add_argument("--overhang", type=float, default=OVERHANG_DEG, help="largest overhang from vertical (deg)")
    ap.add_argument("--overhang-area", type=float, default=None, help="unsupported line per layer that counts (mm2; default 2 line widths)")
    ap.add_argument("--bridge-max", type=float, default=BRIDGE_MAX, help="longest unsupported stretch anchored at both ends that passes as a bridge (mm)")
    ap.add_argument("--one-side", action="store_true", help="only the left one of the parts there are two of (the right one is its mirror image)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    bed, lw, blw, PARTS, bw = design_params(a.design)
    if a.one_side:
        PARTS = [p for p in PARTS if not p.endswith("_right")]
    report = a.report or os.path.join(a.stl, "report.txt")
    G, Vs, fail = [], [], False

    if "geometry" in a.what:
        with cf.ProcessPoolExecutor(a.jobs) as ex:
            G = list(ex.map(geometry, PARTS, [os.path.join(a.stl, p + ".stl") for p in PARTS], [bed]*len(PARTS)))
        lines = [f"geometry check of {a.stl}/ (bed {bed[0]:g} x {bed[1]:g} x {bed[2]:g} mm)" + ("; the right parts are the mirror images of the left ones" if a.one_side else ""), ""]
        lines += [f"{'part':20}{'result':8}{'triangles':>10}{'cm³':>9}{'W x T x H (mm)':>24}  fit / problem"]
        for g in G:
            if "size" in g:
                s = g["size"]
                lines.append(f"{g['name']:20}{'ok' if g['ok'] else 'FAIL':8}{g['tris']:>10}{g['vol']:>9.1f}"
                             f"{s[0]:>9.1f} x {s[1]:5.1f} x {s[2]:5.1f}  {g['fit'] if g['ok'] else g['msg']}")
            else:
                lines.append(f"{g['name']:20}FAIL    {g['msg']}")
        rf, rw = [], []
        if os.path.exists(report):
            for l in open(report):
                (rf if REPORT_FAIL.search(l) else rw if REPORT_WARN.search(l) else []).append(l.strip())
            lines += ["", f"design report {report}: {len(rf)} failed, {len(rw)} warnings"]
            lines += [f"  FAIL: {l}" for l in rf] + [f"  warning: {l}" for l in rw]
        else:
            lines += ["", f"design report {report} not found"]; rf = ["missing"]
        nb = sum(not g["ok"] for g in G) + len(rf)
        lines += ["", f"geometry: {'OK' if nb == 0 else f'{nb} FAILED'}"]
        fail |= nb > 0
        open(os.path.join(a.out, "geometry_check.txt"), "w").write("\n".join(lines) + "\n")
        print("\n".join(lines))

    if "vase" in a.what:
        names = [p for p in PARTS if is_vase(base(p))]
        lws = [blw if p.startswith(BODY_LW) else lw for p in names]
        with cf.ProcessPoolExecutor(a.jobs) as ex:
            Vs = list(ex.map(vase, names, [os.path.join(a.stl, p + ".stl") for p in names], lws, [a.step]*len(names),
                             [a.overhang]*len(names), [a.overhang_area]*len(names), [a.bridge_max]*len(names),
                             [bw if p.startswith("body_") else None for p in names]))
        lines = [f"vase-mode check of {a.stl}/: one island per layer, every {a.step:g} mm, section shrunk by half the line width; "
                 f"each layer's line on the one below (overhang <= {a.overhang:g} deg, unsupported islands)", ""]
        for v in Vs:
            empty = sum(1 for r in v["rows"] if r[1] == 0)
            lines.append(f"{v['name']:20}{'ok' if v['ok'] else 'FAIL':6}{len(v['rows']):5} layers  lw {v['lw']:g}"
                         + (f"  ({empty} layers vanish at the line width: thin tip / edge)" if empty else "")
                         + (f"  ({len(v['bridges'])} layers with short bridges, longest {max(b[2] for b in v['bridges']):.1f} mm)" if v["bridges"] else ""))
            for z, n in v["bad"][:12]:
                lines.append(f"{'':26}z {z - v['z0']:7.2f} mm: {n} islands")
            if len(v["bad"]) > 12:
                lines.append(f"{'':26}... {len(v['bad']) - 12} more")
            for z, ar in v["overhang"][:8]:
                lines.append(f"{'':26}z {z - v['z0']:7.2f} mm: overhang, {ar:.1f} mm2 of line (~{ar/v['lw']:.0f} mm) beyond {a.overhang:g} deg")
            if len(v["overhang"]) > 8:
                lines.append(f"{'':26}... {len(v['overhang']) - 8} more overhanging layers")
            if v["void"]:
                area = max(q[1] for q in v["void"])
                lines.append(f"{'':26}{len(v['void'])} layers from z = {v['void'][0][0] - v['z0']:.1f} mm with an enclosed void (up to {area:.0f} mm2): spiral mode prints no wall round it")
            for z, n in v["unsupported"][:8]:
                lines.append(f"{'':26}z {z - v['z0']:7.2f} mm: {n} unsupported island{'s' if n > 1 else ''} (nothing below)")
            if len(v["unsupported"]) > 8:
                lines.append(f"{'':26}... {len(v['unsupported']) - 8} more layers with unsupported islands")
        nb = sum(not v["ok"] for v in Vs)
        lines += ["", f"vase: {'OK' if nb == 0 else f'{nb} parts FAILED'}"]
        fail |= nb > 0
        open(os.path.join(a.out, "vase_check.txt"), "w").write("\n".join(lines) + "\n")
        print("\n".join(lines))

    plot(G, Vs, bed, a.out)
    print(f"diagram -> {a.out}/checks.png")
    raise SystemExit(1 if fail else 0)


if __name__ == "__main__":
    main()
