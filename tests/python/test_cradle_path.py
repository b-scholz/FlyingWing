# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The fuselage servo screwed into its servo_cradle (lib/fservo_mount.scad) can be brought into its bay with the other side's already
fitted: a search over small steps (along the hinge axis, forward, up, turned in plan) from the seat to a place under the hatch, turned by 3 deg at most."""
import json
import os
import re
import shutil
import subprocess
from collections import deque

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TOL = 0.35                # mm: boxes stand for the parts' rounded or bevelled corners, the grid for the cavity
ECHO = """
for (X = [max(-20, CAV_X0 + 1):1:tail_x - 1]) echo(str("G|", [X, [for (y = [0:1:bw]) y >= cav_a(X) - 0.02 ? [1, 0] : [cav_floor(X, y), cav_ceil(X, y)]]]));
echo(str("P|", [FS_O, [FS_EX, FS_EY, FS_EZ], [FS_X0, FS_X1, FS_BH, FS_BY0, FS_DR, FS_BZ], HT_X1,
  [ // the servo with its tabs, dome; the cradle: block (its inboard aft corner bevelled), posts, plate
   [[FS_CX - FSV_SIZE[0]/2, -FS_W, -FS_T/2], [FS_CX + FSV_SIZE[0]/2, 0, FS_T/2]],
   [[FS_CX - FS_TB[0]/2, -FS_TB[2] - FS_TB[1], -FS_T/2], [FS_CX + FS_TB[0]/2, -FS_TB[2], FS_T/2]],
   [[-servo_dome[0]/2, 0, -servo_dome[0]/2], [servo_dome[0]/2, servo_dome[1], servo_dome[0]/2]],
   [[ST_PX[0], ST_PY[0], ST_PZ[0]], [ST_PX[1] - ST_BI, ST_YB, ST_PZ[1]]],
   [[ST_PX[0], ST_YB, ST_PZ[0]], [FS_CX - FS_LC/2, ST_PO, ST_PZ[1]]], [[ST_PX[0], ST_PO, -FS_T/2], [FS_CX - FS_LC/2, ST_PY[1], FS_T/2]],
   [[FS_CX + FS_LC/2, ST_PY[0] + ST_BI, ST_PZ[0]], [ST_PX[1], ST_PO, ST_PZ[1]]], [[FS_CX + FS_LC/2, ST_PO, -FS_T/2], [ST_PX[1], ST_PY[1], FS_T/2]],
   [[FS_CX - FS_LC/2, ST_YB, FS_PSD > 0 ? ST_PZ[1] - 1.2 : ST_PZ[0]], [FS_CX + FS_LC/2, ST_PO, FS_PSD > 0 ? ST_PZ[1] : ST_PZ[0] + 1.2]]
   ], [FS_ROOM, FS_SCR, ST_BV, FS_LIP, FS_CX, FS_LC/2, (FS_T + servo_clear)/2], [for (X = [-20:1:tail_x]) fs_seat_y(X)],
  [ // the foot: wall (its bottom follows the floor), key, plate; the hatch's half width along X
   [[ST_GX - ST_GW[1] - 1, ST_TI, ST_TF + 0.5], [ST_FA, ST_TY, ST_GZ + ST_GH]], [[ST_GX - ST_GW[0], ST_TY, ST_GZ + 0.15], [ST_GX + ST_GW[0], ST_PY[0] + ST_GD - 0.15, ST_GZ + ST_GH]],
   each [for (q = ST_PL) let(z = st_z(q[0], q[1])) [[q[0] - ST_ER, q[1] - ST_ER, z], [q[0] + ST_ER, q[1] + ST_ER, z + ST_T]]]], ST_GH, [for (X = [-20:1:tail_x]) ht_wi(X)]]));
"""


def geometry(design, tmp_path, width=None):
    f = tmp_path/"t.scad"
    f.write_text(f"include <{ROOT}/designs/{design}.scad>\n" + (f"body_width = {width};\n" if width else "") + ECHO)
    out = tmp_path/"t.echo"
    subprocess.run(["node", os.path.join(ROOT, "web", "cli.mjs"), str(f), "-o", str(out), "-D", 'part="none"'], check=True, capture_output=True, timeout=300)
    t = out.read_text()
    G = [json.loads(g) for g in re.findall(r'"G\|(.*)"', t)]
    return G, json.loads(re.search(r'"P\|(.*)"', t).group(1))


def surface(a, c):
    a, c = np.array(a, float), np.array(c, float)
    g = [np.linspace(a[k], c[k], max(3, int((c[k] - a[k])/3) + 1)) for k in range(3)]
    q = np.stack(np.meshgrid(*g, indexing="ij"), -1).reshape(-1, 3)
    return q[np.any(np.isclose(q, a) | np.isclose(q, c), axis=1)]


@pytest.mark.skipif(not shutil.which("node"), reason="needs node")
@pytest.mark.parametrize("design, width", [("wing1000_fin_motor_bodyservo", None), ("wing1000_fin_winglet_rod3", None), ("wing580_fin_motor_bodyservo", None),
                                           ("wing580_fin_motor_bodyservo", 80), ("wing580_fin_motor_bodyservo", 100)])
def test_second_cradle_goes_in(design, width, tmp_path):
    G, (O, M, (x0, x1, bh, by0, dr, bz), hatch_end, boxes, (room, scrape, bev, lip, cx, lc, hz), seat, _, _, _) = geometry(design, tmp_path, width)
    assert room >= 1 and scrape >= -TOL                      # (the design report's own check agrees with the search)
    O, M, gx, H = np.array(O), np.array(M), np.array([g[0] for g in G]), np.array([g[1] for g in G], float)

    def free(p):                      # inside the cavity, one of the two bays or the gear dome's bore
        y = np.abs(p[:, 1])
        i, j = np.clip(p[:, 0] - gx[0], 0, len(gx) - 1.001), np.clip(y, 0, H.shape[1] - 1.001)
        a, b = i.astype(int), j.astype(int)
        u, v = (i - a)[:, None], (j - b)[:, None]
        f = H[a, b]*(1 - u)*(1 - v) + H[a + 1, b]*u*(1 - v) + H[a, b + 1]*(1 - u)*v + H[a + 1, b + 1]*u*v
        ok = (f[:, 1] > f[:, 0]) & (p[:, 2] >= f[:, 0] - TOL) & (p[:, 2] <= f[:, 1] + TOL) & (p[:, 0] > gx[0]) & (p[:, 0] < gx[-1])
        ok &= y <= np.interp(p[:, 0], np.arange(-20, -20 + len(seat)), seat) + TOL       # (the wall built up to the case tops)
        for s in (1, -1):
            q = (p*[1, s, 1] - O) @ M.T
            along = (q[:, 1] <= -lip + TOL) & (q[:, 1] >= by0)
            ahead = np.maximum(0, x0 - q[:, 0])                       # (the bay's 45 deg gable)
            ok |= along & (q[:, 0] <= x1 + TOL) & (np.abs(q[:, 2] - bz) + ahead <= bh + TOL)
            ahead = np.maximum(0, cx - lc - q[:, 0])                  # (the pocket for the case top: a gable ahead of it, a slope behind)
            ok |= (q[:, 1] <= TOL) & (q[:, 1] >= by0) & (q[:, 0] - cx - lc <= TOL + np.maximum(0, -q[:, 1])) & (np.abs(q[:, 2]) + ahead <= hz + TOL)
            ok |= (q[:, 1] > -1) & (np.hypot(q[:, 0], q[:, 2]) <= dr + TOL)
        return ok

    def inside(p):                    # a point in one of the parts, at their seat (right side)
        q = (p - O) @ M.T
        return any(np.all((q > np.array(a) + 0.2) & (q < np.array(c) - 0.2), axis=1).any() for a, c in boxes)

    S = np.concatenate([surface(a, c) for a, c in boxes])
    edge = (S[:, 0] - x1 + 0.15 + bev) + (np.abs(S[:, 2] - bz) - bh + 0.15 + bev) > bev + 0.01       # (the cradle's bevelled aft edges)
    S = S[~(edge & (S[:, 0] > x1 - 0.2))] @ M + O
    ok = free(S)
    assert ok.mean() > 0.97, "the servo and its cradle do not fit the bay"
    S = S[ok]                         # (corners the real parts do not have)
    other, cen = S*[1, -1, 1], S.mean(0)

    def pose(s):
        an = np.radians(3*s[3])
        R = np.array([[np.cos(an), -np.sin(an), 0], [np.sin(an), np.cos(an), 0], [0, 0, 1]])
        return R, np.array([-s[0], 0, s[2]]) - s[1]*M[1]

    def clear(s):
        R, t = pose(s)
        p = (S - cen) @ R.T + cen + t
        return free(p).all() and not inside(p*[1, -1, 1]) and not inside((other - cen - t) @ R + cen)

    start = (0, 0, 0, 0)
    assert clear(start), "the two sides touch at their seats"
    seen, todo, steps = {start}, deque([start]), 0
    moves = [(0, 1, 0, 0), (1, 0, 0, 0), (1, 1, 0, 0), (0, 0, 1, 0), (0, 0, -1, 0), (0, 0, 0, 1), (0, 0, 0, -1), (0, -1, 0, 0), (-1, 0, 0, 0), (1, 0, 0, 1), (1, 0, 0, -1)]
    while todo and steps < 40000:
        s = todo.popleft(); steps += 1
        R, t = pose(s)
        if ((S - cen) @ R.T + cen + t)[:, 0].max() < hatch_end:
            return
        for d in moves:
            u = tuple(a + b for a, b in zip(s, d))
            if u in seen or abs(u[3]) > 1 or abs(u[2]) > 8 or u[1] > 60 or u[0] < -5:
                continue
            seen.add(u)
            if clear(u):
                todo.append(u)
    pytest.fail(f"no way out of the bay past the other side ({steps} positions tried)")


@pytest.mark.skipif(not shutil.which("node"), reason="needs node")
@pytest.mark.parametrize("design, width", [("wing1000_fin_motor_bodyservo", None), ("wing1000_fin_winglet_rod3", None), ("wing580_fin_motor_bodyservo", None),
                                           ("wing580_fin_motor_bodyservo", 80), ("wing2500_winglet_motor_flaperon", None)])
def test_foot_goes_in_through_the_hatch(design, width, tmp_path):
    """servo_foot, both cradles and the other side's foot in place: from its seat up by the key's height, inboard out of the keyway and under the slot, up and out"""
    G, (O, M, _, _, boxes, _, seat, foot, gh, hatch) = geometry(design, tmp_path, width)
    O, M, gx, H = np.array(O), np.array(M), np.array([g[0] for g in G]), np.array([g[1] for g in G], float)
    X = np.arange(-20, -20 + len(hatch))
    cradle = [b for b in boxes[3:]]

    def clash(p, parts, side):        # points in a part of a side
        q = (p*[1, side, 1] - O) @ M.T
        return any(np.all((q > np.array(a) + 0.2) & (q < np.array(c) - 0.2), axis=1).any() for a, c in parts)

    def free(p):
        y = np.abs(p[:, 1])
        i, j = np.clip(np.round(p[:, 0] - gx[0]).astype(int), 0, len(gx) - 1), np.clip(np.round(y).astype(int), 0, H.shape[1] - 1)
        slot = y <= np.interp(p[:, 0], X, hatch) + 0.05
        return ((p[:, 2] >= H[i, j, 0] - 0.6) & ((p[:, 2] <= H[i, j, 1] + 0.6) | slot) & (y <= np.interp(p[:, 0], X, seat))).all()

    S = np.concatenate([surface(a, c) for a, c in foot]) @ M + O
    key = len(surface(*foot[0])), len(surface(*foot[0])) + len(surface(*foot[1]))
    body = np.concatenate([S[:key[0]], S[key[1]:]])                    # (without the key: the keyway is not among the cradle's boxes)
    assert free(body) and not clash(body, cradle, 1), "the foot does not fit at its seat"
    up, d = np.array([0, 0, gh + 0.3]), np.zeros(3)
    path = [np.array([0, 0, z]) for z in np.arange(0, gh + 0.3, 0.5)] + [up - [0, y, 0] for y in np.arange(0, 3, 0.5)]
    # under the slot: the least way inboard and forward at which all of it is below the opening
    fit = [(y, x) for y in np.arange(3, 60, 0.5) for x in np.arange(0, 20, 0.5)
           if (np.abs(S[:, 1] - y) <= np.interp(S[:, 0] - x, X, hatch) - 0.2).all()]
    assert fit, "the foot does not go through the hatch slot flat"
    y1, x1 = min(fit, key=lambda f: f[0] + f[1])
    path += [up - [x1*t, 3 + (y1 - 3)*t, 0] for t in np.linspace(0, 1, 40)] + [up - [x1, y1, -z] for z in np.arange(0, 40, 1)]
    for k, d in enumerate(path):
        p = (S if k > len(np.arange(0, gh + 0.3, 0.5)) + 6 else body) + d
        assert free(p), f"the foot touches the fuselage at {d}"
        assert not clash(p, cradle, 1) and not clash(p, cradle + foot, -1), f"the foot touches a cradle or the other foot at {d}"
