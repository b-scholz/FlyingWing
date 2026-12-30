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
  [ // the servo with its tabs, dome; the cradle: block, posts, plate, flange (its plate and upright) or ear
   [[FS_CX - FSV_SIZE[0]/2, -FS_W, -FS_T/2], [FS_CX + FSV_SIZE[0]/2, 0, FS_T/2]],
   [[FS_CX - FS_TB[0]/2, -FS_TB[2] - FS_TB[1], -FS_T/2], [FS_CX + FS_TB[0]/2, -FS_TB[2], FS_T/2]],
   [[-servo_dome[0]/2, 0, -servo_dome[0]/2], [servo_dome[0]/2, servo_dome[1], servo_dome[0]/2]],
   [[ST_PX[0], ST_PY[0], ST_PZ[0]], [ST_PX[1], ST_YB, ST_PZ[1]]],
   [[ST_PX[0], ST_YB, ST_PZ[0]], [FS_CX - FS_LC/2, ST_PO, ST_PZ[1]]], [[ST_PX[0], ST_PO, -FS_T/2], [FS_CX - FS_LC/2, ST_PY[1], FS_T/2]],
   [[FS_CX + FS_LC/2, ST_YB, ST_PZ[0]], [ST_PX[1], ST_PO, ST_PZ[1]]], [[FS_CX + FS_LC/2, ST_PO, -FS_T/2], [ST_PX[1], ST_PY[1], FS_T/2]],
   [[FS_CX - FS_LC/2, ST_YB, FS_PSD > 0 ? ST_PZ[1] - 1.2 : ST_PZ[0]], [FS_CX + FS_LC/2, ST_PO, FS_PSD > 0 ? ST_PZ[1] : ST_PZ[0] + 1.2]],
   each ST_FL ? let(zf = max(st_z(ST_XE, ST_YE), st_z(ST_XE, ST_YE + 5)) + 0.3) [[[ST_XE - ST_FE, ST_YE - ST_FE, zf], [ST_XE + ST_FE, ST_YE + ST_FE, zf + ST_T]], [[FS_X0 - ST_FW, ST_YE - ST_FE, zf], [FS_X0 + 0.5, ST_YE + 6, ST_PZ[0] + 6]]]
     : [[[ST_XE - ST_ER, ST_YE - ST_ER, st_z(ST_XE, ST_YE)], [ST_XE + ST_ER, ST_YE + ST_ER, st_z(ST_XE, ST_YE) + ST_T]]]], [ST_FL, FS_ROOM, FS_SCR, ST_BV]]));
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
    G, (O, M, (x0, x1, bh, by0, dr, bz), hatch_end, boxes, (flange, room, scrape, bev)) = geometry(design, tmp_path, width)
    assert flange and room >= 1 and scrape >= -TOL                      # (the design report's own check agrees with the search)
    O, M, gx, H = np.array(O), np.array(M), np.array([g[0] for g in G]), np.array([g[1] for g in G], float)

    def free(p):                      # inside the cavity, one of the two bays or the gear dome's bore
        y = np.abs(p[:, 1])
        i, j = np.clip(p[:, 0] - gx[0], 0, len(gx) - 1.001), np.clip(y, 0, H.shape[1] - 1.001)
        a, b = i.astype(int), j.astype(int)
        u, v = (i - a)[:, None], (j - b)[:, None]
        f = H[a, b]*(1 - u)*(1 - v) + H[a + 1, b]*u*(1 - v) + H[a, b + 1]*(1 - u)*v + H[a + 1, b + 1]*u*v
        ok = (f[:, 1] > f[:, 0]) & (p[:, 2] >= f[:, 0] - TOL) & (p[:, 2] <= f[:, 1] + TOL) & (p[:, 0] > gx[0]) & (p[:, 0] < gx[-1])
        for s in (1, -1):
            q = (p*[1, s, 1] - O) @ M.T
            along = (q[:, 1] <= TOL) & (q[:, 1] >= by0)
            ahead = np.maximum(0, x0 - q[:, 0])                       # (the bay's 45 deg gable)
            ok |= along & (q[:, 0] <= x1 + TOL) & (np.abs(q[:, 2] - bz) + ahead <= bh + TOL)
            ok |= (q[:, 1] > -1) & (np.hypot(q[:, 0], q[:, 2]) <= dr + TOL)
        return ok

    def inside(p):                    # a point in one of the parts, at their seat (right side)
        q = (p - O) @ M.T
        return any(np.all((q > np.array(a) + 0.2) & (q < np.array(c) - 0.2), axis=1).any() for a, c in boxes)

    S = np.concatenate([surface(a, c) for a, c in boxes])
    edge = (S[:, 0] - x1 + 0.15 + bev) + (np.abs(S[:, 2] - bz) - bh + 0.15 + bev) > bev + 0.01       # (the cradle's bevelled aft edges)
    S = S[~(edge & (S[:, 0] > x1 - 0.2))] @ M + O
    S = S[free(S)]                    # (corners the real parts do not have)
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
