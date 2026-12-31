// =====================================================================
//  Carbon rods and hinge stations in the browser (the optimiser's last step; tools/spar_opt.py, tools/aeroelastic.py)
// =====================================================================
//  Hinges: the search of tools/aeroelastic.py - each control surface a beam (its printed shell) on its TPU hinges, loaded by the
//  air on it at V_D with 10 deg and at V_A with full throw; limits: flex web, glue, sag against the hinge gap; a surface on a
//  fuselage servo must also hold when its shaft is no bearing (a loose glue joint). The loads here are thin-airfoil ones on the lifting line's span
//  loading (the desktop: vortex lattice), scaled by NORMAL so that the supplied designs' totals agree.
//  Rods: every catalogue rod and end station that fits, by weight; strength, tip deflection and a landing on the tip from beam
//  formulas; flutter from the first bending frequency f: body-freedom flutter V = FLUTTER[0] (f MAC)^a mu^b ry^c with the mass ratio
//  mu = m / (rho S MAC) and the pitch radius of gyration ry = sqrt(Iyy / m) / MAC, fitted to 401 layouts of the eight supplied wings
//  from tools/spar_opt.py (within -11 .. +19 %), less 10 %. An estimate - `make spars` computes it.
//  gather(evalText, text, ov)   the numbers from the engine (two runs: the design, and slot depths over the span)
//  gatherOwn(text, D)           the same from one run, without the slot depths elsewhere
//  placeHinges(X, su)           {cur, uCur, best, u, isNew, faults}
//  sizeRods(X)                  {cur, list: layouts that pass, lightest first, why}
// =====================================================================
import { ASSUME, rod, loads } from "./flight.js";

export const MAT = { lwE: 1100, stZ: 7, tpuE: 26, tpuAllow: 12, tpuSt: 35, glue: 3, cfE: 120000, cfC: 900 };   // as tools/fem_wing.py MAT (N/mm2)
export const RODS_MAIN = [[3, 0], [4, 3], [4, 0], [5, 3], [5, 0], [6, 4], [8, 6], [10, 8], [12, 10], [14, 12], [14, 10], [16, 14], [16, 12], [18, 16], [18, 14], [20, 18], [20, 16]];
export const RODS_REAR = [[1.5, 0], [2, 0], [3, 2], [3, 0], [4, 2], [5, 3], [6, 4], [8, 6]];
export const FLUTTER = [0.9 * Math.exp(3.352), 1.064, 0.351, 1.92];
export const REVERSAL = [5, 0.05, 1.25];                          // roll reversal: lift slope of a strip, elastic axis behind the quarter chord (/ chord), divisor (see rodModel)
export const NORMAL = 0.8, MARGIN = 1.2, DEFL = 8, VTIP = 3;
const GAP_MAX = 1.5, END_MAX = 0.75, G0 = 9.81, RAD = Math.PI / 180;
const sum = (a) => a.reduce((s, v) => s + v, 0);
const lin = (a, b, n) => Array.from({ length: n + 1 }, (_, i) => a + (b - a) * i / n);
function interp(x, xs, ys) {
  if (x <= xs[0]) return ys[0];
  const n = xs.length - 1; if (x >= xs[n]) return ys[n];
  let a = 0, b = n; while (b - a > 1) { const m = (a + b) >> 1; if (xs[m] <= x) a = m; else b = m; }
  return ys[a] + (ys[b] - ys[a]) * (x - xs[a]) / (xs[b] - xs[a]);
}

// ---------------------------------------------------------------- the numbers from the engine
export const SNIPPET = `
STR_END = winglet ? S + winglet_stub : S;
function STR_P(r, s) = [for (q = r) let(p = to3d(q, s)) [p[0], p[1]]];
function STR_SURF(n, a, b, free, tq) = [n, a, b, tq ? 1 : 0, free, [for (k = [0:24]) let(s = lerp(a + 0.01, b - 0.01, k/24)) [s, chord(s), xte(s) - hinge_x_mm(s), STR_P(elevon_ring(s), s)]]];
STR_TXT = str([[["s2", s2], ["s3", s3], ["S", S], ["S_END", STR_END], ["bw", bw], ["lw", line_width], ["slit", slit_w], ["tslit", tube_slit_w], ["clear", spar_clearance],
   ["ribgrid", ribgrid], ["winglet", winglet ? 1 : 0], ["two", two_sec ? 1 : 0], ["tip_cap", tip_cap_len], ["cap", elevon_cap], ["gap", hinge_gap], ["w", HS_W], ["sw", HS_SW],
   ["taper", HS_TAPER], ["slh", SL_H], ["slot", hinge_slot[1]], ["web", hinge_tpu[1]], ["flex", hinge_tpu[2]], ["servo", WS ? (HP_S0 + HP_S1)/2 : 0], ["servoL", (HP_S1 - HP_S0)/2 + 0.5], ["throw", elevon_throw],
   ["cosL", HAX_L/norm([HINGE_X1 - HINGE_X0, HAX_L])], ["main_end", main_spar_end], ["rear_end", rear_spar_end], ["rear_hi", REAR_HI], ["EL_S0", EL_S0], ["EL_S1", EL_S1], ["FP_S0", flaperon ? FP_S0 : 0],
   ["FP_S1", flaperon ? FP_S1 : 0], ["fp", flaperon ? 1 : 0], ["WL_M", winglet ? WL_M : 0], ["servo_m", WS ? servo_mass + servo_box_mass : 0]],
  concat(FREE ? [] : [STR_SURF("elevon", EL_S0, EL_S1, HS_FREE, FS && !flaperon)], flaperon ? [STR_SURF("flaperon", FP_S0, FP_S1, HS_FREEF, true)] : []),
  EL_PIN ? EL_PIN_Z : [], concat(EL_TWO ? EL_JS : [], WJ), [for (i = [0:1:HS_N - 1]) [hs_s(i), hs_depth("wing", i), hs_depth("elevon", i), hs_gap(i)]],
  [for (k = [0:40]) let(s = STR_END*k/40, r = STR_P(has_face(s) && s <= EL_S1 ? wing_ring(s) : foil_ring(s), s)) [s, chord(s), thick(spar_chord_f(0, s), s), thick(spar_chord_f(1, s), s), r]],
  [for (i = [0:NWS]) ITEMS[i][0]], WSEC, [for (q = LL_G) [q[0] - bw, q[8]]]]);
`;
const GRID = "[for (k = [0:80]) k/80]";
// evalText(text, names) -> the values; designOf(overrides) -> the design text; D: the report's numbers of the same design
const parse = (t) => JSON.parse(t.replace(/undef/g, "null").replace(/\b(nan|-?inf)\b/g, "null"));
export async function gather(evalText, designOf, ov, D) {
  const [a, b] = await Promise.all([evalText(designOf(ov) + SNIPPET), evalText(designOf({ ...ov, hinge_stations: GRID, flaperon_hinge_stations: GRID }) + SNIPPET)]);
  return assemble(parse(a), parse(b)[4], D);
}
// from one run (its STR_TXT): the slot depths at the design's own hinges only - enough to judge them, not to move them
export const gatherOwn = (text, D) => assemble(parse(text), null, D);
function assemble([scal, surf, pins, joints, hinges, st, wm, wsec, ld], depth, D) {
  const sc = Object.fromEntries(scal);
  const X = { sc, D, pins, joints, wm, wsec, ld: ld.sort((p, q) => p[0] - q[0]), st: st.map(([s, c, tm, tr, ring]) => ({ s, c, tm, tr, ...section(ring, sc.lw) })), surf: [] };
  let at = depth?.length;
  for (const [name, s0, s1, fs, free, sts] of surf) {                 // (depth: the flaperon's stations first, then the elevon's)
    at -= 81;
    const S = { name, s0, s1, fs: !!fs, dep: depth ? depth.slice(at, at + 81) : hinges.filter((h) => h[0] >= s0 && h[0] <= s1).sort((p, q) => p[0] - q[0]), st: sts.map(([s, c, cf, ring]) => ({ s, c, cf, ...section(ring, sc.lw) })) };
    S.hs = hinges.filter((h) => h[0] >= s0 && h[0] <= s1).map((h) => h[0]);
    S.free = free.map(([p, q], j) => { const z = S.hs.map((h) => zone(sc, h)).filter((u) => u[1] > p && u[0] < q); const lo = S.fs && j === 0 ? p : Math.min(p, ...z.map((u) => u[0])), wj = joints.find((q) => q > s0 + 5 && q < s1 - 5 && q <= lo && lo < q + sc.slh + 1);
      return [wj === undefined ? lo : wj + sc.slh + 1, Math.max(q, ...z.map((u) => u[1]))]; });
    X.surf.push(S);
  }
  return X;
}
// thin closed wall t along the ring: second moment about the horizontal axis, farthest fibre, perimeter, enclosed area
export function section(ring, t) {
  let A = 0, Sy = 0, Syy = 0, O = 0; const n = ring.length;
  for (let i = 0; i < n; i++) { const [x0, y0] = ring[i], [x1, y1] = ring[(i + 1) % n], L = Math.hypot(x1 - x0, y1 - y0); O += (x0 * y1 - x1 * y0) / 2; A += t * L; Sy += t * L * (y0 + y1) / 2; Syy += t * L * (y0 * y0 + y0 * y1 + y1 * y1) / 3; }
  const yc = Sy / A, ys = ring.map((p) => p[1]);
  return { I: Syy - A * yc * yc, cy: Math.max(Math.max(...ys) - yc, yc - Math.min(...ys)), per: A / t, area: Math.abs(O) };
}
function gauss(A, b) {
  const n = b.length, M = A.map((r, i) => [...r, b[i]]);
  for (let i = 0; i < n; i++) { let p = i; for (let k = i + 1; k < n; k++) if (Math.abs(M[k][i]) > Math.abs(M[p][i])) p = k; [M[i], M[p]] = [M[p], M[i]];
    for (let k = i + 1; k < n; k++) { const f = M[k][i] / M[i][i]; if (f) for (let j = i; j <= n; j++) M[k][j] -= f * M[i][j]; } }
  const x = new Array(n); for (let i = n - 1; i >= 0; i--) { let s = M[i][n]; for (let j = i + 1; j < n; j++) s -= M[i][j] * x[j]; x[i] = s / M[i][i]; } return x;
}
const zone = (sc, s) => [s - sc.w / 2 - sc.sw - 1 - sc.taper, s + sc.w / 2 + sc.sw + 1];

// ---------------------------------------------------------------- a beam in bending: nodes z, DOFs (u, psi) per node, half bandwidth 3
// K[i][d]: the entry (i, i - d) of the symmetric matrix; solved by a banded LDL^T
function beam(z, EI) {
  const n = z.length, K = Array.from({ length: 2 * n }, () => [0, 0, 0, 0]);
  for (let e = 0; e < n - 1; e++) {
    const L = z[e + 1] - z[e], k = EI[e] / L ** 3, o = 2 * e, m = [[12, 6 * L, -12, 6 * L], [6 * L, 4 * L * L, -6 * L, 2 * L * L], [-12, -6 * L, 12, -6 * L], [6 * L, 2 * L * L, -6 * L, 4 * L * L]];
    for (let i = 0; i < 4; i++) for (let j = 0; j <= i; j++) K[o + i][i - j] += k * m[i][j];
  }
  return K;
}
function factor(K) {
  const n = K.length, L = K.map((r) => r.slice());
  for (let i = 0; i < n; i++) for (let d = 3; d >= 0; d--) {
    const j = i - d; if (j < 0) continue;
    let v = K[i][d];
    for (let p = Math.max(0, i - 3); p < j; p++) if (j - p <= 3) v -= L[i][i - p] * L[p][0] * L[j][j - p];
    L[i][d] = d ? v / L[j][0] : v;
  }
  return L;
}
function solve(L, f) {
  const n = L.length, x = f.slice();
  for (let i = 0; i < n; i++) for (let d = 1; d <= 3 && d <= i; d++) x[i] -= L[i][d] * x[i - d];
  for (let i = 0; i < n; i++) x[i] /= L[i][0];
  for (let i = n - 1; i >= 0; i--) for (let d = 1; d <= 3 && d <= i; d++) x[i - d] -= L[i][d] * x[i];
  return x;
}

// ---------------------------------------------------------------- hinges
// share of the lift on the last part e of the chord (flat plate), and the normal force there per rad of flap deflection (/ q c)
const flapShare = (e) => { const t = Math.acos(1 - 2 * (1 - e)); return (Math.PI - t - Math.sin(t)) / Math.PI; };
const cnMemo = new Map();
function flapNormal(e) {
  const key = Math.round(e * 500); if (cnMemo.has(key)) return cnMemo.get(key);
  const th = Math.acos(1 - 2 * (1 - e)), N = 400; let m = 0;
  for (let i = 0; i < N; i++) {
    const t = th + (Math.PI - th) * (i + 0.5) / N;
    m += 4 * ((Math.PI - th) / Math.PI * (1 + Math.cos(t)) / Math.sin(t) + Math.log(Math.abs(Math.sin((t + th) / 2) / Math.sin((t - th) / 2))) / Math.PI) * Math.sin(t) / 2 * (Math.PI - th) / N;
  }
  cnMemo.set(key, m); return m;
}
// load per mm of span on the surface (N/mm): the angle of attack of n = 1 kept, the surface deflected by deg
export function surfaceLoads(X, S) {
  const { D, sc } = X, r = D.sc, W = r.AUW / 1000 * G0, area = r.AREA / 1e6, T = D.tables.load.filter((q) => q[0] > sc.bw).sort((p, q) => p[0] - q[0]), y = T.map((q) => q[0] - sc.bw);
  const va = Math.min(r.V_STALL * Math.sqrt(ASSUME.nlim), ASSUME.vd);
  // the elevon's own lift from the lifting line (less than the two-dimensional one near the tip); its flat-plate part shrinks by the difference
  const ly = X.ld.map((q) => q[0]), lc = X.ld.map((q) => q[1]), cl2 = (e) => { const t = Math.acos(1 - 2 * (1 - e)); return 2 * (Math.PI - t + Math.sin(t)); };
  // (a flaperon: not in the lifting line; beside the undeflected elevon its load falls to half, over about a third of the chord)
  const own = (s, e, c) => (S.name === "elevon" ? flapNormal(e) - Math.max(0, cl2(e) - interp(s, ly, lc)) * flapShare(e) : flapNormal(e) * (1 - 0.5 * Math.exp(-3 * (S.s1 - s) / c)));
  return [[ASSUME.vd, 10], [va, Math.min(sc.throw, 20)]].map(([V, deg]) => {
    const q = 0.5 * ASSUME.rho * V * V, CL = W / (q * area), cl = T.map((t) => t[3] + (CL - r.cl_design) * t[4]);
    return S.st.map(({ s, c, cf }) => q * 1e-6 * c * (interp(s, y, cl) * flapShare(cf / c) + NORMAL * deg * RAD * own(s, cf / c, c)));
  });
}
function surfaceBeam(X, S, ld, hs, bearing) {
  const { sc } = X, n0 = Math.ceil((S.s1 - S.s0) / 8), z = [...new Set([...lin(S.s0, S.s1, n0), ...hs])].sort((a, b) => a - b).filter((v, i, a) => i === 0 || v - a[i - 1] > 0.05 || hs.includes(v));
  const xs = S.st.map((q) => q.s), Is = S.st.map((q) => q.I), za = z.map((v) => v / sc.cosL), n = z.length;
  const K = beam(za, z.slice(1).map((v, i) => MAT.lwE * interp((v + z[i]) / 2, xs, Is)));
  const kh = 12 * MAT.tpuE * (sc.w * sc.web ** 3 / 12) / sc.flex ** 3, ih = hs.map((h) => z.indexOf(h));
  for (const i of ih) K[2 * i][0] += kh;
  if (S.fs && bearing) K[0][0] += 50;
  const L = factor(K);
  return ld.map((q) => {
    const f = new Array(2 * n).fill(0);
    for (let i = 0; i < n; i++) f[2 * i] = interp(z[i], xs, q) * ((z[Math.min(n - 1, i + 1)] - z[Math.max(0, i - 1)]) / 2);
    const x = solve(L, f), u = x.filter((_, i) => i % 2 === 0), P = ih.map((i) => Math.abs(u[i]) * kh);
    return { sag: Math.max(...u.map(Math.abs)), web: Math.max(...P) * 3 * sc.flex / (sc.w * sc.web ** 2), glue: Math.max(...P.map((p, i) => p / (2 * sc.w * Math.max(0.5, Math.min(...depthAt(S, hs[i]).slice(0, 2)))))) };
  });
}
const depthAt = (S, s) => { const xs = S.dx ??= S.dep.map((d) => d[0]); return [1, 2, 3].map((k) => interp(s, xs, (S.dc ??= [1, 2, 3].map((j) => S.dep.map((d) => d[j])))[k - 1])); };
// utilisation: 1 = the flex web, the glue or the hinge gap at its limit
export function utilisation(X, S, hs, ld = surfaceLoads(X, S)) {
  let u = 0;
  for (const r of surfaceBeam(X, S, ld, hs, true)) u = Math.max(u, r.sag / X.sc.gap, r.web / MAT.tpuAllow, r.glue / MAT.glue);
  if (S.fs) for (const r of surfaceBeam(X, S, ld, hs, false)) u = Math.max(u, r.web / MAT.tpuSt, r.glue / MAT.glue);
  return u;
}
function spread(S, hs) {
  const even = (S.s1 - S.s0) / hs.length, mid = Math.max(...hs.slice(1).map((h, i) => h - hs[i])), ends = Math.max(hs[0] - S.s0, S.s1 - hs[hs.length - 1]);
  return Math.max(0, mid / (GAP_MAX * even) - 1) + Math.max(0, ends / (END_MAX * even) - 1);
}
export function placeHinges(X, S) {
  const { sc } = X, cur = S.hs.slice().sort((a, b) => a - b), ld = surfaceLoads(X, S), full = 0.6 * sc.slot, least = 2 * S.free.length;
  const L = sc.servoL, all = [...(S.name === "elevon" ? X.pins.map(([a, b]) => [a - 3, b + 3]) : []), 
    ...(sc.servo && !S.fs ? [[sc.servo - L, sc.servo + L]] : [])];
  const zc = cur.map((h) => zone(sc, h)), bans = [...all.filter(([a, b]) => !zc.some((z) => z[1] > a && z[0] < b)),
    ...X.joints.filter((j) => j > S.s0 + 5 && j < S.s1 - 5).map((j) => [j - 1, j + sc.slh + 1])];   // (a slot in a joint's sleeve cuts the part apart)
  const own = cur.map((h) => depthAt(S, h)), dmin = [Math.min(full, ...own.map((d) => d[0])), Math.min(full, ...own.map((d) => d[1])), Math.min(sc.lw, ...own.map((d) => d[2]))];
  const clash = (hs) => {                                                   // mm by which a layout misses the rules; 0: allowed
    const z = hs.map((h) => zone(sc, h)); let t = 0;
    for (let i = 1; i < z.length; i++) t += Math.max(0, z[i - 1][1] + 2 - z[i][0]);
    z.forEach((q, i) => {
      t += Math.min(...S.free.map(([a, b]) => Math.max(0, a - q[0]) + Math.max(0, q[1] - b)));
      for (const [a, b] of bans) t += Math.max(0, Math.min(q[1] - a, b - q[0]));
      depthAt(S, hs[i]).forEach((d, k) => { t += 10 * Math.max(0, dmin[k] - d - 1e-6); });
    });
    for (const [a, b] of S.free) t += 20 * Math.max(0, 2 - z.filter((q) => q[0] >= a - 1e-6 && q[1] <= b + 1e-6).length) * (t < 1e-9 ? 1 : 0);
    return t < 1e-6 ? 0 : t;
  };
  const search = (n) => {
    const memo = new Map(), cost = (hs) => { const k = hs.join(); if (!memo.has(k)) memo.set(k, clash(hs) ? 1e9 : utilisation(X, S, hs, ld) + spread(S, hs)); return memo.get(k); };
    const lo = S.free[0][0], hi = S.free[S.free.length - 1][1], move = (hs, i, d) => { const t = hs.slice(); t[i] = Math.min(hi, Math.max(lo, t[i] + d)); return t.sort((a, b) => a - b); };
    const z0 = zone(sc, 0), rg = S.free.map(([a, b]) => [a - z0[0], b - z0[1]]), cnt = rg.map(() => 2);
    while (sum(cnt) < n) { const w = rg.map(([a, b], j) => (b - a) / cnt[j]); cnt[w.indexOf(Math.max(...w))]++; }
    const seed = (g) => rg.flatMap(([a, b], j) => lin(0, 1, cnt[j] - 1).map((t) => Math.round(a + 0.5 + (b - a - 1) * t ** g)));
    let best = [1e9, null];
    for (let hs of [...(n === cur.length ? [cur] : []), ...[1, 0.7, 1.4].map(seed)]) {
      for (let k = 0; k < 80 && cost(hs) >= 1e9; k++) {
        const ts = hs.flatMap((_, i) => [1, -1, 4, -4, 12, -12, 30, -30].map((d) => move(hs, i, d))), c = ts.map(clash), j = c.indexOf(Math.min(...c));
        if (c[j] >= clash(hs) - 1e-9) break;
        hs = ts[j];
      }
      let c = cost(hs); if (c >= 1e9) continue;
      for (const step of [32, 16, 8, 4, 2, 1]) for (let go = true; go;) {
        go = false;
        for (let i = 0; i < n; i++) for (const d of [step, -step]) { const t = move(hs, i, d), ct = cost(t); if (ct < c - 1e-4) { hs = t; c = ct; go = true; } }
      }
      if (c < best[0]) best = [c, hs];
    }
    return best[1] && { hs: best[1], u: utilisation(X, S, best[1], ld), sp: spread(S, best[1]) };
  };
  const uCur = utilisation(X, S, cur, ld), spCur = spread(S, cur), bad = clash(cur) > 0 || cur.length < least, n0 = Math.max(cur.length, least);
  let r = search(n0);
  for (let k = 1; k <= 4 && r && r.u > 1; k++) { const p = search(n0 + k); if (p && p.u < r.u - 0.05) r = p; }
  const isNew = !!r && (bad || r.u + r.sp <= uCur + spCur - 0.05);
  const frac = (s) => (s - S.s0) / (S.s1 - sc.cap - S.s0);
  return { name: S.name, param: S.name === "elevon" ? "hinge_stations" : "flaperon_hinge_stations", cur, uCur, isNew, best: isNew ? r.hs : cur, u: isNew ? r.u : uCur, loads: ld,
    value: isNew ? `[${r.hs.map((h) => frac(h).toFixed(4)).join(", ")}]` : null,
    faults: [...(uCur > 1 ? ["overloaded"] : []), ...(spCur > 0.05 ? ["unevenly spread"] : []), ...(bad ? ["a slot where none may be"] : [])] };
}

// ---------------------------------------------------------------- rods
const gpm = ([d, b]) => Math.PI / 4 * (d * d - b * b) * ASSUME.cfrpRho * 1000;
const inertia = ([d, b]) => Math.PI / 64 * (d ** 4 - b ** 4);
export function rodModel(X) {
  const { sc, D, st } = X, r = D.sc, LD = loads(D), z = lin(0, sc.S_END, 40), M = {};
  const xs = st.map((q) => q.s), at = (k) => (s) => interp(s, xs, st.map((q) => q[k])), I = at("I"), cy = at("cy"), c = at("c");
  const mom = LD.cases.map((q) => z.map((s) => Math.abs(LD.moment(q.n, q.CL, sc.bw + s))));    // limit load, N mm
  // mass per mm of the bare wing (sections by perimeter, control surfaces, rods left out)
  const per = z.map(at("per")), m0 = z.map(() => 0);
  X.wsec.forEach(([a, b], k) => { const on = z.map((s, i) => (s >= a - 1e-6 && s <= b + 1e-6 ? per[i] : 0)), t = sum(on); if (t) on.forEach((v, i) => { m0[i] += v / t * X.wm[k] / 2; }); });
  { const on = z.map((s) => ((s >= sc.EL_S0 && s <= sc.EL_S1) || (sc.fp && s <= sc.FP_S1) ? 1 : 0)), t = sum(on); if (t && X.wm[X.wm.length - 1]) on.forEach((v, i) => { m0[i] += v / t * X.wm[X.wm.length - 1] / 2; }); }
  const ks = z.reduce((b, s, i) => (Math.abs(s - sc.servo) < Math.abs(z[b] - sc.servo) ? i : b), 0); if (sc.servo_m) m0[ks] += sc.servo_m; m0[40] += sc.WL_M;
  const buckle = z.map((s) => { const t = sc.lw, b = sc.ribgrid / Math.SQRT2, th = Math.max(1, 2 * cy(s)), R = c(s) ** 2 / (16 * th) + th / 4; return Math.max(3.6 * MAT.lwE * (t / b) ** 2, 0.3 * MAT.lwE * t / R); });
  const EI = (l, shell) => z.slice(1).map((s, i) => { const m = (s + z[i]) / 2; return MAT.cfE * ((m <= l.me ? inertia(l.md) : 0) + (m <= l.re ? inertia(l.rd) : 0)) + shell * MAT.lwE * I(m); });
  // tip deflection of the clamped half wing under the moments M (N mm)
  const defl = (ei, mo) => { let th = 0, w = 0; for (let i = 0; i < 40; i++) { const h = z[i + 1] - z[i], k = (mo[i] + mo[i + 1]) / 2 / ei[i]; w += th * h + k * h * h / 2; th += k * h; } return w; };
  const od = (d) => 2 * (d / 2 + sc.clear / 2 + sc.lw + sc.tslit / 2 + sc.tslit / 2 + sc.lw), fits = (key, d, end) => at(key)(end) >= od(d) + 2 * sc.lw + 0.5;
  const mac = r.MAC / 1000, mu = r.AUW / 1000 / (ASSUME.rho * r.AREA / 1e6 * mac), ry = Math.sqrt(sum(D.items.map((q) => q.mass * (q.x - r.CG_BUILT) ** 2)) / r.AUW) / r.MAC;
  M.check = (l) => {
    const e01 = EI(l, 0.1), e1 = EI(l, 1), sf = ASSUME.sf, dmax = [l.md[0], l.rd[0]], out = { ...l, mass: 2 * (gpm(l.md) * l.me + gpm(l.rd) * l.re) / 1000 };
    let rr = 0, sh = 0; const end = Math.min(l.me, l.re);
    for (const mo of mom) for (let i = 0; i < 40; i++) {
      const kap = mo[i] * sf / e01[i]; if (z[i + 1] <= l.me) rr = Math.max(rr, kap * MAT.cfE * dmax[0] / 2 / MAT.cfC); if (z[i + 1] <= l.re) rr = Math.max(rr, kap * MAT.cfE * dmax[1] / 2 / MAT.cfC);
      if (z[i] >= end - 1e-6) sh = Math.max(sh, mo[i] * sf / e1[i] * MAT.lwE * cy(z[i]) / Math.min(MAT.stZ, buckle[i]));
    }
    // a landing on the tip: unit force there -> first failure, elastic energy, the strike speed it carries
    const tip = z.map((s) => sc.S_END - s), k = 1 / defl(e1, tip); let f = 0;
    for (let i = 0; i < 40; i++) { const kap = tip[i] / e1[i]; f = Math.max(f, z[i] < l.me ? kap * MAT.cfE * dmax[0] / 2 / MAT.cfC : 0, z[i] < l.re ? kap * MAT.cfE * dmax[1] / 2 / MAT.cfC : 0, kap * MAT.lwE * cy(z[i]) / MAT.stZ); }
    const ml = m0.map((m, i) => m + ((z[i] <= l.me ? gpm(l.md) : 0) + (z[i] <= l.re ? gpm(l.rd) : 0)) / 1000 * (sc.S_END / 40) * (i ? 1 : 0.5)), b = (sc.bw + sc.S_END) / 1000;
    const Ixx = 2 * sum(ml.map((m, i) => m / 1000 * ((sc.bw + z[i]) / 1000) ** 2)), me = 1 / (1000 / r.AUW + b * b / Ixx), U = 1 / (f * f) / (2 * k);
    // first symmetric bending: the half wing guided at the root, half the fuselage's mass moving with it (inverse iteration past the plunge)
    const m = ml.slice(); m[0] += Math.max(r.AUW / 2 - sum(m), 1);
    const K = beam(z, e1), ms = m.map((v) => v * 1e-6), sh0 = (2 * Math.PI * 2) ** 2; for (let i = 0; i < 41; i++) K[2 * i][0] += sh0 * ms[i]; K[1][0] += 1e15;
    const Lf = factor(K), tot = sum(ms); let u = z.map((s) => (s / sc.S_END) ** 2), lam = 0;
    for (let it = 0; it < 12; it++) {
      const p = sum(u.map((v, i) => v * ms[i])) / tot; u = u.map((v) => v - p); const nrm = Math.sqrt(sum(u.map((v, i) => v * v * ms[i]))); u = u.map((v) => v / nrm);
      const x = solve(Lf, u.flatMap((v, i) => [v * ms[i], 0])), w = z.map((_, i) => x[2 * i]); lam = 1 / sum(w.map((v, i) => v * u[i] * ms[i])) - sh0; u = w;
    }
    out.f = Math.sqrt(Math.max(0, lam)) / (2 * Math.PI); out.v = FLUTTER[0] * (out.f * r.MAC / 1000) ** FLUTTER[1] * mu ** FLUTTER[2] * ry ** FLUTTER[3]; out.rods = rr; out.shell = sh; out.defl = defl(e01, mom[0]) / sc.S_END * 100; out.vtip = Math.sqrt(2 * U / 1000 / me);
    return out;
  };
  // roll reversal: the elevon's lift twists the wing nose down (Bredt's torsion of the shell) and bends it, which a swept wing turns into less
  // incidence too; the speed where that takes the whole rolling moment away. Strips: thin-airfoil flap, lift slope and elastic axis REVERSAL: against tools/aeroelastic.py
  // on 14 wings (eight supplied, six of 3 m; 25 .. 72 m/s) within -22 .. +1 % with the divisor: rather to the safe side
  const GJ = z.slice(1).map((s, i) => { const m = (s + z[i]) / 2; return 4 * at("area")(m) ** 2 * sc.lw / at("per")(m) * MAT.lwE / 2.7; });
  const el = X.surf.find((S) => S.name === "elevon"), ex = el ? el.st.map((q) => q.s) : [], sinL = Math.sqrt(Math.max(0, 1 - sc.cosL ** 2)), h = sc.S_END / 40;
  const flap = z.map((s) => { if (!el || s < el.s0 || s > el.s1) return [0, 0]; const t = Math.acos(1 - 2 * (1 - interp(s, ex, el.st.map((q) => q.cf / q.c)))); return [2 * (Math.PI - t + Math.sin(t)) / (2 * Math.PI), -Math.sin(t) * (1 - Math.cos(t)) / 2]; });
  // the change of incidence at every station by a unit lift (at the quarter chord) and a unit nose-up moment at station j
  M.reversal = (l) => {                                    // (free flying: no elevon, nothing to reverse)
    if (!el) return Infinity;
    const ei = EI(l, 1), cs = z.map(c), n = z.length, w = z.map((_, i) => (i === 0 || i === n - 1 ? h / 2 : h)), GI = [0], S0 = [0], S1 = [0];
    for (let i = 0; i < n - 1; i++) { GI.push(GI[i] + h / GJ[i]); S0.push(S0[i] + h / ei[i]); S1.push(S1[i] + h * (z[i] + z[i + 1]) / 2 / ei[i]); }
    const cb = sc.cosL, tw = (i, j) => GI[Math.min(i, j)] * cb, bend = (i, j) => { const k = Math.min(i, j); return (z[j] * S0[k] - S1[k]) / cb * sinL; };   // (bend: slope at i of a unit force at j)
    const R = (V) => {
      const q = 0.5 * ASSUME.rho * V * V * 1e-6, A = z.map((_, i) => z.map((_, j) => { const L = q * cs[j] * REVERSAL[0] * w[j]; return (i === j ? 1 : 0) - L * (tw(i, j) * REVERSAL[1] * cs[j] - bend(i, j)); }));
      const b = z.map((_, i) => sum(z.map((_, j) => { const L = q * cs[j] * w[j]; return L * flap[j][0] * REVERSAL[0] * (tw(i, j) * REVERSAL[1] * cs[j] - bend(i, j)) + L * cs[j] * flap[j][1] * tw(i, j); })));
      const da = gauss(A, b); return sum(z.map((s, i) => cs[i] * w[i] * (sc.bw + s) * (flap[i][0] + da[i])));
    };
    let a = 5, b = 0; for (let V = 15; V <= 105 && !b; V += 10) { if (R(V) > 0) a = V; else b = V; }        // (the first one: beyond divergence the sign turns again)
    if (!b) return Infinity;
    for (let k = 0; k < 9; k++) { const m = (a + b) / 2; if (R(m) > 0) a = m; else b = m; }
    return (a + b) / 2 / REVERSAL[2];
  };
  M.fits = (l) => fits("tm", l.md[0], l.me) && fits("tr", l.rd[0], l.re);
  const bore = (d, g) => rod(d, g).bore;
  M.cur = { md: [r.main_d, bore(r.main_d, r.main_gpm)], me: sc.main_end, rd: [r.rear_d, bore(r.rear_d, r.rear_gpm)], re: sc.rear_end };
  return M;
}
export const VREQ = MARGIN * ASSUME.vd;
// strict: the full limits, also where the design's own rods miss them; tip (with it): the landing on a tip asked for instead of VTIP
export function sizeRods(X, strict = false, tip = VTIP) {
  const { sc } = X, M = rodModel(X), cur = M.check(M.cur), lo = sc.two ? Math.max(sc.s2 + 15, 0.25 * sc.S_END) : 0.25 * sc.S_END;
  const hiM = sc.winglet ? sc.S_END - 6 : sc.S - sc.tip_cap - 5, hiR = sc.winglet ? sc.S_END - 6 : (sc.s3 > sc.s2 ? sc.s3 : sc.S) - 5, hiRb = Math.min(hiR, sc.rear_hi);
  const ends = (hi, own) => [...new Set([...[0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1].map((f) => Math.round(Math.min(hi, Math.max(lo, f * sc.S_END)))), own])];
  // the limits; one that the design's own rods miss is asked for no better than they have it
  const lim = strict ? { defl: DEFL, vtip: tip } : { defl: Math.max(DEFL, cur.defl * 1.01), vtip: Math.min(VTIP, cur.vtip * 0.99) };
  const why = (l) => [...(l.rods > 1 ? ["rods too weak"] : []), ...(l.shell > 1 ? ["shell too weak beyond the rods"] : []), ...(l.defl > lim.defl ? [`tip deflection ${l.defl.toFixed(0)} %`] : []),
    ...(l.vtip < lim.vtip ? ["landing on a tip"] : []), ...(l.v < VREQ ? [`flutter near ${l.v.toFixed(0)} m/s`] : [])];
  const pass = [];
  for (const md of RODS_MAIN) for (const me of ends(hiM, sc.main_end)) for (const rd of RODS_REAR) for (const re of ends(hiRb, sc.rear_end)) {
    const l = { md, me, rd, re }; if (!M.fits(l)) continue;
    const c = M.check(l); if (!why(c).length) pass.push(c);
  }
  pass.sort((a, b) => a.mass - b.mass || b.v - a.v);
  return { cur, why: why(cur), pass };
}
export const rodText = ([d, b]) => (b ? `${+d.toFixed(1)} × ${+b.toFixed(1)} tube` : `${+d.toFixed(1)} rod`);
export const rodOverrides = (l) => ({ main_spar_d: String(l.md[0]), main_spar_gpm: gpm(l.md).toFixed(1), main_spar_end: String(l.me), rear_spar_d: String(l.rd[0]), rear_spar_gpm: gpm(l.rd).toFixed(1), rear_spar_end: String(l.re) });

// ---------------------------------------------------------------- the optimiser's last step
// ov: the overrides of the design so far; designOf(ov) -> its text; evalText(text, name) -> a value of the engine; numbers(ov) -> its
// report's numbers D; failures(ov) -> the failing lines of its design report. want: { rods, hinges, strict: the full limits first, tip: then a tip landing at that speed only }.
// -> { ov: the overrides to add, rods, hinges, notes }. Nothing is returned that adds a failure to the design report.
const subject = (l) => l.split(/[:(\d]/)[0].trim();
export async function optimizeStructure({ ov = {}, designOf, evalText, numbers, failures, want, log = () => {}, batch = 6, stopped = () => false }) {
  const had = new Set((await failures(ov)).map(subject)), fine = async (add) => (await failures({ ...ov, ...add })).every((l) => had.has(subject(l)));
  const X = await gather(evalText, designOf, ov, await numbers(ov)), out = { ov: {}, notes: [] }, note = (t) => { out.notes.push(t); log(t); };
  const mm = (v) => v.map((s) => s.toFixed(0)).join(", "), name = (l) => `main ${rodText(l.md)} to s ${l.me.toFixed(0)}, rear ${rodText(l.rd)} to s ${l.re.toFixed(0)} (${l.mass.toFixed(0)} g)`;
  if (want.rods) {
    let r = sizeRods(X, want.strict); if (want.tip && r.why.length && !r.pass.length) r = sizeRods(X, true, want.tip); if (want.strict && r.why.length && !r.pass.length) r = sizeRods(X);
    const ok = !r.why.length, list = r.pass.filter((l) => !ok || l.mass < 0.95 * r.cur.mass);
    let best = null;
    for (let k = 0; k < Math.min(list.length, 10 * batch) && !best && !stopped(); k += batch) {
      const ls = list.slice(k, k + batch), good = await Promise.all(ls.map((l) => fine(rodOverrides(l)).catch(() => false)));
      best = ls[good.indexOf(true)] ?? null;
    }
    if (best) { Object.assign(out.ov, rodOverrides(best)); note(`carbon rods: ${name(best)} instead of ${name(r.cur)}${ok ? "" : `, which miss: ${r.why.join(", ")}`}; estimated flutter speed ${best.v.toFixed(0)} m/s (needed ${VREQ.toFixed(0)})`); }
    else note(ok ? `carbon rods: ${name(r.cur)} kept - nothing lighter passes; estimated flutter speed ${r.cur.v.toFixed(0)} m/s (needed ${VREQ.toFixed(0)})`
      : `carbon rods: ${name(r.cur)} kept although they miss: ${r.why.join(", ")} - no rods in the catalogue that fit this wing pass`);
    out.rods = { cur: r.cur, best, why: r.why };
  }
  if (want.hinges && !stopped()) {
    out.hinges = [];
    for (const S of X.surf) {
      const h = placeHinges(X, S), use = h.isNew && h.faults.length > 0;
      if (use && await fine({ ...out.ov, [h.param]: h.value })) {
        out.ov[h.param] = h.value;
        note(`${h.name} hinges: s ${mm(h.best)} mm (utilisation ${h.u.toFixed(2)}) instead of ${mm(h.cur)} (${h.uCur.toFixed(2)}, ${h.faults.join(", ")})`);
      } else note(`${h.name} hinges: s ${mm(h.cur)} mm kept (utilisation ${h.uCur.toFixed(2)}${h.faults.length ? `, ${h.faults.join(", ")}: no better layout passes the design report` : ""})`);
      out.hinges.push(h);
    }
  }
  return out;
}
