// =====================================================================
//  Lateral stability of a design in the browser: a vortex lattice (tools/vlm_lat.py) and the lateral modes (tools/vlm_wing.py)
// =====================================================================
//  The strip theory of lib/estimate.scad misses the load a winglet puts on the wing (Cl_beta of the 2.2 m wing -0.03, AVL -0.11), so
//  the Dutch roll cannot be judged from it. This is the lattice of tools/vlm_lat.py, itself a port of parts of AVL 3.40 (amake.f,
//  aero.f; Copyright (C) 2002 Mark Drela, Harold Youngren, GNU GPL version 2 or later): flat strips, incidence and camber only in the
//  normals, horseshoe legs along +x. web/test/repair_check.mjs compares it with AVL on every supplied design (Dutch roll damping within 0.012).
//  LAT_SNIPPET         OpenSCAD appended to a design: LAT_TXT, its stations, mass points and scalars as text
//  lateral(text, opt)  -> {CLB, CNB, CLP, CNP, CLR, CNR, CYB, V, zeta, wn, T, spiral, t2, roll, NP, CLA, alpha, de, CG0}
//                      zeta, wn, T: the Dutch roll; spiral (1/s; > 0: diverges), t2: its time to double (s; Infinity: none);
//                      NP: the neutral point (mm). opt: cg (default: as built), dihedral (default 0: the parts have none), nc
// =====================================================================
const RHO = 1.225, G0 = 9.81, RAD = Math.PI / 180;

export const LAT_SNIPPET = `
LAT_NC = 6; LAT_NS = 22;
LAT_X = [for (k = [1:LAT_NC]) let(d = 180/(4*LAT_NC + 2)) 0.5*(1 - cos((4*k - 3)*d + 3*d))];
LAT_H = 0.002;
function LAT_XA(x) = max(LAT_H, min(1 - LAT_H, x));
function LAT_SL(f) = [for (x = LAT_X) let(a = LAT_XA(x)) (f(a + LAT_H) - f(a - LAT_H))/(2*LAT_H)];
function LAT_W(s) = let(c = chord(s)) [bw + s, xle(s), c, twist_fl(s), (hinge_x_mm(s) - xle(s))/c, on_el(bw + s) ? 1 : 0, LAT_SL(function(x) fc(100*x, s)/100)];
function LAT_B(y) = let(c = b_c(y), cv = b_xtv(y) - b_xle(y)) [y, b_xle(y), c, 0, 1, 0, LAT_SL(function(x) b_fc(y, 100*c/cv*x)*cv/c/100)];
LAT_BR = concat([for (j = [1:1:NWS - 1]) WSEC[j][0]], [EL_S0 - 3, EL_S0, EL_S1, EL_S1 + 3]);
LAT_ST = concat([for (j = [0:4]) LAT_B(j*bw/5)], [for (i = [0:LAT_NS]) let(u = i/LAT_NS, s = S*(0.6*u + 0.4*sin(90*u))) if (min([for (b = LAT_BR) abs(b - s)]) > 0.45*S/LAT_NS || i == 0 || i == LAT_NS) LAT_W(min(s, S))],
  [for (s = LAT_BR) if (s > 1 && s < S - 1) LAT_W(s)]);
LAT_WL = !winglet ? [] : [[for (l = concat([WL_L0/2, WL_L0], [for (k = [1:6]) lerp(WL_L0, WL_L3, k/6)], [WL_L3 + winglet_h/2, WL_L4])) [l, wl_p(l), wl_th(l), wl_xl(l), wl_c(l), wl_tw(l), wl_w(l)]], WL_FP/100, LAT_SL(function(x) fc(100*x, WL_SE)/100)];
LAT_VT = !v_tail ? [] : [for (k = [0:7]) let(l = k == 0 ? 0 : k == 1 ? VEE_L1 : VEE_L1 + vt_h*sin(15*(k - 1))) [vt_pt([vt_xl(l), 0, l]), vt_c(l), vt_inc]];
LAT_SV = servo_mpt();
function LAT_WP(a, b, el) = [for (k = [0:7]) let(s = a + (b - a)*(k + 0.5)/8) [chord(s), el ? hinge_x_mm(s) + 0.4*(xte(s) - hinge_x_mm(s)) : xle(s) + 0.45*chord(s), bw + s, wing_z]];
function LAT_SP(i) = [for (k = [0:9]) let(s = -bw + (spar_end_s(i) + bw)*(k + 0.5)/10) [1, spar_pt_ac(i, max(0, s))[0], bw + s, wing_z]];
LAT_MP = [for (i = [0:len(ITEMS) - 1]) [ITEMS[i][0], i < NWS ? LAT_WP(WSEC[i][0], WSEC[i][1], false) : i == NWS ? LAT_WP(EL_S0, EL_S1, true) : i == NWS + 2 ? LAT_SP(0) : i == NWS + 3 ? LAT_SP(1)
  : i == IT_SERVO[0] || i == IT_SERVO[1] ? [[1, LAT_SV[0], LAT_SV[1], wing_z]] : i == IT_HINGE ? [[1, ITEMS[i][1], bw + HINGE_MID_S, wing_z]] : i == IT_MOTOR[0] || i == IT_MOTOR[1] ? [[1, ITEMS[i][1], 0, THR_Z]]
  : i == IT_WL ? [[1, WL_CG[0], bw + WL_CG[2], wing_z + WL_CG[1]]] : [[1, ITEMS[i][1], 0, wing_z]]]];
LAT_TXT = str([LAT_ST, LAT_WL, LAT_MP, [["spar", main_spar_pos/100], ["bw", bw], ["S", S], ["AREA", AREA], ["span", span], ["MAC", MAC], ["CG_BUILT", CG_BUILT], ["CG_TGT", CG_TGT], ["AUW", AUW], ["MX", MX], ["mb", battery_mass],
  ["cl", cl_design], ["V", V_CRUISE], ["LD", LD_BUILT], ["SIDE", ST_SIDE], ["LB", tail_x - X_NOSE], ["CNB_B", ST_CNB_B], ["FS", v_tail ? 0 : FIN_S], ["FX", FIN_XAC], ["FZ", FIN_ZAC], ["FA", FIN_A], ["wing_z", wing_z],
  ["dihedral", dihedral], ["CNR_P", -(8/(ST_S*ST_B*ST_B))*ll_int(function(q) ll_cd(q)*q[2]*q[0]*q[0])], ["NP", NP_EFF], ["NP_LL", NP], ["free", FREE ? 1 : 0]], LAT_VT]);
`;

const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2], sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]], add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const norm = (a) => Math.hypot(a[0], a[1], a[2]), mul = (a, k) => [a[0] * k, a[1] * k, a[2] * k];

// the sections from the left tip to the right one: { le: [x, y, z] (m, about the CG), c, tw (deg, + washout), sl: camber slopes, de: 1 on the elevon, hx }
function sections(data, cg, dih) {
  const [st, wl, , scal] = data, sc = Object.fromEntries(scal), p = sc.spar, dh = Math.tan(dih * RAD);
  const right = [...st].sort((a, b) => a[0] - b[0]).filter((r, i, a) => !i || r[0] - a[i - 1][0] > 0.05).map(([y, xle, c, tw, hx, el, sl]) =>
    ({ le: [(xle + p * c - p * c * Math.cos(tw * RAD) - cg) / 1000, y / 1000, (-p * c * Math.sin(tw * RAD) + Math.max(0, y - sc.bw) * dh) / 1000], c: c / 1000, tw, sl, hx, el }));
  if (wl.length) for (const [, P, th, xl, c, tw, w] of wl[0]) {        // (sections normal to the winglet's path, camber fading to the symmetric one)
    const fp = wl[1], n = [-Math.sin(th * RAD), Math.cos(th * RAD)], d = fp * c * Math.sin(tw * RAD);
    right.push({ le: [(xl + fp * c - fp * c * Math.cos(tw * RAD) - cg) / 1000, (sc.bw + P[1] - d * n[0]) / 1000, (P[0] + P[1] * dh - d * n[1]) / 1000], c: c / 1000, tw, sl: wl[2].map((s) => s * (1 - w)), hx: 1, el: 0 });
  }
  return [...right.slice(1).reverse().map((s) => ({ ...s, le: [s.le[0], -s.le[1], s.le[2]] })), ...right];
}
// the V-tail's, from the left tip over the centre line to the right one (flat symmetric sections at the panels' incidence; no strip terms for it)
function tailSections(data, cg) {
  const sc = Object.fromEntries(data[3]), sl = data[0][0][6].map(() => 0);
  const R = (data[4] ?? []).map(([p, c, inc], i) => ({ le: [(p[0] - cg) / 1000, i ? p[1] / 1000 : 0, (p[2] - sc.wing_z) / 1000], c: c / 1000, tw: -inc, sl, hx: 1, el: 0 }));
  return [...R.slice(1).reverse().map((s) => ({ ...s, le: [s.le[0], -s.le[1], s.le[2]] })), ...R];
}
function lattice(xs, nc, de) {
  const d = Math.PI / (4 * nc + 2), xv = [], xc = [], P = [];
  for (let k = 1; k <= nc; k++) { const t = (4 * k - 3) * d; xv.push(0.5 * (1 - Math.cos(t + d))); xc.push(0.5 * (1 - Math.cos(t + 3 * d))); }
  const slope = (s, k) => s.sl[k] - (s.el && xc[k] > s.hx ? Math.tan(de * RAD) : 0);
  for (let i = 0; i + 1 < xs.length; i++) {
    const a = xs[i], b = xs[i + 1], cc = (a.c + b.c) / 2, lc = mul(add(a.le, b.le), 0.5), g = sub(b.le, a.le), h = Math.hypot(g[1], g[2]), es = [0, -g[2] / h, g[1] / h];
    const ta = -a.tw * RAD, tb = -b.tw * RAD, inc = Math.atan2(a.c * Math.sin(ta) + b.c * Math.sin(tb), a.c * Math.cos(ta) + b.c * Math.cos(tb));
    // (an elevon's end between two sections: its deflection on the strip only where both carry it)
    const both = a.el && b.el, A = both ? a : { ...a, el: 0 }, B = both ? b : { ...b, el: 0 };
    for (let k = 0; k < nc; k++) {
      const r1 = [a.le[0] + xv[k] * a.c, a.le[1], a.le[2]], r2 = [b.le[0] + xv[k] * b.c, b.le[1], b.le[2]], l = sub(r2, r1);
      const ang = inc - Math.atan(0.5 * (a.c / cc * slope(A, k) + b.c / cc * slope(B, k))), n = cross([Math.cos(ang), -Math.sin(ang) * es[1], -Math.sin(ang) * es[2]], l), q = norm(n);
      P.push({ r1, r2, l, n: mul(n, 1 / q), c: [lc[0] + xc[k] * cc, lc[1], lc[2]], m: mul(add(r1, r2), 0.5), t1: a.le[0] + a.c - r1[0], t2: b.le[0] + b.c - r2[0] });
    }
  }
  return P;
}
// velocity at X of a unit horseshoe: bound leg r1 -> r2, trailing legs along +x
function horseshoe(X, p, out) {
  const ax = X[0] - p.r1[0], ay = X[1] - p.r1[1], az = X[2] - p.r1[2], bx = X[0] - p.r2[0], by = X[1] - p.r2[1], bz = X[2] - p.r2[2];
  const na = Math.sqrt(ax * ax + ay * ay + az * az), nb = Math.sqrt(bx * bx + by * by + bz * bz), [lx, ly, lz] = p.l;
  const cx = ay * bz - az * by, cy = az * bx - ax * bz, cz = ax * by - ay * bx, c2 = cx * cx + cy * cy + cz * cz;
  let u = 0, v = 0, w = 0;
  if (c2 > 1e-10 * (lx * lx + ly * ly + lz * lz) && na > 1e-12 && nb > 1e-12) { const k = ((lx * ax + ly * ay + lz * az) / na - (lx * bx + ly * by + lz * bz) / nb) / c2; u = cx * k; v = cy * k; w = cz * k; }
  const a2 = ay * ay + az * az, b2 = by * by + bz * bz;                      // (ex x r = [0, -rz, ry])
  if (b2 > 1e-10) { const k = (1 + bx / nb) / b2; v -= bz * k; w += by * k; }
  if (a2 > 1e-10) { const k = (1 + ax / na) / a2; v += az * k; w -= ay * k; }
  out[0] = u / (4 * Math.PI); out[1] = v / (4 * Math.PI); out[2] = w / (4 * Math.PI);
}
function factorLU(A, n) {
  const piv = new Int32Array(n);
  for (let k = 0; k < n; k++) {
    let p = k; for (let i = k + 1; i < n; i++) if (Math.abs(A[i * n + k]) > Math.abs(A[p * n + k])) p = i;
    piv[k] = p; if (p !== k) for (let j = 0; j < n; j++) { const t = A[k * n + j]; A[k * n + j] = A[p * n + j]; A[p * n + j] = t; }
    for (let i = k + 1; i < n; i++) { const f = (A[i * n + k] /= A[k * n + k]); if (f) for (let j = k + 1; j < n; j++) A[i * n + j] -= f * A[k * n + j]; }
  }
  return (b) => {
    const x = Float64Array.from(b);
    for (let k = 0; k < n; k++) { const t = x[k]; x[k] = x[piv[k]]; x[piv[k]] = t; }                // (whole rows were swapped)
    for (let i = 0; i < n; i++) for (let j = 0; j < i; j++) x[i] -= A[i * n + j] * x[j];
    for (let i = n - 1; i >= 0; i--) { for (let j = i + 1; j < n; j++) x[i] -= A[i * n + j] * x[j]; x[i] /= A[i * n + i]; }
    return x;
  };
}
// the roots of x^4 + a x^3 + b x^2 + c x + d (Durand-Kerner): [[re, im]]
function roots4(a) {
  const R = Math.max(1, ...a.map(Math.abs)) ** 0.5; let z = [0, 1, 2, 3].map((k) => [R * Math.cos(0.4 + k * Math.PI / 2), R * Math.sin(0.4 + k * Math.PI / 2)]);
  const m = (p, q) => [p[0] * q[0] - p[1] * q[1], p[0] * q[1] + p[1] * q[0]], dv = (p, q) => { const d = q[0] ** 2 + q[1] ** 2; return [(p[0] * q[0] + p[1] * q[1]) / d, (p[1] * q[0] - p[0] * q[1]) / d]; };
  for (let it = 0; it < 500; it++) {
    let step = 0;
    z = z.map((x, i) => { let f = [1, 0]; for (const c of a) { f = m(f, x); f = [f[0] + c, f[1]]; } let g = [1, 0]; z.forEach((y, j) => { if (j !== i) g = m(g, [x[0] - y[0], x[1] - y[1]]); }); const d = dv(f, g); step = Math.max(step, Math.hypot(...d)); return [x[0] - d[0], x[1] - d[1]]; });
    if (step < 1e-12) break;
  }
  return z;
}
function eig4(A) {                                        // Faddeev-LeVerrier: the characteristic polynomial
  const mm = (X, Y) => X.map((r) => [0, 1, 2, 3].map((j) => r.reduce((s, v, k) => s + v * Y[k][j], 0))), c = []; let M = [0, 1, 2, 3].map((i) => [0, 1, 2, 3].map((j) => (i === j ? 1 : 0)));
  for (let k = 1; k <= 4; k++) { const B = mm(A, M), t = -(B[0][0] + B[1][1] + B[2][2] + B[3][3]) / k; c.push(t); M = B.map((r, i) => r.map((v, j) => v + (i === j ? t : 0))); }
  return roots4(c);
}

export function lateral(text, opt = {}) {
  const data = JSON.parse(text.replace(/undef/g, "null").replace(/\b(nan|-?inf)\b/g, "null")), sc = Object.fromEntries(data[3]);
  const cg = opt.cg ?? sc.CG_BUILT, nc = data[0][0][6].length, S = sc.AREA / 1e6, b = sc.span / 1000, c = sc.MAC / 1000, V = 10, qS = 0.5 * RHO * V * V * S;
  // one elevon deflection de (deg, + TE down): the lattice factorised, its loads at any incidence and rates
  const xs = sections(data, cg, opt.dihedral ?? 0), vt = tailSections(data, cg);
  const model = (de) => {
    const P = [...lattice(xs, nc, de), ...lattice(vt, nc, 0)], N = P.length, A = new Float64Array(N * N), M = new Float64Array(3 * N * N), o = [0, 0, 0];
    for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) {
      horseshoe(P[i].c, P[j], o); A[i * N + j] = o[0] * P[i].n[0] + o[1] * P[i].n[1] + o[2] * P[i].n[2];
      horseshoe(P[i].m, P[j], o); M[3 * (i * N + j)] = o[0]; M[3 * (i * N + j) + 1] = o[1]; M[3 * (i * N + j) + 2] = o[2];
    }
    const solve = factorLU(A, N);
    // geometry axes: x aft, y right, z up. al, beta (rad); ph, rh: pb/2V, rb/2V about the body axes
    return (al, beta = 0, ph = 0, rh = 0) => {
      const inf = [V * Math.cos(al) * Math.cos(beta), -V * Math.sin(beta), V * Math.sin(al) * Math.cos(beta)], w = [-ph * 2 * V / b, 0, -rh * 2 * V / b];
      const at = (r) => sub(inf, cross(w, r)), G = solve(P.map((p) => -dot(at(p.c), p.n)));
      let F = [0, 0, 0], Mo = [0, 0, 0]; const put = (r, f) => { F = add(F, f); Mo = add(Mo, cross(r, f)); };
      P.forEach((p, i) => {
        const v = at(p.m); for (let j = 0; j < N; j++) { const k = 3 * (i * N + j), g = G[j]; v[0] += M[k] * g; v[1] += M[k + 1] * g; v[2] += M[k + 2] * g; }
        put(p.m, mul(cross(v, p.l), RHO * G[i]));
        const a = [p.r1[0] + p.t1 / 2, p.r1[1], p.r1[2]], e = [p.r2[0] + p.t2 / 2, p.r2[1], p.r2[2]];
        put(a, mul(cross(at(a), [p.t1, 0, 0]), -RHO * G[i])); put(e, mul(cross(at(e), [p.t2, 0, 0]), RHO * G[i]));
      });
      return { CL: (F[2] * Math.cos(al) - F[0] * Math.sin(al)) / qS, CY: F[1] / qS, Cl: -Mo[0] / (qS * b), Cm: Mo[1] / (qS * c), Cn: -Mo[2] / (qS * b) };
    };
  };
  // the trim: the incidence for cl_design, the elevon for Cm = 0 (the lifting line's own is a few degrees off)
  const level = (run) => { const r1 = run(0), r2 = run(4 * RAD), a = (r2.CL - r1.CL) / (4 * RAD); let x = (sc.cl - r1.CL) / a; x += (sc.cl - run(x).CL) / a; return { al: x, CLA: a, R: run(x) }; };
  let de = opt.de ?? (sc.free ? 0 : undefined), run = model(de ?? 0), q0 = level(run);
  if (de === undefined) { const q1 = level(model(-3)); de = Math.max(-15, Math.min(15, -3 * q0.R.Cm / (q0.R.Cm - q1.R.Cm))); run = model(de); q0 = level(run); }
  // (CG0: the CG where the pitching moment is zero at cl_design with that elevon; free flying: where the wing trims itself)
  const CG0 = cg - q0.R.Cm / q0.R.CL * sc.MAC;
  const { al, CLA, R: R0 } = q0, Ra = run(al + RAD);
  const ca = Math.cos(al), sa = Math.sin(al), h = 0.02, hb = RAD, st = (R) => [R.Cl * ca + R.Cn * sa, -R.Cl * sa + R.Cn * ca];
  const d = (R, x) => { const p = st(R), q = st(R0); return [(p[0] - q[0]) / x, (p[1] - q[1]) / x, (R.CY - R0.CY) / x]; };
  const [CLB, CNB, CYB] = d(run(al, hb), hb), [CLP, CNP, CYP] = d(run(al, 0, h * ca, h * sa), h), [CLR, CNR, CYR] = d(run(al, 0, -h * sa, h * ca), h);
  // the fuselage, the fin (strip terms) and the profile drag, as tools/vlm_wing.py complete()
  const af = sc.FA * sc.FS / sc.AREA, lf = (sc.FX - cg) / sc.span, zf = (sc.FZ - sc.wing_z) / sc.span, D = { CLB_W: CLB, CNB_W: CNB };
  Object.assign(D, { CLB: CLB - af * zf, CNB: CNB + sc.CNB_B + af * lf, CLP, CNP, CLR: CLR + 2 * af * lf * zf, CNR: CNR + sc.CNR_P - 2 * af * lf * lf,
    CYB: CYB - Math.PI / 2 * sc.SIDE ** 2 / sc.LB ** 2 / sc.AREA - af, CYP, CYR: CYR + 2 * af * lf });
  // mass, inertia (stability axes), the battery where it gives this CG
  const pts = [[sc.mb, (cg * sc.AUW - sc.MX) / sc.mb, 0, sc.wing_z]];
  for (const [m, ps] of data[2]) { if (!(m > 0)) continue; const w = ps.reduce((s, p) => s + p[0], 0); for (const p of ps) pts.push([m * p[0] / w, p[1], p[2], p[3]]); }
  const mt = pts.reduce((s, p) => s + p[0], 0), zc = pts.reduce((s, p) => s + p[0] * p[3], 0) / mt; let Ix = 0, Iz = 0, Ixz = 0;
  for (const [m, x, y, z] of pts) { const xb = -(x - cg) / 1000, zb = -(z - zc) / 1000, xs = xb * ca + zb * sa, zs = -xb * sa + zb * ca, k = m / 1000, yy = (y / 1000) ** 2; Ix += k * (yy + zs * zs); Iz += k * (xs * xs + yy); Ixz += k * xs * zs; }
  const U = sc.V, q = 0.5 * RHO * U * U, m = mt / 1000, th = -Math.atan(1 / sc.LD), r = b / (2 * U), det = Ix * Iz - Ixz * Ixz;
  const L = [D.CLB, D.CLP * r, D.CLR * r].map((v) => v * q * S * b), Nn = [D.CNB, D.CNP * r, D.CNR * r].map((v) => v * q * S * b);
  const lp = L.map((v, i) => (Iz * v + Ixz * Nn[i]) / det), np = L.map((v, i) => (Ixz * v + Ix * Nn[i]) / det), Y = [D.CYB, D.CYP * r, D.CYR * r].map((v) => v * q * S / m / U);
  const ev = eig4([[Y[0], Y[1], Y[2] - 1, G0 * Math.cos(th) / U], [...lp, 0], [...np, 0], [0, 1, Math.tan(th), 0]]);
  const osc = ev.filter((e) => e[1] > 1e-6).sort((p, s) => Math.hypot(...p) - Math.hypot(...s))[0], real = ev.filter((e) => Math.abs(e[1]) <= 1e-6).map((e) => e[0]).sort((p, s) => p - s);
  const wn = osc ? Math.hypot(...osc) : NaN, sp = real.length ? real[real.length - 1] : NaN;
  return { ...D, V: U, alpha: al / RAD, de, CG0, CLA, NP: cg - (Ra.Cm - R0.Cm) / (Ra.CL - R0.CL) * sc.MAC, NP_EFF: sc.NP, NP_LL: sc.NP_LL, zeta: osc ? -osc[0] / wn : NaN, wn, T: osc ? 2 * Math.PI / osc[1] : NaN, spiral: sp, t2: sp > 0 ? Math.log(2) / sp : Infinity, roll: real[0] < 0 ? -1 / real[0] : NaN };
}
