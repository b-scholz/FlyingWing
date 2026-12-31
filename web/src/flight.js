// =====================================================================
//  Flight and load estimates of a design without VLM or FEM: circling, wind, endurance, weight, balance range, loads and
//  spar stress, servo torque, comparison with the starting design
// =====================================================================
//  Everything follows from the trimmed polar, the lifting line's span loading and the masses (D: reportData, p: performance).
//  The assumptions are those of the desktop tools (tools/flight_checks.py, fem_wing.py, propulsion.py), collected in ASSUME,
//  so the numbers can be compared with `make flight`, `make fem` and `make propulsion`.
//  circling(D, p)            {at(R) -> {bank, V, sink}, banks: [{bank, R, V, sink, vs}], rmin}
//  windTable(p), toFly(p, head, sinkAir)     speed to fly and glide over ground
//  batteryPack(texts, sc), endurance(D, p, pack)     flight time and distance over airspeed (powered designs)
//  atWeight(D, p, grams)     speeds at another take-off weight
//  balance(D)                battery position -> CG, margin, elevon, L/D; the front and rear limits
//  loads(D)                  V-n limits, gusts, root bending moment, stress of the carbon rods
//  servo(D)                  hinge moments and the torque the servo needs
//  compare(D, p, D0, p0)     [{name, unit, a, b, digits, better}]
//  estimates(D, p, {texts, base})   all of them in one object, for flight_figs.js and flight_text.js
// =====================================================================
import { interp, polarCol } from "./report_data.js";

export const ASSUME = { rho: 1.225, nlim: 5, nneg: 2.5, sf: 1.5, vd: 25, clmin: -0.35, gust: 5, servo: 0.2, torqueMargin: 1.5, throwMax: 20,
  clUse: 0.85, smAft: 5, rollRate: 0.07, elevonEff: 0.65, hingeEff: 0.8, usable: 0.8, eta: 0.4, cfrpE: 120000, cfrpC: 900, cfrpRho: 1.55e-3, ffCl: [0.75, 1.3] };
// elevonEff, hingeEff: a real elevon against the thin-airfoil one (boundary layer, finite span), set so that the front CG limit and
// the torques of the supplied designs come out as in tools/flight_checks.py (VLM + polars of the deflected sections)
const A = ASSUME, G0 = 9.81, RAD = Math.PI / 180;
const SIN60 = Math.sin(60 * RAD);
const argmin = (a) => a.reduce((k, v, i) => (v < a[k] ? i : k), 0), argmax = (a) => a.reduce((k, v, i) => (v > a[k] ? i : k), 0);
const sum = (a) => a.reduce((s, v) => s + v, 0);
const grid = (a, b, n) => Array.from({ length: n + 1 }, (_, i) => a + (b - a) * i / n);

// the trimmed glide ratio (as built) over CL
const ldOf = (D) => { const cl = polarCol(D, "CL"), ld = polarCol(D, "LD_built"); return (c) => interp(c, cl, ld); };

// ---------------------------------------------------------------- circling
// steady turn, n = 1/cos(bank): V^2 = g R tan(bank), CL = 2 W n/(rho V^2 S), sink = V CD/CL/cos(bank); CL up to clUse x CL_STALL
export function circling(D, p) {
  const sc = D.sc, S = sc.AREA / 1e6, ld = ldOf(D), clm = A.clUse * sc.CL_STALL, clo = polarCol(D, "CL")[0];
  const point = (bank, CL) => { const c = Math.cos(bank * RAD), V = Math.sqrt(2 * p.W / (c * A.rho * S * CL)); return { bank, CL, V, sink: V / ld(CL) / c, R: V * V / (G0 * Math.tan(bank * RAD)) }; };
  const banks = [15, 25, 35, 45, 55].map((b) => { const q = grid(Math.max(clo, 0.3 * clm), clm, 60).map((c) => point(b, c)), k = q[argmin(q.map((r) => r.sink))]; return { ...k, vs: sc.V_STALL / Math.sqrt(Math.cos(b * RAD)) }; });
  // the radius fixes the bank for each CL: sin(bank) = 2 W/(rho S g R CL)
  const cls = grid(clo, clm, 150), at = (R) => {
    let best = null;
    for (const CL of cls) { const k = 2 * p.W / (A.rho * S * G0 * R * CL); if (k > SIN60) continue; const q = point(Math.asin(k) / RAD, CL); if (!best || q.sink < best.sink) best = q; }
    return best;
  };
  return { at, banks, rmin: 2 * p.W / (A.rho * S * G0 * clm * SIN60) };
}

// ---------------------------------------------------------------- wind
// the airspeed for the flattest path over ground in a headwind (m/s, tailwind < 0) and sinking air (m/s, down > 0)
export function toFly(p, head, down = 0) {
  const e = p.V.map((v, i) => (v - head) / (p.sink[i] + down)), k = argmax(e);
  return { V: p.V[k], glide: e[k] };
}

// ---------------------------------------------------------------- endurance
// cells, capacity: "3S 2200" in the comment of battery_mass (texts: the design's sources, the base first), else ~29 mg per mAh and cell
export function batteryPack(texts, sc) {
  let cap = null, li = false, known = false; const seen = new Map();                  // comment -> the mass it was written for
  for (const t of texts) for (const l of t.split("\n")) {
    const v = l.match(/^\s*battery_mass\s*=\s*([\d.]+)/); if (!v) continue;
    const m = l.match(/(\d)S\s*(\d{3,5})/), note = l.split("//")[1]?.trim() ?? "";
    if (m && !seen.has(note)) seen.set(note, +v[1]);
    // (a changed mass or cell count that kept its comment: the same energy per gram)
    const of = seen.get(note); cap = m ? Math.round(+m[2] * +m[1] / sc.battery_cells * sc.m_batt / of / 10) * 10 : null; known = !!m && +m[1] === sc.battery_cells && Math.abs(of - sc.m_batt) < 0.5; li = !!m && /li-?ion|18650|21700/i.test(l);
  }
  return { cells: sc.battery_cells, cap: cap ?? Math.max(50, Math.round(sc.m_batt / (0.029 * sc.battery_cells) / 50) * 50), known, cellV: li ? 3.5 : 3.7 };
}
export function endurance(D, p, pack) {
  if (!p.motor || !isFinite(p.vmax)) return null;
  const Wh = pack.cap / 1000 * pack.cells * pack.cellV * A.usable, v0 = Math.max(p.V[0], p.v_stall * 1.15), v1 = Math.min(p.vmax, A.vd), V = grid(v0, v1, 120);
  if (v1 <= v0) return null;
  const P = V.map((v) => interp(v, p.V, p.D) * v / A.eta), min = P.map((q) => Wh / q * 60), km = V.map((v, i) => min[i] * 60 * v / 1000), a = argmax(min), b = argmax(km);
  return { pack, Wh, V, P, min, km, time: { V: V[a], min: min[a], P: P[a] }, range: { V: V[b], km: km[b], min: min[b] } };
}

// ---------------------------------------------------------------- weight
// the same wing at another weight: at a given CL every speed goes with sqrt(W); Reynolds effects left out, CG unchanged
export function atWeight(D, p, grams) {
  const k = Math.sqrt(grams / D.sc.AUW), W = grams / 1000 * G0, V = p.V.map((v) => v * k), Dg = p.LD.map((l) => W / l);
  const T = V.map((v) => (p.motor ? Math.max(0, p.T0 * (1 - v / p.Vp)) : 0)), climb = V.map((v, i) => (T[i] - Dg[i]) * v / W), over = V.filter((_, i) => T[i] >= Dg[i]);
  return { grams, loading: grams / (D.sc.AREA / 1e4), stall: p.v_stall * k, sink: p.minsink * k, v_sink: p.v_minsink * k, glide: p.v_bestld * k, top: over.length ? over[over.length - 1] : NaN, climb: p.motor ? climb[argmax(climb)] : NaN };
}

// ---------------------------------------------------------------- balance
// limits: rear = smallest margin smAft; front = the elevon that trims at clUse x CL_STALL leaves enough up-travel for a roll rate
// pb/2V of rollRate within throwMax
// free flying (sc.free): no elevon; the table has the CL the wing flies at with each margin. Limits: rear also where it would fly close to
// the stall, front where it flies too fast for its twist (CL below ffCl[0] x cl_design), as lib/report.scad's check
export function balance(D) {
  const sc = D.sc, T = D.tables.trim, np = sc.NP + (sc.np_shift || 0) + (sc.np_flex || 0), sm = T.map((r) => r[0]), col = (k) => (m) => interp(m, sm, T.map((r) => r[k]));
  const mx = sc.CG_BUILT * sc.AUW - sc.X_BATT * sc.m_batt, cgOf = (x) => (mx + sc.m_batt * x) / sc.AUW, xOf = (cg) => (cg * sc.AUW - mx) / sc.m_batt;
  const row = (x) => { const cg = cgOf(x), m = (np - cg) / sc.MAC * 100, off = m < sm[0] || m > sm[sm.length - 1]; return { x, cg, sm: m, trim: off ? NaN : col(1)(m) / A.elevonEff, slow: off ? NaN : col(2)(m) / A.elevonEff, ld: off ? NaN : col(3)(m), inBay: x >= sc.BAY0 - 0.5 && x <= sc.BAY1 + 0.5 }; };
  const atSm = (m) => row(xOf(np - m / 100 * sc.MAC));
  if (sc.free) {
    const r1 = (x) => { const q = row(x); return { ...q, trim: NaN, slow: NaN, cl: isFinite(q.ld) ? col(1)(q.sm) : NaN, v: isFinite(q.ld) ? col(2)(q.sm) : NaN }; }, at1 = (m) => r1(xOf(np - m / 100 * sc.MAC));
    const good = grid(0, 30, 300).filter((m) => { const c = col(1)(m); return c >= A.ffCl[0] * sc.cl_design && c <= Math.min(A.ffCl[1] * sc.cl_design, 0.9 * sc.CL_STALL); });
    const f = good.length ? good[good.length - 1] : 0, a = Math.max(A.smAft, good[0] ?? 0), b = r1(sc.X_BATT);
    return { free: true, row: r1, np, built: b, target: at1(sc.SM_TGT), rear: at1(a), front: at1(f), frontOpen: f >= 30, ahead: f < 30 && b.sm > f + 0.2, behind: b.sm < a - 0.05, perMm: sc.m_batt / sc.AUW };
  }
  const thr = Math.min(sc.elevon_throw, A.throwMax), roll = A.rollRate * Math.abs(sc.CLP) / sc.CLDA / RAD / A.elevonEff;
  const fine = grid(0, 30, 120), ok = fine.filter((m) => col(2)(m) / A.elevonEff + thr - roll >= 0), front = ok.length ? ok[ok.length - 1] : 0;
  return { row, np, thr, roll, built: row(sc.X_BATT), target: atSm(sc.target_sm), rear: atSm(A.smAft), front: atSm(front), frontOpen: front >= 30, ahead: front < 30 && row(sc.X_BATT).sm > front + 0.2, behind: row(sc.X_BATT).sm < A.smAft, perMm: sc.m_batt / sc.AUW };
}

// ---------------------------------------------------------------- loads
export function rod(d, gpm) {                              // a carbon tube of outer diameter d (mm) and gpm g/m
  const area = Math.min(gpm / 1000 / A.cfrpRho, Math.PI * d * d / 4), bore2 = Math.max(0, d * d - 4 * area / Math.PI);
  return { d, bore: Math.sqrt(bore2), I: Math.PI / 64 * (d ** 4 - bore2 ** 2) };
}
export function loads(D) {
  const sc = D.sc, S = sc.AREA / 1e6, W = sc.AUW / 1000 * G0, WS = W / S, vs = sc.V_STALL, L = D.tables.load, r0 = sc.bw;
  const va = vs * Math.sqrt(A.nlim), vneg = Math.sqrt(2 * A.nneg * WS / (A.rho * -A.clmin));
  const mu = 2 * WS / (A.rho * sc.MAC / 1000 * 4.6 * G0), Kg = 0.88 * mu / (5.3 + mu), dn = (V, u = A.gust) => A.rho * V * 4.6 * u * Kg / (2 * WS);
  // bending moment at y (N mm) at load factor n and lift coefficient CL (n W = q CL S): the lift outboard less the wing's own weight (by chord)
  const wing = L.filter((q) => q[0] > r0), chords = sum(wing.map((q) => q[2] * q[1])), mw = sc.WING_M / 1000 * G0 / 2;
  const moment = (n, CL, y0 = r0) => { const q = n * W / (CL * S) / 1e6; return sum(wing.filter((s) => s[0] > y0).map((s) => (q * (s[3] + (CL - sc.cl_design) * s[4]) * s[2] * s[1] - n * mw * s[2] * s[1] / chords) * (s[0] - y0))); };
  const main = rod(sc.main_d, sc.main_gpm), rear = rod(sc.rear_d, sc.rear_gpm), I = main.I + rear.I;
  const cases = [["pull-up at V_A", A.nlim, Math.min(va, A.vd)], ["pull-up at V_D", A.nlim, A.vd], ["push-over at V_D", -A.nneg, A.vd]].map(([name, n, V]) => {
    const CL = n * WS / (0.5 * A.rho * V * V), M = moment(n, CL), sig = Math.abs(M) * main.d / 2 / I;      // both rods bend alike: stress = M r / sum I
    return { name, n, V, CL, M: M / 1000, sig, sigRear: Math.abs(M) * rear.d / 2 / I, factor: A.cfrpC / sig };
  });
  const worst = cases[argmax(cases.map((c) => c.sig))];
  return { vs, va, vneg, vd: A.vd, dn, WS, cases, worst, main, rear, moment, npos: (V) => Math.min(A.nlim, (V / vs) ** 2), nneg: (V) => Math.max(-A.nneg, 0.5 * A.rho * V * V * A.clmin / WS),
    vGust: (A.nneg + 1) / dn(1), vGustUp: (A.nlim - 1) / dn(1) };
}

// ---------------------------------------------------------------- servo torque
// thin airfoil with a flap of cf/c = e: hinge moment coefficient per rad of deflection (on the flap chord), 2D and inviscid
export function chDelta(e) {
  const th = Math.acos(2 * (1 - e) * -1 + 1), N = 400, xh = 1 - e; let m = 0;                    // x = (1 - cos t)/2
  for (let i = 0; i < N; i++) {
    const t = th + (Math.PI - th) * (i + 0.5) / N, x = (1 - Math.cos(t)) / 2;
    const cp = 4 * ((Math.PI - th) / Math.PI * (1 + Math.cos(t)) / Math.sin(t) + Math.log(Math.abs(Math.sin((t + th) / 2) / Math.sin((t - th) / 2))) / Math.PI);
    m += cp * (x - xh) * Math.sin(t) / 2 * (Math.PI - th) / N;
  }
  return m / (e * e);
}
export function servo(D) {                               // null: free flying, no servos
  if (D.sc.free) return null;
  const thr = Math.min(D.sc.elevon_throw, A.throwMax);
  const one = (name, rows) => {
    const k = sum(rows.map(([c, cf, w]) => chDelta(cf / c) * cf * cf * w)) / 1e9 * A.hingeEff;       // m^3 per rad
    const H = (V, deg) => 0.5 * A.rho * V * V * k * deg * RAD, need = (V, deg = thr) => H(V, deg) * A.torqueMargin;
    return { name, H, need, max: need(A.vd), vmax: (T) => A.vd * Math.sqrt(T / need(A.vd)) };
  };
  const list = [one("elevon", D.tables.elevon)];
  if (D.tables.flaperon.length) list.push(one("flaperon", D.tables.flaperon));
  return { thr, list, worst: list[argmax(list.map((s) => s.max))] };
}

// ---------------------------------------------------------------- against the starting design
// better: +1 more is better, -1 less is better, 0 neither
export function compare(D, p, D0, p0) {
  const f = (sc, q) => [sc.AUW, sc.AUW / (sc.AREA / 1e4), sc.span, q.bestld, q.minsink, q.v_stall, sc.SM_BUILT, q.motor ? q.vmax : NaN, q.motor ? q.climb_max : NaN, sc.CLB_SW + sc.CLB_DH + sc.CLB_F, sc.CNB_W + sc.CNB_B + sc.CNB_F];
  const a = f(D0.sc, p0), b = f(D.sc, p);
  return [["all-up weight", "g", 0, -1], ["wing loading", "g/dm²", 1, -1], ["span", "mm", 0, 0], ["best glide ratio", "", 1, 1], ["minimum sink", "m/s", 2, -1], ["stall speed", "m/s", 1, -1], ["static margin", "%", 1, 0],
    ["top speed", "m/s", 1, 1], ["best climb", "m/s", 1, 1], ["roll stability Cl_β", "/rad", 4, 0], ["yaw stability Cn_β", "/rad", 4, 1]]
    .map(([name, unit, digits, better], i) => ({ name, unit, digits, better, a: a[i], b: b[i] })).filter((r) => isFinite(r.a) || isFinite(r.b));
}

// texts: the design's sources, the base first; base: { D, P } of the starting design, or null when nothing was changed
export const estimates = (D, p, { texts = [], base = null } = {}) => ({ circling: circling(D, p), endurance: endurance(D, p, batteryPack(texts, D.sc)), balance: balance(D), loads: loads(D), servo: servo(D),
  changes: base ? compare(D, p, base.D, base.P) : null, base: base ? base.D.name : "" });
