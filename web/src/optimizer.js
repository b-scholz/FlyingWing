// =====================================================================
//  Wing optimiser in the browser (tools/optimize_wing.py, lifting line + polars of lib/estimate.scad)
// =====================================================================
//  Objective: the best trimmed glide ratio over CL 0.36 .. 0.60 with the CG at one of the static margins
//  `sms` (whichever is best). Hard constraints (infeasible candidates are discarded):
//    * elevon trim |delta| <= 4 deg at that CG and CL, battery centre for that CG inside the bay; a battery that must
//      sit ahead of it lengthens the nose (nose_ext; beyond the printer's height with a third fuselage section, body_mid_len). The margin with the battery at the aft end of
//      its bay is tried too (a nose-heavy design reaches no smaller one)
//    * yaw: Cn_beta > 0, yaw in a steady roll >= yawMin (adverse limit)
//    * dihedral (estimate only): the smallest with a neutral spiral and Cl_beta <= -0.02, <= 5 deg
//    * stall: root first (eta <= 0.5) at CL >= 0.85
//    * structure: main and rear spar ends, servo installation, hinge slots >= hingeMin
//  Limits (limits "start", default): a trim, yaw, dihedral, stall or fit limit the start design itself misses is loosened to the
//  start's value (the result is no worse than it there, and the log names it); "strict": the limits as given.
//  An infeasible start is no dead end: infeasible candidates are ranked by how far they miss, so the search first works
//  its way to a feasible design, then to the best one.
//  Variables: the airfoil at every station of the design's `airfoils`, sweep, the spanwise load (twist "load", default:
//  the design's load_shape [A3/A1, A5/A1, A7/A1] at cl_design, stepped round the current values - the twist follows from
//  the lifting line, lib/planform.scad; it starts from the load the design's own twist gives) or (twist "prandtl") the
//  washout and the Prandtl twist shape [k1, k2, 1 - k1 - k2], and any numeric design parameter with a candidate list.
//  With the load free, the stability constraints decide how far it goes from the bell toward the elliptic load.
//  Last step (structure.js, options rods / hinges): the carbon rods and the hinge stations of the resulting wing.
//  Search: coordinate descent - all candidates of one variable evaluated in parallel (worker pool),
//  the best feasible one kept - until a full round brings no improvement.
//  Every candidate is the generated design text + an OpenSCAD snippet that computes the figures, run
//  by the JS engine: the same estimate code as the report and tools/optimize_wing.py.
// =====================================================================
import { airfoilsExpr, parseAirfoils } from "./model.js";

export const DEFAULTS = {
  airfoils: ["MH60", "MH45", "MH61", "MH62", "MH64", "HS520", "HS522", "HS525", "HS526", "HS3080B", "HS3090B", "EH2010", "EH1590", "S5010", "S5020", "TL54", "TL55", "TL56", "RS004A", "RS005A", "RS005AW2", "SIPKILL1710B", "E184", "E186", "MH49"],
  sweeps: [8, 10, 12, 14, 15, 16, 18, 20, 22, 25],
  washouts: [3, 4, 5, 6, 7, 8, 9, 10, 10.6, 12],
  shapes: (() => { const r = []; for (const k1 of [0.2, 0.35, 0.468, 0.6, 0.8, 1.0]) for (const k2 of [-0.2, 0, 0.16, 0.32, 0.5]) if (k1 + k2 <= 1.3) r.push([k1, k2]); return r; })(),
  sms: [10, 12, 15],
  cls: [0.36, 0.40, 0.44, 0.48, 0.52, 0.56, 0.60],
  yawMin: -0.025,
  yawPerRoll: false,
  hingeMin: 3,
  bay: "design",          // battery centre window: "design" = the design's bay BAY, "hatch" = X -125 .. 0 (the 1.86 m
                          // default's hatch), "any" = anywhere (ballast / a bay that moves with the result)
  autoNose: true,         // (bay "design") lengthen the nose (nose_ext) where the battery must sit ahead of its bay
  limits: "start",        // "start": no stricter than what the start design reaches; "strict"
  rounds: 4,
  fixDihedral: null,
  twist: "load",          // "load": the spanwise load (load_shape) is the variable; "prandtl": washout + prandtl_twist_k
  loadSteps: [-0.16, -0.08, -0.04, -0.02, 0.02, 0.04, 0.08, 0.16],   // tried round the current A3/A1 (A5/A1, A7/A1: half)
  loadTerms: 3,
  rods: true,             // after the search: the lightest carbon rods, and
  hinges: true,           // the hinge stations of the elevons and flaperons (structure.js)
};

const OUT = ["ld", "sm", "cl", "de", "e", "clb0", "kdh", "cnb", "cnr", "clr", "cnroll", "clst", "etast",
             "main", "rear", "servo", "hinge", "xbatt", "np", "cg", "mac", "auw", "phat", "a3", "a5", "a7", "miss", "trimx", "room", "mid"];
const MIDS = [60, 80, 100, 120, 140, 160];      // body_mid_len tried where body_nose alone would be taller than the printer

export function snippet(o) {
  const xb = o.bay === "hatch" ? ["-125", "0"] : o.bay === "any" ? ["-1e9", "1e9"] : ["BAY[0]", "BAY[1]"];
  return `
__aft = (NP_EFF - (MX + battery_mass*${xb[1]})/AUW)/MAC*100;   // margin with the battery at the aft end of its window
__sms = concat([${o.sms.join(", ")}], __aft > ${Math.min(...o.sms)} && __aft < 30 ? [__aft + 0.01] : []);
// (trim: the lifting line's moments are about its own neutral point, np_shift ahead of the design's: the CG moved with it)
// (free flight: the one CG where the wing flies by itself at cl_design; __trimx then: % the margin misses its range)
__cases = FREE ? [[ld_trim(cl_design, CG_TGT), SM_TGT, cl_design, 0, ll_e_trim(cl_design, CG_TGT), CG_TGT]] : [for (sm = __sms, c = [${o.cls.join(", ")}]) let(cg = NP_EFF - sm/100*MAC, cl = cg - np_shift, t = ll_trim(c, cl)) [ld_trim(c, cl), sm, c, t[1]*180/PI, ll_e_trim(c, cl), cg]];
// how far the battery misses its window (mm; > 0: must sit ahead of it, < 0: behind it) and the trim its limit (deg)
function __miss(q) = let(xb = (q[5]*AUW - MX)/battery_mass) xb < ${xb[0]} ? ${xb[0]} - xb : xb > ${xb[1]} ? ${xb[1]} - xb : 0;
function __trimx(q) = FREE ? max(0, ${Math.max(6, Math.min(...o.sms))} - q[1], q[1] - 18) : max(0, abs(q[3]) - 4);
__pen = [for (q = __cases) abs(__miss(q))/10 + __trimx(q)];
__min = min(__pen);
__ld  = max([for (i = [0:len(__cases) - 1]) if (__pen[i] <= __min) __cases[i][0]]);
__best = [for (i = [0:len(__cases) - 1]) if (__pen[i] <= __min && __cases[i][0] == __ld) __cases[i]][0];
__kdh = -(2*LL_A2*PI/180/(ST_S*ST_B))*ll_int(function(q) q[0] >= bw ? q[2]*q[0] : 0);
__sp = function(i) let(se = spar_end_s(i), od = 2*(tube_r([main_spar_d, rear_spar_d][i]) + slit_w/2 + line_width))
       thick(spar_chord_f(i, se), se) - (od + 2*line_width + 0.5);
__servo = FREE ? 99 : FS ? min(fs_mid_gap() - 1, fs_joiner_gap() - 0.5, FS_IN_FIT)            // (the report's checks)
      : min(min(sv_box_fit(), sv_arm_fit()) - 0.2, sv_scr_fit() - 0.5, SV_HMIN - (SV_TRAY + servo_tray_t + 0.3));
__hinge = FREE ? 99 : min(concat([for (i = [0:HS_N-1]) hs_depth("elevon", i)], [for (i = [0:HS_N-1]) hs_depth("wing", i)])) - ${o.hingeMin};
__xb = (__best[5]*AUW - MX)/battery_mass;
__opt = [__best[0], __best[1], __best[2], __best[3], __best[4], ST_CLB_SW, __kdh, ST_CNB, ST_CNR, ST_CLR, ST_CN_ROLL, CL_STALL,
         ETA_STALL, __sp(0), __sp(1), __servo, __hinge, __xb, NP, __best[5], MAC, AUW, ST_PHAT, LL_A[1]/LL_A[0], LL_A[2]/LL_A[0], LL_A[3]/LL_A[0],
         __miss(__best), __trimx(__best), bed[2] - (BM_X - X_NOSE), min(BM_ROOM)];
`;
}

export function interpret(vals, o) {
  if (!Array.isArray(vals) || vals.length !== OUT.length) return null;
  const r = {};
  OUT.forEach((k, i) => { r[k] = typeof vals[i] === "number" ? vals[i] : NaN; });
  const gSp = (r.cnb * r.clr - r.clb0 * r.cnr) / (r.kdh * r.cnr);
  const gRl = (-0.02 - r.clb0) / r.kdh;
  r.dihedral = o.fixDihedral ?? Math.max(0, isFinite(gSp) ? gSp : 0, isFinite(gRl) ? gRl : 0);
  r.clb = r.clb0 + r.dihedral * r.kdh;
  return r;
}

// the limits: [name, value of r, limit, sense (+1: at least, -1: at most), scale of a miss, slack when loosened, digits]
const LIMITS = [
  ["elevon trim beyond 4 deg", (r) => r.trimx, () => 0, -1, 1, 0.1, 1, " deg"],
  ["yaw in a roll", (r, o) => (o.yawPerRoll ? r.cnroll / r.phat : r.cnroll), (o) => o.yawMin, 1, 0.01, 0.001, 3, ""],
  ["dihedral", (r) => r.dihedral, () => 5, -1, 1, 0.2, 1, " deg"],
  ["stall CL", (r) => r.clst, () => 0.85, 1, 0.05, 0.02, 2, ""],
  ["stall start (eta)", (r) => r.etast, () => 0.5, -1, 0.1, 0.02, 2, ""],
  ["main spar room", (r) => r.main, () => 0, 1, 1, 0.1, 1, " mm"],
  ["rear spar room", (r) => r.rear, () => 0, 1, 1, 0.1, 1, " mm"],
  ["servo fit", (r) => r.servo, () => 0, 1, 1, 0.1, 1, " mm"],
  ["room under the printer's height for the nose", (r) => r.room, () => 0, 1, 5, 0.1, 0, " mm"],
  ["room for the joint of body_mid", (r) => r.mid, () => 0, 1, 5, 0.1, 0, " mm"],
  ["hinge slot depth", (r, o) => r.hinge + o.hingeMin, (o) => o.hingeMin, 1, 1, 0.1, 1, " mm"],
];
// (free flying has no elevon and no hinge, hinge: 99; trimx is then the static margin outside its range)
const label = (n, u, r) => (n === LIMITS[0][0] && r.hinge > 90 ? ["static margin out of range by", " %"] : [n, u]);
// the limits a start design misses, loosened to what it has: {name: limit}
export function loosen(r, o) {
  const out = {};
  for (const [n, get, lim, sg, , slack] of LIMITS) if (sg * (get(r, o) - lim(o)) < 0) out[n] = get(r, o) - sg * slack;
  return out;
}
export const limitText = (r, o) => LIMITS.filter(([, get, lim, sg]) => sg * (get(r, o) - lim(o)) < 0)
  .map(([n0, get, lim, sg, , , d, u0]) => { const [n, u] = label(n0, u0, r); return `${n} ${get(r, o).toFixed(d)}${u} (${sg > 0 ? "at least" : "at most"} ${+lim(o).toFixed(3)}${u})`; });

// {ok, viol: the size of all misses (0: feasible), why}
export function feasible(r, o, loose = {}) {
  if (!r || !(r.ld > 0)) return { ok: false, viol: Infinity, why: "no trimmed glide ratio (the estimate failed)" };
  const bad = [];
  let viol = 0;
  const miss = (x, why) => { viol += isFinite(x) ? x : 1e3; bad.push(why); };
  if (r.miss > 0) miss(0.1 + r.miss / 10, `battery needed ${r.miss.toFixed(0)} mm ahead of its bay`);
  if (r.miss < 0) miss(0.1 - r.miss / 10, `battery needed ${(-r.miss).toFixed(0)} mm behind its bay (nose-heavy)`);
  if (!(r.cnb > 0)) miss(0.1 - r.cnb / 0.002, `Cn_beta ${r.cnb.toFixed(4)} (> 0)`);
  for (const [n, get, lim, sg, scale, , d, u] of LIMITS) {
    const v = get(r, o), l = loose[n] ?? lim(o), [name, unit] = label(n, u, r);
    if (!(sg * (v - l) >= 0)) miss(0.1 + sg * (l - v) / scale, `${name} ${v.toFixed(d)}${unit} (${sg > 0 ? "at least" : "at most"} ${+l.toFixed(3)}${unit})`);
  }
  return { ok: bad.length === 0, viol, why: bad.join(", ") };
}

// the start state from a design's values: value(name) -> its expression (undefined: not a parameter)
export function startState(value, o) {
  const rows = parseAirfoils(value("airfoils") ?? ""), num = (n) => parseFloat(value(n));
  const tw = (value("prandtl_twist_k") ?? "").match(/-?[\d.]+/g)?.map(Number);
  const st = { u: rows.map((r) => r.u), uText: rows.map((r) => r.uText), af0: rows.map((r) => r.name), cm0: rows.map((r) => r.cm),
               af: rows.length ? rows.map((r) => r.name) : undefined, sweep: num("sweep"), washout: num("washout"), k1: tw?.[0], k2: tw?.[1], extra: {} };
  if (o.autoNose) { st.nose = num("nose_ext") || 0; if (num("body_mid_len") > 0) st.mid = num("body_mid_len"); }
  const ls = (value("load_shape") ?? "").match(/-?[\d.]+(?:\s*\/\s*[\d.]+)?/g)
    ?.map((t) => t.includes("/") ? t.split("/").map(Number).reduce((a, b) => a / b) : Number(t));
  if (o.twist === "load" && ls?.length) st.ls = ls;
  return st;
}

// the overrides of a candidate state
export function stateOverrides(s) {
  const ov = {};
  // a station keeps the design's own u text and cm while its airfoil is unchanged; a new airfoil gets its polar's cm_ac
  if (s.af) ov.airfoils = airfoilsExpr(s.af.map((name, i) => ({ u: s.u[i], uText: s.uText?.[i], name,
    cm: name === s.af0?.[i] ? s.cm0[i] : `airfoil_${name}_polar()[1]` })));
  if (s.sweep !== undefined) ov.sweep = String(s.sweep);
  if (s.washout !== undefined) ov.washout = String(s.washout);
  if (s.k1 !== undefined) ov.prandtl_twist_k = `[${s.k1}, ${s.k2}, ${+(1 - s.k1 - s.k2).toFixed(4)}]`;
  if (s.ls) ov.load_shape = `[${s.ls.map((x) => +x.toFixed(4)).join(", ")}]`;
  if (s.nose !== undefined) ov.nose_ext = String(s.nose);
  if (s.mid !== undefined) ov.body_mid_len = String(s.mid);
  for (const [k, v] of Object.entries(s.extra || {})) ov[k] = String(v);
  return ov;
}

// coordinate descent. evalState(state) -> Promise<raw __opt values>; log(msg); stop() -> true to stop
export async function optimize({ start, cand, o, evalState, log, progress, stopped }) {
  const cache = new Map();
  const key = (s) => JSON.stringify(s);
  // a result: {s: the score (L/D, or below 0 by how far an infeasible one misses), r, why, st: the state it belongs to}
  let loose = {};
  const grow = o.autoNose && o.bay === "design" && start.nose !== undefined;
  const evalOne = (st) => evalState(st).then((v) => ({ r: interpret(v, o), st }), (e) => ({ r: null, st, err: String(e.message || e) }));
  const rate = (e) => { const f = feasible(e.r, o, loose); return { ...e, s: f.ok ? e.r.ld : -1 - Math.min(f.viol, 1e6), why: e.err || f.why }; };
  const run = async (s) => {
    let e = await evalOne(s);
    if (grow && s.nose > 0 && e.r?.miss < 0) {              // behind its bay in a lengthened nose: from the nose as drawn
      const n = await evalOne({ ...s, nose: 0, ...(s.mid ? { mid: 0 } : {}) });
      if (n.r && (n.r.miss >= 0 || n.r.miss > e.r.miss)) e = n;
    }
    // the battery must sit ahead of its bay: the nose that much longer (its own weight and lift change the balance a little)
    for (let k = 0; grow && k < 5 && e.r?.miss > 0; k++) {
      if (e.r.room < 1) {                                  // body_nose is as tall as the printer: a (longer) body_mid behind it
        const t = await Promise.all(MIDS.filter((m) => m > (e.st.mid || 0)).map((m) => evalOne({ ...e.st, mid: m }))), n = t.find((x) => x.r && x.r.mid >= 0 && x.r.room >= 1);
        if (!n) break;
        e = n;
        continue;
      }
      const n = await evalOne({ ...e.st, nose: e.st.nose + Math.min(Math.floor(e.r.room), Math.ceil(e.r.miss * 1.05 + 1)) });
      if (!n.r || !(n.r.miss < e.r.miss)) break;
      e = n;
    }
    return e;
  };
  const score = async (s) => {
    const k = key(s);
    if (!cache.has(k)) cache.set(k, run(s));
    return rate(await cache.get(k));
  };
  const describe = (tag, s, res) => {
    const r = res.r;
    if (!r) return `${tag}: evaluation failed (${res.why})`;
    return `${tag}: L/D ${r.ld.toFixed(2)} (SM ${r.sm.toFixed(0)} %, CL ${r.cl.toFixed(2)}, trim ${r.de >= 0 ? "+" : ""}${r.de.toFixed(1)} deg, e ${r.e.toFixed(3)}) ` +
      `af ${s.af ? s.af.join("/") : "-"} sweep ${s.sweep} ` +
      (s.ls ? `load_shape [${s.ls.join(", ")}] (realised A3/A1 ${r.a3.toFixed(3)}, A5/A1 ${r.a5.toFixed(3)})` : `washout ${s.washout} k [${s.k1}, ${s.k2}] (load A3/A1 ${r.a3.toFixed(3)})`) +
      (s.nose ? ` nose_ext ${s.nose}` : "") + (s.mid ? ` body_mid_len ${s.mid}` : "") + Object.entries(s.extra || {}).map(([k, v]) => ` ${k} ${v}`).join("") +
      `; dihedral ${r.dihedral.toFixed(1)}, Cn_beta ${r.cnb.toFixed(4)}, stall CL ${r.clst.toFixed(2)} at eta ${r.etast.toFixed(2)}, AUW ${r.auw.toFixed(0)} g` +
      (res.s > 0 ? "" : ` [INFEASIBLE: ${res.why}]`);
  };
  let cur = start;
  if (o.twist === "load" && !cur.ls) {    // the load the design's own twist gives, corrected once for the fuselage's share
    const r0 = interpret(await evalState(cur), o);
    let ls = r0 ? [r0.a3, r0.a5, r0.a7].slice(0, o.loadTerms) : [-1 / 3, 0, 0].slice(0, o.loadTerms);
    const r1 = r0 ? interpret(await evalState({ ...cur, ls }), o) : null;
    if (r1) ls = ls.map((x, j) => x + ([r0.a3, r0.a5, r0.a7][j] - [r1.a3, r1.a5, r1.a7][j]));
    cur = { ...cur, ls: ls.map((x) => +x.toFixed(4)) };
  }
  let res0 = await score(cur);
  cur = res0.st;
  if (o.limits !== "strict" && res0.r) {
    loose = loosen(res0.r, o);
    const t = limitText(res0.r, o);
    if (t.length) log(`the start design misses: ${t.join(", ")} - these limits are loosened to what it has (the result is no worse there; "strict" keeps them)`);
    res0 = await score(cur);
  }
  log(describe("start", cur, res0));
  let best = res0.s;
  const history = [{ tag: "start", s: cur, res: res0 }];
  for (let rnd = 0; rnd < o.rounds; rnd++) {
    let improved = false;
    const twl = cur.ls ? cur.ls.map((_, j) => ["ls", j]) : [["washout"], ["shape"]];
    const moves = [...(cur.af || []).map((_, i) => ["af", i]), ["sweep"], ...twl, ...(grow ? [["nose"]] : []), ...Object.keys(cand.extra || {}).map((k) => ["extra", k])];
    for (const [v, i] of moves) {
      if (stopped()) { log("stopped"); return { best: cur, res: await score(cur), history }; }
      const trials = [];
      if (v === "af") { if (!cand.af?.length) continue; for (const n of cand.af) { const d = structuredClone(cur); d.af[i] = n; trials.push(d); } }
      else if (v === "shape") { if (!cand.shapes?.length || cur.k1 === undefined) continue; for (const [k1, k2] of cand.shapes) trials.push({ ...structuredClone(cur), k1, k2 }); }
      else if (v === "ls") { for (const st of o.loadSteps) { const d = structuredClone(cur); d.ls[i] = +(d.ls[i] + st * (i === 0 ? 1 : 0.5)).toFixed(4); trials.push(d); } }
      else if (v === "nose") { for (const st of [-20, -10, -5, 5, 10, 20]) if (cur.nose + st >= 0) trials.push({ ...structuredClone(cur), nose: cur.nose + st }); }
      else if (v === "extra") { for (const x of cand.extra[i]) { const d = structuredClone(cur); d.extra[i] = x; trials.push(d); } }
      else { const list = v === "sweep" ? cand.sweeps : cand.washouts; if (!list?.length) continue; for (const x of list) trials.push({ ...structuredClone(cur), [v]: x }); }
      progress({ round: rnd + 1, move: v === "af" ? `airfoil u=${cur.u[i].toFixed(2)}` : v === "extra" ? i : v === "ls" ? `load A${2 * i + 3}/A1` : v === "nose" ? "nose length" : v, n: trials.length });
      const res = await Promise.all(trials.map(score));
      let j = 0;
      for (let k = 1; k < trials.length; k++) if (res[k].s > res[j].s) j = k;
      if (res[j].s > best + 1e-3) {
        best = res[j].s; cur = res[j].st; improved = true;
        const tag = `round ${rnd + 1} ${v === "af" ? `airfoil u=${cur.u[i].toFixed(2)}` : v === "extra" ? i : v === "ls" ? `load A${2 * i + 3}/A1` : v === "nose" ? "nose length" : v}`;
        log(describe(tag, cur, res[j]));
        history.push({ tag, s: cur, res: res[j] });
      }
    }
    if (!improved) break;
  }
  const fin = await score(cur);
  log(describe("best", cur, fin));
  return { best: cur, res: fin, history, loose };
}
