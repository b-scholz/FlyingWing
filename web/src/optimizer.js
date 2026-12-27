// =====================================================================
//  Wing optimiser in the browser (tools/optimize_wing.py, lifting line + polars of lib/estimate.scad)
// =====================================================================
//  Objective: the best trimmed glide ratio over CL 0.36 .. 0.60 with the CG at one of the static margins
//  `sms` (whichever is best). Hard constraints (infeasible candidates are discarded):
//    * elevon trim |delta| <= 4 deg at that CG and CL, battery centre for that CG inside the bay
//    * yaw: Cn_beta > 0, yaw in a steady roll >= yawMin (adverse limit)
//    * dihedral (estimate only): the smallest with a neutral spiral and Cl_beta <= -0.02, <= 5 deg
//    * stall: root first (eta <= 0.5) at CL >= 0.85
//    * structure: main and rear spar ends, servo installation, hinge slots >= hingeMin
//  Variables: the airfoil at every station of the design's `airfoils`, sweep, the spanwise load (twist "load", default:
//  the design's load_shape [A3/A1, A5/A1, A7/A1] at cl_design, stepped round the current values - the twist follows from
//  the lifting line, lib/planform.scad; it starts from the load the design's own twist gives) or (twist "prandtl") the
//  washout and the Prandtl twist shape [k1, k2, 1 - k1 - k2], and any numeric design parameter with a candidate list.
//  With the load free, the stability constraints decide how far it goes from the bell toward the elliptic load.
//  Search: coordinate descent - all candidates of one variable evaluated in parallel (worker pool),
//  the best feasible one kept - until a full round brings no improvement.
//  Every candidate is the generated design text + an OpenSCAD snippet that computes the figures, run
//  by the JS engine: the same estimate code as the report and tools/optimize_wing.py.
// =====================================================================
import { airfoilsExpr } from "./model.js";

export const DEFAULTS = {
  airfoils: ["MH60", "MH45", "MH61", "MH62", "MH64", "HS520", "HS522", "HS525", "HS526", "HS3080B", "HS3090B", "EH2010", "EH1590", "S5010", "S5020", "TL54", "TL55", "TL56", "RS004A", "RS005A", "RS005AW2", "SIPKILL1710B", "E184", "E186", "MH49"],
  sweeps: [8, 10, 12, 14, 15, 16, 18, 20, 22, 25],
  washouts: [3, 4, 5, 6, 7, 8, 9, 10, 10.6, 12],
  shapes: (() => { const r = []; for (const k1 of [0.2, 0.35, 0.468, 0.6, 0.8, 1.0]) for (const k2 of [-0.2, 0, 0.16, 0.32, 0.5]) if (k1 + k2 <= 1.3) r.push([k1, k2]); return r; })(),
  sms: [8, 10, 12, 15],
  cls: [0.36, 0.40, 0.44, 0.48, 0.52, 0.56, 0.60],
  yawMin: -0.025,
  yawPerRoll: false,
  hingeMin: 3,
  bay: "design",          // battery centre window: "design" = the design's bay BAY, "hatch" = X -125 .. 0 (the 1.86 m
                          // default's hatch), "any" = anywhere (ballast / a bay that moves with the result)
  rounds: 4,
  fixDihedral: null,
  twist: "load",          // "load": the spanwise load (load_shape) is the variable; "prandtl": washout + prandtl_twist_k
  loadSteps: [-0.16, -0.08, -0.04, -0.02, 0.02, 0.04, 0.08, 0.16],   // tried round the current A3/A1 (A5/A1, A7/A1: half)
  loadTerms: 3,
};

const OUT = ["ld", "sm", "cl", "de", "e", "clb0", "kdh", "cnb", "cnr", "clr", "cnroll", "clst", "etast",
             "main", "rear", "servo", "hinge", "xbatt", "np", "cg", "mac", "auw", "phat", "a3", "a5", "a7"];

export function snippet(o) {
  const xb = o.bay === "hatch" ? ["-125", "0"] : o.bay === "any" ? ["-1e9", "1e9"] : ["BAY[0]", "BAY[1]"];
  return `
__cases = [for (sm = [${o.sms.join(", ")}], c = [${o.cls.join(", ")}]) let(cg = NP_EFF - sm/100*MAC, t = ll_trim(c, cg)) [ld_trim(c, cg), sm, c, t[1]*180/PI, ll_e_trim(c, cg), cg]];
__ok = [for (q = __cases) let(xb = (q[5]*AUW - MX)/battery_mass) if (abs(q[3]) <= 4 && xb >= ${xb[0]} && xb <= ${xb[1]}) q];
__best = len(__ok) == 0 ? [0, 0, 0, 0, 0, NP_EFF] : let(m = max([for (q = __ok) q[0]])) [for (q = __ok) if (q[0] == m) q][0];
__kdh = -(2*LL_A2*PI/180/(ST_S*ST_B))*ll_int(function(q) q[0] >= bw ? q[2]*q[0] : 0);
__sp = function(i) let(se = spar_end_s(i), od = 2*(tube_r([main_spar_d, rear_spar_d][i]) + slit_w/2 + line_width))
       thick(spar_chord_f(i, se), se) - (od + 2*line_width + 0.5);
__servo = FS_PR ? min(min(fp_case_fit(), fp_arm_fit(), fp_crank_fit(), fp_rod_fit(), fp_push_fit()) - 0.2, fp_servo_gap() - 1, fp_joiner_gap() - 1)
        : FS_HO ? min(fs_mid_gap() - 1, fs_joiner_gap() - 0.5, FS_IN_FIT)            // (horn drive: the report's checks)
      : FS ? min(min(fs_case_fit(), fs_arm_fit(), fs_rod_fit()) - 0.2, fs_mid_gap() - 1, fs_joiner_gap() - 0.5)
        : min(min(sv_box_fit(), sv_arm_fit()) - 0.2, sv_scr_fit() - 0.5, SV_HMIN - (SV_TRAY + servo_tray_t + 0.3));
__hinge = min(concat([for (i = [0:HS_N-1]) hs_depth("elevon", i)], [for (i = [0:HS_N-1]) hs_depth("wing", i)])) - ${o.hingeMin};
__xb = (__best[5]*AUW - MX)/battery_mass;
__opt = [__best[0], __best[1], __best[2], __best[3], __best[4], ST_CLB_SW, __kdh, ST_CNB, ST_CNR, ST_CLR, ST_CN_ROLL, CL_STALL,
         ETA_STALL, __sp(0), __sp(1), __servo, __hinge, __xb, NP, __best[5], MAC, AUW, ST_PHAT, LL_A[1]/LL_A[0], LL_A[2]/LL_A[0], LL_A[3]/LL_A[0]];
`;
}

export function interpret(vals, o) {
  if (!Array.isArray(vals) || vals.length !== OUT.length) return null;
  const r = {};
  OUT.forEach((k, i) => { r[k] = typeof vals[i] === "number" ? vals[i] : NaN; });
  r.ok = r.ld > 0;
  const gSp = (r.cnb * r.clr - r.clb0 * r.cnr) / (r.kdh * r.cnr);
  const gRl = (-0.02 - r.clb0) / r.kdh;
  r.dihedral = o.fixDihedral ?? Math.max(0, isFinite(gSp) ? gSp : 0, isFinite(gRl) ? gRl : 0);
  r.clb = r.clb0 + r.dihedral * r.kdh;
  return r;
}

export function feasible(r, o) {
  if (!r || !(r.ld > 0)) return { ok: false, why: "no trim / battery outside the bay" };
  const yaw = o.yawPerRoll ? r.cnroll / r.phat : r.cnroll;
  const checks = [["Cn_beta", r.cnb > 0], ["yaw", yaw >= o.yawMin], ["dihedral", r.dihedral <= 5],
                  ["stall", r.etast <= 0.5 && r.clst >= 0.85], ["main spar", r.main >= 0], ["rear spar", r.rear >= 0],
                  ["servo", r.servo >= 0], ["hinge", r.hinge >= 0]];
  const bad = checks.filter(([, ok]) => !ok).map(([n]) => n);
  return { ok: bad.length === 0, why: bad.join(", ") };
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
  for (const [k, v] of Object.entries(s.extra || {})) ov[k] = String(v);
  return ov;
}

// coordinate descent. evalState(state) -> Promise<raw __opt values>; log(msg); stop() -> true to stop
export async function optimize({ start, cand, o, evalState, log, progress, stopped }) {
  const cache = new Map();
  const key = (s) => JSON.stringify(s);
  const score = async (s) => {
    const k = key(s);
    if (!cache.has(k)) cache.set(k, evalState(s).then((v) => { const r = interpret(v, o); const f = feasible(r, o); return { s: f.ok ? r.ld : -1, r, why: f.why }; }, (e) => ({ s: -1, r: null, why: String(e.message || e) })));
    return cache.get(k);
  };
  const describe = (tag, s, res) => {
    const r = res.r;
    if (!r) return `${tag}: evaluation failed (${res.why})`;
    return `${tag}: L/D ${r.ld.toFixed(2)} (SM ${r.sm.toFixed(0)} %, CL ${r.cl.toFixed(2)}, trim ${r.de >= 0 ? "+" : ""}${r.de.toFixed(1)} deg, e ${r.e.toFixed(3)}) ` +
      `af ${s.af ? s.af.join("/") : "-"} sweep ${s.sweep} ` +
      (s.ls ? `load_shape [${s.ls.join(", ")}] (realised A3/A1 ${r.a3.toFixed(3)}, A5/A1 ${r.a5.toFixed(3)})` : `washout ${s.washout} k [${s.k1}, ${s.k2}] (load A3/A1 ${r.a3.toFixed(3)})`) +
      Object.entries(s.extra || {}).map(([k, v]) => ` ${k} ${v}`).join("") +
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
  log(describe("start", cur, res0));
  let best = res0.s;
  const history = [{ tag: "start", s: cur, res: res0 }];
  for (let rnd = 0; rnd < o.rounds; rnd++) {
    let improved = false;
    const twl = cur.ls ? cur.ls.map((_, j) => ["ls", j]) : [["washout"], ["shape"]];
    const moves = [...(cur.af || []).map((_, i) => ["af", i]), ["sweep"], ...twl, ...Object.keys(cand.extra || {}).map((k) => ["extra", k])];
    for (const [v, i] of moves) {
      if (stopped()) { log("stopped"); return { best: cur, res: await score(cur), history }; }
      const trials = [];
      if (v === "af") { if (!cand.af?.length) continue; for (const n of cand.af) { const d = structuredClone(cur); d.af[i] = n; trials.push(d); } }
      else if (v === "shape") { if (!cand.shapes?.length || cur.k1 === undefined) continue; for (const [k1, k2] of cand.shapes) trials.push({ ...structuredClone(cur), k1, k2 }); }
      else if (v === "ls") { for (const st of o.loadSteps) { const d = structuredClone(cur); d.ls[i] = +(d.ls[i] + st * (i === 0 ? 1 : 0.5)).toFixed(4); trials.push(d); } }
      else if (v === "extra") { for (const x of cand.extra[i]) { const d = structuredClone(cur); d.extra[i] = x; trials.push(d); } }
      else { const list = v === "sweep" ? cand.sweeps : cand.washouts; if (!list?.length) continue; for (const x of list) trials.push({ ...structuredClone(cur), [v]: x }); }
      progress({ round: rnd + 1, move: v === "af" ? `airfoil u=${cur.u[i].toFixed(2)}` : v === "extra" ? i : v === "ls" ? `load A${2 * i + 3}/A1` : v, n: trials.length });
      const res = await Promise.all(trials.map(score));
      let j = 0;
      for (let k = 1; k < trials.length; k++) if (res[k].s > res[j].s) j = k;
      if (res[j].s > best + 1e-3) {
        best = res[j].s; cur = trials[j]; improved = true;
        const tag = `round ${rnd + 1} ${v === "af" ? `airfoil u=${cur.u[i].toFixed(2)}` : v === "extra" ? i : v === "ls" ? `load A${2 * i + 3}/A1` : v}`;
        log(describe(tag, cur, res[j]));
        history.push({ tag, s: cur, res: res[j] });
      }
    }
    if (!improved) break;
  }
  const fin = await score(cur);
  log(describe("best", cur, fin));
  return { best: cur, res: fin, history };
}
