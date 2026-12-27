// =====================================================================
//  LW-PLA constants from the bending-shear test (the formulas and names of tools/material.py, compared by
//  tests/python/test_material.py; the derivation is in that file and in docs/print-test.md, step 5)
// =====================================================================
export const RANGE = { E: [100, 5000], G: [30, 2000], st_z: [0.5, 60], tau: [0.5, 40] };
const G0 = 9.81e-3;                       // N per g
const has = (x) => x !== null && x !== undefined;
const mean = (l) => l.reduce((a, b) => a + b, 0) / l.length;

export function section(d, t) {
  const r = d / 2;
  return { r, A: 2 * Math.PI * r * t, I: Math.PI * r ** 3 * t, J: 2 * Math.PI * r ** 3 * t, Ae: Math.PI * r * r };
}
function fit(rows) {
  const R = rows.filter(([y]) => y > 0).map(([y, a, b]) => [a / y, b / y]);
  if (!R.length) return null;
  let s11 = 0, s22 = 0, s12 = 0, b1 = 0, b2 = 0;
  for (const [a, b] of R) { s11 += a * a; s22 += b * b; s12 += a * b; b1 += a; b2 += b; }
  const det = s11 * s22 - s12 * s12;
  if (det > 1e-9 * s11 * s22) {
    const p = (b1 * s22 - b2 * s12) / det, c = (b2 * s11 - b1 * s12) / det;
    if (c >= 0 && p > 0) return [p, c, true];
  }
  return [b1 / s11, 0, false];
}
export function evaluate(rows, geo) {
  const { d, e, arm: a } = geo, out = { notes: [], n: 0 };
  const use = rows.filter((r) => r.F_g);
  const twist = use.filter((r) => has(r.drop_l) && has(r.drop_r)).map((r) =>
    [Math.atan((r.drop_r - r.drop_l) / (2 * a)) / (r.F_g * G0 * a), r.L / section(d, r.t).J, 1]);
  let q = fit(twist);
  if (q) {
    out.G = 1 / q[0]; out.give_t = q[1];
    if (!q[2]) out.notes.push("twist: no clamp correction (needs both tube lengths, and the short one stiffer per mm)");
  }
  const bend = use.filter((r) => has(r.drop_l0) && has(r.drop_r0)).map((r) => {
    const s = section(d, r.t), Le = r.L + e;
    return [(r.drop_l0 + r.drop_r0) / 2 / (r.F_g * G0) - (has(out.G) ? r.L / (0.5 * out.G * s.A) : 0), (Le ** 3 - e ** 3) / (3 * s.I), Le * Le];
  });
  q = fit(bend);
  if (q) {
    out.E = 1 / q[0]; out.give_b = q[1];
    if (!q[2]) out.notes.push("bending: no clamp correction (needs both tube lengths, and the short one stiffer)");
  }
  out.n = Math.max(twist.length, bend.length);
  const brk = rows.filter((r) => r.break_g);
  const sig = (r) => (r.break_g + (r.bar_g || 0)) * G0 * (r.L + e) * d / 2 / section(d, r.t).I;
  const st = brk.filter((r) => r.break_at !== "arm").map(sig);
  if (st.length) out.st_z = mean(st);
  const ta = [];
  for (const r of brk.filter((x) => x.break_at === "arm")) {
    const tq = r.break_g * G0 * a / (2 * section(d, r.t).Ae * r.t);
    if (!has(out.st_z)) { out.notes.push("tau needs a tube broken at the centre too (st_z)"); continue; }
    const u = sig(r) / out.st_z;
    if (u >= 0.9) out.notes.push(`a tube broken on the arm failed in bending (${(100 * u).toFixed(0)} % of st_z): no shear strength from it`);
    else ta.push(tq / Math.sqrt(1 - u * u));
  }
  if (ta.length) out.tau = mean(ta);
  for (const k of Object.keys(RANGE))
    if (has(out[k]) && !(out[k] >= RANGE[k][0] && out[k] <= RANGE[k][1])) {
      out.notes.push(`${k} = ${out[k].toPrecision(3)} MPa is not plausible: check the readings and units; not used`); delete out[k];
    }
  return out;
}
