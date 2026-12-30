// =====================================================================
//  Carbon rods and hinges of the browser (src/structure.js) against the desktop tools' results
// =====================================================================
//  The references are those of tools/aeroelastic.py (loads, utilisation) and tools/spar_opt.py (flutter speed) for the supplied
//  designs; the tolerances say how far the estimates may be off (loads and utilisation: rather to the safe side).
//  usage: node test/structure_check.mjs          every case, each in a process of its own (up to 4 at the same time)
//         node test/structure_check.mjs <n>      case n only
// =====================================================================
import fs from "fs";
import path from "path";
import os from "os";
import { spawn } from "child_process";
import { fileURLToPath } from "url";
import { loadDesign } from "../src/scad/engine.js";
import { reportData } from "../src/report_data.js";
import { cleanLines, isFail } from "../src/checks.js";
import { gather, gatherOwn, SNIPPET, placeHinges, rodModel, sizeRods, optimizeStructure, section } from "../src/structure.js";

const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname), "../..");
const files = {};
for (const d of ["lib", "designs", "airfoils"]) for (const f of fs.readdirSync(path.join(ROOT, d))) if (f.endsWith(".scad")) files[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");
const snippet = fs.readFileSync(path.join(ROOT, "tools/report_data.scad"), "utf8");
let bad = 0, n = 0;
const yes = (what, v) => { n++; if (!v) { bad++; console.log(`FAIL ${what}`); } };

// a square tube 10 x 10, wall 0.5: I = 2 (t b h^2/4) + 2 (t h^3/12)
yes("thin-walled section", Math.abs(section([[0, 0], [10, 0], [10, 10], [0, 10]], 0.5).I - (2 * 0.5 * 10 * 25 + 2 * 0.5 * 1000 / 12)) < 1e-6);

function design(name, extra = {}) {
  const p = `designs/${name}.scad`, base = files[p];
  const designOf = (ov) => base + "\n" + Object.entries({ ...extra, ...ov }).map(([k, v]) => `${k} = ${v};\n`).join("");
  const run = (text) => loadDesign({ ...files, [p]: text }, p, { part: '"none"' }).run();
  return { designOf, evalText: async (t, k = "STR_TXT") => run(t).G[k], numbers: async (ov) => reportData(run(`${designOf(ov)}\n${snippet}\nRD_TXT = str(RD);\n`).G.RD_TXT, name),
    failures: async (ov) => cleanLines(run(designOf(ov)).echo).filter(isFail) };
}
const total = (S, q) => q.slice(1).reduce((s, v, i) => s + (v + q[i]) / 2 * (S.st[i + 1].s - S.st[i].s), 0);

// [design, overrides, flutter m/s, { surface: [N at V_D, utilisation] }]
const FLAPS = { flaperon: "true", servo_place: '"fuselage"' };
const cases = [["wing1000_fin", {}, 30.8, { elevon: [2.2, 0.99] }], ["wing1000_fin", { hinge_stations: "[0.2286, 0.3877, 0.706, 0.8047]" }, 30.8, { elevon: [2.2, 1.48] }],
  ["wing2200_winglet_motor_sar", {}, 32.6, { elevon: [2.1, 0.98] }], ["wing1860_fin_motor", {}, 34.5, { elevon: [1.8, 0.58] }],
  ["wing2500_winglet_motor_flaperon", {}, 30.8, { flaperon: [5.5, 0.96] }], ["wing2200_winglet_motor_sar", FLAPS, 34.9, { flaperon: [4.0, 0.94] }]].map(([name, extra, vf, surf]) => async () => {
  const d = design(name, extra), t = `${name}${extra.flaperon ? " with flaps" : ""}: `, X = await gather(d.evalText, d.designOf, {}, await d.numbers({})), r = sizeRods(X);
  yes(`${t}flutter ${r.cur.v.toFixed(1)} against ${vf}`, r.cur.v > 0.8 * vf && r.cur.v < 1.08 * vf);
  for (const S of X.surf) {
    const h = placeHinges(X, S), ref = surf[S.name]; if (!ref) continue;
    const N = total(S, h.loads[0]);
    yes(`${t}${S.name} load ${N.toFixed(1)} N against ${ref[0]}`, N > 0.78 * ref[0] && N < 1.3 * ref[0]);
    yes(`${t}${S.name} utilisation ${h.uCur.toFixed(2)} against ${ref[1]}`, h.uCur > 0.78 * ref[1] && h.uCur < 1.8 * ref[1]);
    if (h.isNew) yes(`${t}${S.name}: the new layout is better`, h.u < h.uCur && h.best.every((s, i) => i === 0 || s > h.best[i - 1] + 10) && S.free.every(([a, b]) => h.best.filter((s) => s > a && s < b).length >= 2));
  }
});
// flaps hung at mid span only (as they once were): the search must leave that span, and the report must stay clean
cases.push(async () => {
  const d = design("wing2200_winglet_motor_sar", { ...FLAPS, flaperon_hinge_stations: "[0.4008, 0.4711, 0.6957, 0.8594]" });
  const r = await optimizeStructure({ ...d, want: { rods: true, hinges: true } }), h = r.hinges.find((q) => q.name === "flaperon");
  yes(`clustered flap hinges: ${r.ov.flaperon_hinge_stations}, utilisation ${h.uCur.toFixed(2)} -> ${h.u.toFixed(2)}, s ${h.best}`, r.ov.flaperon_hinge_stations && h.best[0] < 70 && h.best[h.best.length - 1] > 330 && h.u < 1.2 * 0.93);
  yes("no new failure in the design report", (await d.failures(r.ov)).length <= (await d.failures({})).length);
});
// roll reversal against tools/aeroelastic.py (m/s): rather below it than above; deeper airfoils raise it
for (const [name, extra, ref] of [["wing1000_fin", {}, 71.7], ["wing1500_fin_motor", {}, 72.0], ["wing1860_fin_motor", {}, 52.7], ["wing2200_winglet_motor_sar", {}, 40.4], ["wing2500_winglet_motor_flaperon", {}, 30.0]]) cases.push(async () => {
  const rev = async (ov) => { const d = design(name, { ...extra, ...ov }), M = rodModel(gatherOwn(await d.evalText(d.designOf({}) + SNIPPET), await d.numbers({}))); return M.reversal(M.cur); };
  const v = await rev({}), deep = await rev({ root_thickness_scale: "1.3", tip_thickness_scale: "1.3" });
  yes(`${name}: roll reversal ${v.toFixed(1)} against ${ref}`, v > 0.74 * ref && v < 1.05 * ref);
  yes(`${name}: 30 % deeper ${v.toFixed(1)} -> ${deep.toFixed(1)}`, deep > 1.12 * v);
});
// a rod recommendation is buildable: with 2 wing sections both rods reach into the outer one
cases.push(async () => {
  const d = design("wing1000_fin_motor"), r = await optimizeStructure({ ...d, want: { rods: true, hinges: false } });
  yes("lighter rods for wing1000_fin_motor", r.rods.best && r.rods.best.mass < r.rods.cur.mass && r.rods.best.me > 228 && r.rods.best.re > 228 && !r.ov.hinge_stations);
});

if (process.argv[2] !== undefined) {
  await cases[+process.argv[2]]();
  console.log(`case ${process.argv[2]}: ${bad ? `${bad} of ${n} failed` : `ok (${n} checks)`}`);
  process.exit(bad ? 1 : 0);
}
const queue = cases.map((_, i) => i);
const worker = async () => {
  while (queue.length) {
    const code = await new Promise((done) => spawn(process.execPath, [fileURLToPath(import.meta.url), String(queue.shift())], { stdio: "inherit" }).on("close", done));
    if (code !== 0) bad++;                // a crash or a signal (code null) is a failure as well
  }
};
await Promise.all(Array.from({ length: Math.max(1, Math.min(4, os.cpus().length - 1)) }, worker));
console.log(bad ? `structure check: ${bad} of ${cases.length + 1} cases failed` : `structure check: ok (${cases.length} cases)`);
process.exit(bad ? 1 : 0);
