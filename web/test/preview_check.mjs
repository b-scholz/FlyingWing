// =====================================================================
//  The part previews show the openings of a part (src/scad/capture.js, CUTS): in body_tail and body_end of a one-section
//  wing and of a two-section wing the fin's groove is open from the skin down to its floor; the hatch slot is open, too
//  the exploded flap / drive view of every design shows its parts and no clipping block
//  usage: node test/preview_check.mjs
// =====================================================================
import { spawn } from "node:child_process";
import { readFiles } from "./engine_vs_native.mjs";
import { loadDesign } from "../src/scad/engine.js";
import { CaptureBuilder } from "../src/scad/capture.js";

const files = readFiles();
let bad = 0, n = 0;
const yes = (what, v) => { n++; if (!v) { bad++; console.log("FAIL " + what); } };
const JOBS = 4, job = process.argv[2] === undefined ? -1 : Number(process.argv[2]);      // (job: a child process with its share of the designs)
// (a short tail: the fin's groove runs across the joint of body_tail and body_end; with the 0.58 m design's own long tail it is all in body_end)
const SHORT = "\ncone_len = 43;\nfin_chord = [100, 47.5];\n";
if (job < 0) for (const d of ["wing580_fin_motor_bodyservo", "wing1000_fin_motor"]) for (const part of ["body_tail", "body_end"]) {
  const path = `designs/${d}.scad`, gb = new CaptureBuilder({ cuts: true });
  // the groove halfway along its flat floor in this part: X, the skin and the floor there, the bed (parts print nose up: z = bed - X)
  const G = loadDesign({ ...files, [path]: files[path] + SHORT + "\nPV = let(X = part == \"body_tail\" ? (FIN_XF + tail_x)/2 : (tail_x + FIN_XR)/2) [X, fin_top(X), fg_z(X), fin_sw(X), part == \"body_tail\" ? tail_x : CONE_X2, cav_mid(0)];\n" },
    path, { part: JSON.stringify(part), side: '"left"' }).run({}, gb).G;
  const [X, top, floor, w, bed] = G.PV, z = bed - X + 0.0137, hits = [];
  // the surface met by the line down the middle (x = 0.0071) of the print layer z: only the groove's floor and the belly, no skin over it
  for (const m of gb.result()) for (let i = 0; i < m.idx.length; i += 3) {
    const p = [0, 1, 2].map((k) => [0, 1, 2].map((a) => m.pos[3 * m.idx[i + k] + a])), x0 = 0.0071;
    const det = (p[1][0] - p[0][0]) * (p[2][2] - p[0][2]) - (p[2][0] - p[0][0]) * (p[1][2] - p[0][2]); if (Math.abs(det) < 1e-12) continue;
    const s = ((x0 - p[0][0]) * (p[2][2] - p[0][2]) - (p[2][0] - p[0][0]) * (z - p[0][2])) / det, t = ((p[1][0] - p[0][0]) * (z - p[0][2]) - (x0 - p[0][0]) * (p[1][2] - p[0][2])) / det;
    if (s >= 0 && t >= 0 && s + t <= 1) hits.push(p[0][1] + s * (p[1][1] - p[0][1]) + t * (p[2][1] - p[0][1]));
  }
  const y = Math.max(...hits.map(Math.abs)), near = (v) => hits.some((h) => Math.abs(Math.abs(h) - Math.abs(v)) < 0.15);
  yes(`${d} ${part}: groove ${(top - floor).toFixed(1)} mm deep, ${(2 * w).toFixed(1)} wide: its floor is not drawn (surfaces at ${hits.map((h) => h.toFixed(1))})`, near(floor));
  yes(`${d} ${part}: the skin still covers the groove`, !hits.some((h) => Math.abs(h - top) < 0.15 || Math.abs(h + top) < 0.15 && Math.abs(Math.abs(floor) - top) > 0.3));
}
// the exploded flap / drive view of every design: no module missing, and no clipping cube (1 m) drawn where its partner is empty
const wing = ["LightSkyBlue", "WhiteSmoke"], surf = "RoyalBlue";
const views = Object.keys(files).filter((f) => /^designs\/wing[^/]*\.scad$/.test(f)).sort();
if (job >= 0) for (const path of views.filter((f, i) => i % JOBS === job)) {
  const gb = new CaptureBuilder({}), r = loadDesign(files, path, { part: '"exploded_flap"', side: '"left"' }).run({}, gb), ms = gb.result(), size = (m) => {
    const d = [0, 1, 2].map((a) => { let lo = Infinity, hi = -Infinity; for (const i of m.idx) { const v = m.pos[3 * i + a]; if (v < lo) lo = v; if (v > hi) hi = v; } return hi - lo; }); return d.sort((p, q) => p - q)[1]; };   // (the middle side: a hinge row is long, but narrow)
  const unknown = r.warnings.filter((w) => /unknown/i.test(w)), big = ms.filter((m) => size(m) > 400).map((m) => `${m.color} ${size(m).toFixed(0)} mm wide`);
  yes(`${path} exploded_flap: ${unknown}`, !unknown.length);
  yes(`${path} exploded_flap: a block is drawn (${big})`, !big.length);
  yes(`${path} exploded_flap: the wing part or the control surface is missing`, ms.some((m) => wing.includes(m.color) && m.idx.length > 300) && ms.some((m) => m.color === surf && m.idx.length > 300));
}
if (job >= 0) process.exit(bad ? 1 : 0);
const codes = await Promise.all(Array.from({ length: JOBS }, (_, j) => new Promise((done) => spawn(process.execPath, [process.argv[1], String(j)], { stdio: "inherit" }).on("close", done))));
n += 3 * views.length; bad += codes.filter((c) => c !== 0).length;
console.log(bad ? `preview check: FAIL (${bad} of ${n})` : `preview check: ok (${n} checks)`);
process.exit(bad ? 1 : 0);
