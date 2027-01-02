// =====================================================================
//  The repair wizard's analysis and repairs (src/lateral.js, src/repair.js; web/repair.mjs runs them), without a browser
//    lattice:  the Dutch roll of every supplied design against AVL 3.40 (tools/vlm_lat.py --sources py,avl, December 2026)
//    repairs:  a sound design has no finding; designs broken on purpose are repaired: the finding is gone, no design check fails that did not before
//  usage: node test/repair_check.mjs [case name]        FW_CASES: cases at the same time (default 3)
// =====================================================================
import { spawn } from "node:child_process";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { readFiles } from "./engine_vs_native.mjs";
import { loadDesign } from "../src/scad/engine.js";
import { LAT_SNIPPET, lateral } from "../src/lateral.js";

const HERE = path.dirname(fileURLToPath(import.meta.url));
const AVL = { wing580_fin_motor_bodyservo: 0.0804, wing1000_fin: 0.0857, wing1000_fin_motor: 0.0897, wing1000_fin_motor_bodyservo: 0.0833, wing1000_fin_winglet: 0.0821, wing1000_vtail_motor: 0.0819, wing1000_fin_winglet_motor_fpv: 0.0791, wing1000_fin_winglet_rod3: 0.0801,
  wing1500_fin_motor: 0.0802, wing1860_fin_motor: 0.0711, wing1860_fin_motor_opt: 0.1431, wing2200_winglet_motor_sar: 0.0786, wing2500_winglet_motor_flaperon: 0.0737 };
// [design, values that break it, the finding, "gone" | "better", findings not to repair here]
const CASES = [["wing1000_fin_motor", {}, null, "", ""], ["wing1860_fin_motor", { fin: "false" }, "dutch", "gone", ""], ["wing1000_fin_motor", { tail_ballast: "[25, 330]" }, "pitch", "gone", ""], ["wing1000_fin", { load_shape: "[0]" }, "stall", "gone", "rods"],
  ["wing1000_fin_motor", { rear_spar_end: "440" }, "fits", "gone", ""], ["wing2200_winglet_motor_sar", { battery_pos: '"front"' }, "nose", "gone", "rods"], ["wing1500_fin_motor", { main_spar_d: "4", main_spar_gpm: "19", rear_spar_d: "2", rear_spar_gpm: "5" }, "rods", "gone", "dutch,hinges"]];
// a small wing with its fin too close to the CG: the longer tail
CASES.push(["wing580_fin_motor_bodyservo", { cone_len: "43", fin_chord: "[100, 47.5]", fin_h: "97.5", fin_sweep: "29", nose_ext: "65" }, "dutch", "gone", ""]);
// a fuselage too narrow for its two servos: the second does not get past the first
CASES.push(["wing580_fin_motor_bodyservo", { body_width: "72" }, "fits", "gone", "dutch,rods,hinges,tip,yaw,stall,trim,roll,nose"]);
// a 3 m wing whose rods and skin are too soft: it flutters and its elevons reverse below V_D x 1.2
CASES.push(["wing2500_winglet_motor_flaperon", { span: "3000", sweep: "13.3", mid_count: "3", root_len: "234", mid_len: "234", flap_len: "234", hinge_axis_s: "1370", main_spar_end: "1047", rear_spar_end: "917", servo_span_pos: "0.458", hinge_stations: "[]", flaperon_hinge_stations: "[]", dihedral: "0" },
  "reversal", "gone", "hinges,fits,tip,nose,pitch"]);
// free flying: the supplied glider is sound but for its soft rods (as wing1000_fin); with too little twist it does not fly by itself
CASES.push(["wing1000_fin_freeflight", { washout: "8" }, "nose", "gone", "rods"]);
// pins too thick for the fuselage wall
CASES.push(["wing1000_fin_motor", { align_rod: "[3, 15]" }, "fits", "gone", ""]);
const all = [...Object.keys(AVL).map((d) => `lattice ${d}`), ...CASES.map(([d, , f]) => `repair ${f ?? "none"} ${d}`)];

const one = process.argv[2];
if (!one) {
  const t0 = Date.now(), queue = [...all], bad = [];
  const next = async () => { for (let c; (c = queue.shift());) if (await new Promise((done) => spawn(process.execPath, [process.argv[1], c], { stdio: "inherit" }).on("close", done))) bad.push(c); };
  await Promise.all(Array.from({ length: Math.max(1, +process.env.FW_CASES || 3) }, next));
  console.log(bad.length ? `repair check: FAIL (${bad.join("; ")})` : `repair check: ok (${Object.keys(AVL).length} designs against AVL, ${CASES.length} repairs, ${((Date.now() - t0) / 1000).toFixed(0)} s)`);
  process.exit(bad.length ? 1 : 0);
}
const fail = (m) => { console.log(`FAIL ${one}: ${m}`); process.exit(1); };
if (one.startsWith("lattice ")) {
  const d = one.slice(8), p = "designs/zz_lat.scad", G = loadDesign({ ...readFiles(), [p]: `include <${d}.scad>\n${LAT_SNIPPET}` }, p, { part: '"none"' }).run({}).G;
  const r = lateral(G.LAT_TXT, { cg: G.CG_TGT, dihedral: G.dihedral });
  if (!(Math.abs(r.zeta - AVL[d]) < 0.012)) fail(`Dutch roll damping ${r.zeta.toFixed(4)}, AVL ${AVL[d]}`);
  if (!(Math.abs(r.NP - r.NP_EFF) < 0.025 * G.MAC)) fail(`neutral point ${r.NP.toFixed(1)}, the design's ${r.NP_EFF.toFixed(1)} mm`);
} else {
  const [d, set, id, want, skip] = CASES[all.indexOf(one) - Object.keys(AVL).length];
  const out = await new Promise((done) => { let t = ""; const c = spawn(process.execPath, [path.join(HERE, "../repair.mjs"), `designs/${d}.scad`, "--json", ...(id ? ["--fix", "--skip", skip] : []), ...Object.entries(set).flatMap(([k, v]) => ["--set", `${k}=${v}`])], { stdio: ["ignore", "pipe", "inherit"], env: { ...process.env, FW_JOBS: process.env.FW_JOBS || "3" } }); c.stdout.on("data", (b) => (t += b)); c.on("close", () => done(t)); });
  let r; try { r = JSON.parse(out); } catch { fail("no result: " + out.slice(0, 300)); }
  if (!id) { if (r.findings.length) fail("findings in a sound design: " + r.findings.map((f) => `${f.id} ${f.value}`).join("; ")); process.exit(0); }
  const fig = Object.fromEntries(r.figures.map(([n, , , a, b]) => [n, [a, b]])), checks = fig["Failed design checks"], step = r.steps.find((s) => s.id === id);
  if (!r.findings.some((f) => f.id === id)) fail("not found: " + JSON.stringify(r.findings));
  if (!step || step.done === "open" || (want === "gone" && r.left.some((f) => f.id === id))) fail("not repaired: " + JSON.stringify(r.steps) + JSON.stringify(r.left));
  if (id === "reversal" && !(fig["Flutter speed (estimate)"][1] >= 30 && fig["Roll reversal (estimate)"][1] >= 30)) fail("flutter or reversal below 30 m/s: " + JSON.stringify(r.figures));
  if (checks[1] > checks[0]) fail(`failed design checks ${checks[0]} -> ${checks[1]}`);
  if ("dihedral" in r.values && r.values.dihedral !== "0") fail("dihedral as a repair");
}
