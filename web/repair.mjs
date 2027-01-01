#!/usr/bin/env node
// =====================================================================
//  The repair wizard (src/repair.js) from the command line: what the analysis finds wrong with a design, and its repair
// =====================================================================
//  usage: node web/repair.mjs designs/x.scad [--fix] [--only id,id] [--skip id,id] [--use finding=procedure,...] [--set name=value ...] [--out designs/y.scad] [--json]
//  without --fix: the findings only. --fix: the repairs; --out writes them as a design that includes the first one (a new file).
//  --set: a parameter of the design changed first. The ids are those of the list. FW_JOBS: worker threads (default: up to 6)
// =====================================================================
import fs from "fs";
import os from "os";
import path from "path";
import { fileURLToPath } from "url";
import { Worker, isMainThread, parentPort, workerData } from "worker_threads";
import { loadDesign, NullBuilder } from "./src/scad/engine.js";
import { LAT_SNIPPET, lateral } from "./src/lateral.js";
import { reportData } from "./src/report_data.js";
import { cleanLines, isFail } from "./src/checks.js";
import { REPAIR_VALUES, REPAIR_SNIPPET, measure, findings, figures, repairDesign } from "./src/repair.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
if (!isMainThread) {
  const { files, path: p } = workerData, cache = new Map();
  class Quiet extends NullBuilder { user(name, bg, fn) { if (name !== "report") fn(); } }
  parentPort.on("message", ({ id, text, values, report, lat }) => {
    try {
      const pc = new Map(cache), prog = loadDesign({ ...files, [p]: text }, p, { part: '"none"' }, { parsedCache: pc });
      for (const [k, a] of pc) if (k !== p) cache.set(k, a);
      const o = report ? prog.run({}) : prog.run({}, new Quiet());
      parentPort.postMessage({ id, lines: o.echo, values: Object.fromEntries(values.map((n) => [n, o.G[n]])), lat: lat ? lateral(o.G.LAT_TXT) : null });
    } catch (e) { parentPort.postMessage({ id, error: String(e?.message || e) }); }
  });
} else {
  const args = process.argv.slice(2), many = (k) => args.flatMap((a, i) => (a === k ? [args[i + 1]] : [])), opt = (k) => many(k)[0], has = (k) => args.includes(k);
  const name = path.basename(args.find((a) => /\.scad$/.test(a) && a !== opt("--out")) || "");
  const files = {};
  for (const d of ["lib", "designs", "airfoils"]) for (const f of fs.readdirSync(path.join(ROOT, d))) if (f.endsWith(".scad")) files[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");
  if (!files[`designs/${name}`]) { console.error("usage: node web/repair.mjs designs/x.scad [--fix] [--only id,id] [--skip id,id] [--use finding=procedure] [--set name=value] [--out designs/y.scad] [--json]"); process.exit(2); }
  const out = opt("--out");
  if (out && fs.existsSync(out)) { console.error(`${out} exists already: choose a new name`); process.exit(2); }
  const set = Object.fromEntries(many("--set").map((s) => [s.slice(0, s.indexOf("=")), s.slice(s.indexOf("=") + 1)]));
  const n = Math.max(1, +process.env.FW_JOBS || Math.min(6, os.cpus().length - 1)), P = "designs/_repair.scad", queue = [], idle = [], wait = new Map(); let seq = 0;
  const pump = () => { while (idle.length && queue.length) idle.pop().postMessage(queue.shift()); };
  const pool = Array.from({ length: n }, () => { const w = new Worker(fileURLToPath(import.meta.url), { workerData: { files, path: P } }); w.on("message", (r) => { idle.push(w); const q = wait.get(r.id); wait.delete(r.id); r.error ? q.reject(new Error(r.error)) : q.resolve(r); pump(); }); idle.push(w); return w; });
  const run = (text, values, o = {}) => new Promise((resolve, reject) => { const id = ++seq; wait.set(id, { resolve, reject }); queue.push({ id, text, values, ...o }); pump(); });
  const assign = (ov) => Object.entries(ov).map(([k, v]) => `${k} = ${v};`).join("\n"), text = (ov) => `include <${name}>\n${assign({ ...set, ...ov })}\n`;
  const REPORT = fs.readFileSync(path.join(ROOT, "tools/report_data.scad"), "utf8"), SN = REPAIR_SNIPPET(REPORT);
  const analyse = (ov) => run(text(ov) + SN, [...REPAIR_VALUES, "RD_TXT", "STR_TXT"], { report: true, lat: true }).then((r) => measure({ ...r, RD_TXT: r.values.RD_TXT, STR_TXT: r.values.STR_TXT }));
  const evaluate = (ov) => run(text(ov) + LAT_SNIPPET, REPAIR_VALUES, { report: true, lat: true }).then((r) => ({ np: r.lat.NP, cg0: r.lat.CG0, values: r.values, fails: cleanLines(r.lines).filter(isFail) }));
  const structure = { designOf: text, batch: n, evalText: (t, k = "STR_TXT") => run(t, [k]).then((r) => r.values[k]), failures: (ov) => evaluate(ov).then((r) => r.fails), numbers: (ov) => run(`${text(ov)}${REPORT}\nRD_TXT = str(RD);`, ["RD_TXT"]).then((r) => reportData(r.values.RD_TXT, name)) };
  const say = (...a) => { if (!has("--json")) console.log(...a); };
  const t0 = Date.now(), m = await analyse({}), found = findings(m), list = (f) => `  ${f.level === "fail" ? "✕" : "!"} ${f.title} [${f.id}]: ${f.value} (needed: ${f.need})` + (f.advice ? `\n      ${f.advice}` : "") + (f.procedures.length ? `\n      procedures: ${f.procedures.map((p) => `${p.name} [${p.id}]`).join(", ")}` : "") + f.lines.map((l) => `\n      ${l.slice(0, 220)}`).join("");
  say(`${name}: ${found.length ? "" : "nothing to repair"}`); found.forEach((f) => say(list(f)));
  let r = null;
  if (has("--fix")) {
    const ids = (k) => (opt(k) || "").split(",").filter(Boolean), only = ids("--only"), choice = Object.fromEntries(ids("--use").map((x) => x.split("=")));
    for (const f of found) if (ids("--skip").includes(f.id) || (only.length && !only.includes(f.id))) choice[f.id] = "skip";
    r = await repairDesign({ analyse, evaluate, structure, motor: m.v.motor, fuselageServos: m.v.servo_place === "fuselage" }, { choice, start: m, log: (s) => {
      if (s.state === "busy") return say(`repairing: ${s.title} ...`);
      say(`  ${{ repaired: "✓ repaired", better: "~ better, not all the way", open: "✕ no repair found" }[s.done]}${s.procedure ? ` - ${s.procedure}: ${Object.entries(s.set).map(([k, v]) => `${k} = ${v}`).join(", ")} -> ${s.to}; glide ${(100 * s.glide).toFixed(1)} %, ${s.mass >= 0 ? "+" : ""}${s.mass.toFixed(0)} g` : ""}`); for (const t of s.tried) say(`      not used: ${t}`);
    } });
    for (const [k, u, d, a, b] of figures(r.before, r.after)) say(`  ${k.padEnd(28)} ${a.toFixed(d).padStart(9)} -> ${b.toFixed(d).padStart(9)} ${u}`);
    say(r.left.length ? `left: ${r.left.map((f) => `${f.title} (${f.value})${f.advice || f.hand ? ` - ${f.advice || f.hand}` : ""}`).join("; ")}` : "left: nothing");
    if (out) { fs.writeFileSync(out, `// ${name} repaired by web/repair.mjs\ninclude <${name}>\n${assign({ ...set, ...r.ov })}\n`); say(`written: ${out}`); }
  }
  say(`(${((Date.now() - t0) / 1000).toFixed(0)} s)`);
  const plain = (f) => ({ id: f.id, title: f.title, level: f.level, value: f.value, need: f.need });
  if (has("--json")) console.log(JSON.stringify({ findings: found.map(plain), ...(r && { values: r.ov, steps: r.steps.map(({ id, done, procedure, set: s, tried }) => ({ id, done, procedure, set: s, tried })), left: r.left.map(plain), figures: figures(r.before, r.after) }) }));
  for (const w of pool) w.terminate();
}
