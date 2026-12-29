// =====================================================================
//  The Wingspan and Printer settings (web/src/settings.js, fitWing in web/src/wizard.js) on the repository's designs: other spans and a
//  smaller printer give a design without an assertion whose parts fit the printer; back at the first span the wing is the first one
//  usage: node test/span_check.mjs [design ...]
// =====================================================================
import fs from "fs";
import path from "path";
import os from "os";
import { execFile } from "child_process";
import { fileURLToPath } from "url";
import { designParams } from "../src/model.js";
import { fitWing } from "../src/wizard.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../.."), FILES = {};
for (const d of ["lib", "designs", "airfoils"]) for (const f of fs.readdirSync(path.join(ROOT, d))) if (f.endsWith(".scad")) FILES[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");
const names = process.argv.length > 2 ? process.argv.slice(2) : fs.readdirSync(path.join(ROOT, "designs")).filter((f) => /^wing\d+_[a-z0-9_]*\.scad$/.test(f) && !/_opt\d*\./.test(f)).map((f) => f.replace(".scad", ""));
const tmp = fs.mkdtempSync(path.join(os.tmpdir(), "fw-span-")), jobs = [];
let bad = 0;
const fail = (m) => { bad++; console.log("FAIL " + m); };
for (const n of names) {
  const start = Object.fromEntries(designParams(FILES, `designs/${n}.scad`).params.map((p) => [p.name, p.expr.replace(/\/\/[^\n]*/g, "").trim()])), s0 = +start.span;
  for (const [f, bed] of [[0.8, start.bed], [0.93, start.bed], [1.07, start.bed], [1.25, start.bed], [1, "[220, 220, 220]"]]) {
    const span = Math.min(3000, Math.max(500, Math.round(s0 * f / 10) * 10)), ov = fitWing(start, start, span, bed), now = { ...start, ...ov }, back = { ...now, ...fitWing(now, start, s0, start.bed) };
    for (const [k, v] of Object.entries(start)) if (back[k] !== v) fail(`${n}: ${span} mm and back: ${k} = ${back[k]} instead of ${v}`);
    jobs.push({ n, span, bed, ov });
  }
}
await Promise.all(Array.from({ length: Math.min(6, os.cpus().length) }, async (_, w) => {
  for (let j; (j = jobs.shift());) {
    const out = path.join(tmp, `${w}.echo`), D = Object.entries(j.ov).flatMap(([k, v]) => ["-D", `${k}=${v}`]);
    const err = await new Promise((r) => execFile(process.execPath, [path.join(ROOT, "web/cli.mjs"), path.join(ROOT, `designs/${j.n}.scad`), "-o", out, "-D", 'part="none"', ...D], (e, so, se) => r(e ? se || so || e.message : "")));
    const txt = err ? "" : fs.readFileSync(out, "utf8"), tall = txt.split("\n").filter((l) => /^ECHO: "(root|mid\d*|outer|flap|tip|wing)\b.*TOO TALL/.test(l)), other = txt.split("\n").filter((l) => /TOO [A-Z]+|DOES NOT FIT|TOUCHES|UNSTABLE|FAIL/.test(l)).length;
    if (err) fail(`${j.n} at ${j.span} mm, ${j.bed}: ${err.trim().split("\n").slice(-2).join(" ").slice(0, 220)}`); else if (tall.length) fail(`${j.n} at ${j.span} mm, ${j.bed}: ${tall[0].slice(0, 160)}`);
    else if (process.env.VERBOSE) console.log(`ok   ${j.n} at ${j.span} mm, ${j.bed}: ${other} other checks fail`);
  }
}));
fs.rmSync(tmp, { recursive: true });
console.log(bad ? `span check: ${bad} FAILED` : `span check: ok (${names.length} designs)`);
process.exit(bad ? 1 : 0);
