// Compare the JS engine's report echo with desktop OpenSCAD's, design by design (numbers to a relative 2e-4).
// usage: node test/engine_vs_native.mjs [--cached] [--jobs N] [design ...]
//   default: runs OpenSCAD ($OPENSCAD or openscad; -D part="report", the echo of make report-txt) on every design,
//            N at a time (default: the CPU count), into a temp dir - nothing in output/ is read or written
//   --cached: compares with output/<design>/stl/report.txt (make report-txt) instead, without running OpenSCAD
// exit 1 when a design differs, or either engine reports an error
import fs from "fs";
import os from "os";
import path from "path";
import { spawn } from "child_process";
import { loadDesign } from "../src/scad/engine.js";
const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname), "../..");
export function readFiles() {
  const files = {};
  for (const d of ["lib", "designs", "airfoils"])
    for (const f of fs.readdirSync(path.join(ROOT, d))) if (f.endsWith(".scad")) files[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");
  return files;
}
const NUM = /-?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?|nan|-?inf/g;
function same(a, b) {
  if (a === b) return true;
  const na = a.match(NUM) || [], nb = b.match(NUM) || [];
  if (a.replace(NUM, "#") !== b.replace(NUM, "#") || na.length !== nb.length) return false;
  for (let i = 0; i < na.length; i++) {
    const x = parseFloat(na[i]), y = parseFloat(nb[i]);
    if (na[i] === nb[i]) continue;
    if (!(Math.abs(x - y) <= 2e-4 * Math.max(Math.abs(x), Math.abs(y)) + 1e-9)) return false;
  }
  return true;
}
// desktop OpenSCAD's report echo of a design (lines without "ECHO: " and the quotes, as make report-txt writes them)
function native(d, dir) {
  const echo = path.join(dir, `${d}.echo`);
  return new Promise((resolve) => {
    const t0 = performance.now();
    const p = spawn(process.env.OPENSCAD || "openscad", ["-o", echo, "-D", 'part="report"', path.join(ROOT, "designs", `${d}.scad`)],
                    { stdio: ["ignore", "ignore", "pipe"] });
    let err = "";
    p.stderr.on("data", (b) => (err += b));
    p.on("error", (e) => resolve({ error: `cannot run OpenSCAD: ${e.message}`, lines: [] }));
    p.on("close", (rc) => {
      const txt = fs.existsSync(echo) ? fs.readFileSync(echo, "utf8") : "";
      const lines = txt.split("\n").filter((l) => l.length).map((l) => l.replace(/^ECHO: /, "").replace(/"/g, ""));
      const errs = [...err.split("\n"), ...txt.split("\n")].filter((l) => l.startsWith("ERROR"));
      resolve({ lines: lines.filter((l) => !l.startsWith("ERROR") && !l.startsWith("TRACE")), error: rc ? `OpenSCAD exit ${rc}` : errs[0],
                ms: performance.now() - t0 });
    });
  });
}
async function pool(items, n, f) {
  const out = new Array(items.length); let next = 0;
  await Promise.all(Array.from({ length: Math.min(n, items.length) }, async () => {
    while (next < items.length) { const i = next++; out[i] = await f(items[i]); }
  }));
  return out;
}
if (import.meta.url === `file://${process.argv[1]}`) {
  const args = process.argv.slice(2);
  const cached = args.includes("--cached");
  const ji = args.indexOf("--jobs");
  const jobs = ji >= 0 ? parseInt(args[ji + 1]) : os.cpus().length;
  const names = args.filter((a, i) => !a.startsWith("--") && !(ji >= 0 && i === ji + 1));
  const files = readFiles();
  const designs = names.length ? names : fs.readdirSync(path.join(ROOT, "designs")).filter((f) => f.endsWith(".scad") && !f.startsWith("_")).map((f) => f.replace(".scad", ""));
  let refs;
  if (cached) {
    refs = designs.map((d) => ({ lines: fs.readFileSync(path.join(ROOT, "output", d, "stl", "report.txt"), "utf8").split("\n").filter((l) => l.length) }));
  } else {
    const dir = fs.mkdtempSync(path.join(os.tmpdir(), "fw-engines-"));
    console.log(`OpenSCAD on ${designs.length} designs, ${jobs} at a time ...`);
    refs = await pool(designs, jobs, (d) => native(d, dir));
    fs.rmSync(dir, { recursive: true, force: true });
  }
  let bad = 0;
  for (const [k, d] of designs.entries()) {
    const t0 = performance.now();
    let prog, out;
    try { prog = loadDesign(files, `designs/${d}.scad`, { part: '"none"' }); } catch (e) { out = { echo: [], warnings: [], errors: [String(e.message || e)] }; }
    const t1 = performance.now();
    if (!out) try { out = prog.run(); } catch (e) { out = { echo: [], warnings: [], errors: [String(e.message || e)] }; }
    const t2 = performance.now();
    const mine = out.echo.map((l) => l.replace(/^ECHO: /, "").replace(/"/g, ""));
    const ref = refs[k].lines;
    let diff = 0;
    const errs = [refs[k].error && `native: ${refs[k].error}`, ...(out.errors || []).map((e) => `js: ${e}`)].filter(Boolean);
    for (const e of errs) console.log(`  ${d} ERROR ${e}`);
    if (errs.length) diff++;
    for (let i = 0; i < Math.max(mine.length, ref.length); i++) {
      if (!same(mine[i] ?? "", ref[i] ?? "")) {
        if (diff < 4) console.log(`  ${d} line ${i + 1}:\n    js:     ${(mine[i] ?? "<none>").slice(0, 400)}\n    native: ${(ref[i] ?? "<none>").slice(0, 400)}`);
        diff++;
      }
    }
    bad += diff ? 1 : 0;
    console.log(`${d}: ${mine.length} / ${ref.length} lines, ${diff} differ; JS compile ${(t1 - t0).toFixed(0)} ms, run ${(t2 - t1).toFixed(0)} ms` +
                (refs[k].ms ? `, OpenSCAD ${(refs[k].ms / 1000).toFixed(0)} s` : "") + `; ${out.warnings.length} warnings`);
    for (const w of out.warnings.filter((w) => !w.startsWith("begin is greater")).slice(0, 5)) console.log("   W " + w);
  }
  console.log(bad ? `engines: ${bad} of ${designs.length} designs differ` : `engines: all ${designs.length} designs agree`);
  process.exit(bad ? 1 : 0);
}
