// Compare the JS engine's report echo with the native OpenSCAD report (output/<design>/stl/report.txt).
// usage: node test/engine_vs_native.mjs [design ...]   (numbers compared to a relative 2e-4)
import fs from "fs";
import path from "path";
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
if (import.meta.url === `file://${process.argv[1]}`) {
  const files = readFiles();
  const designs = process.argv.slice(2).length ? process.argv.slice(2) : fs.readdirSync(path.join(ROOT, "designs")).filter((f) => !f.startsWith("_")).map((f) => f.replace(".scad", ""));
  let bad = 0;
  for (const d of designs) {
    const t0 = performance.now();
    const prog = loadDesign(files, `designs/${d}.scad`, { part: '"none"' });
    const t1 = performance.now();
    const out = prog.run();
    const t2 = performance.now();
    const mine = out.echo.map((l) => l.replace(/^ECHO: /, "").replace(/"/g, ""));
    const ref = fs.readFileSync(path.join(ROOT, "output", d, "stl", "report.txt"), "utf8").split("\n").filter((l) => l.length);
    let diff = 0;
    for (let i = 0; i < Math.max(mine.length, ref.length); i++) {
      if (!same(mine[i] ?? "", ref[i] ?? "")) {
        if (diff < 4) console.log(`  ${d} line ${i + 1}:\n    js:     ${(mine[i] ?? "<none>").slice(0, 400)}\n    native: ${(ref[i] ?? "<none>").slice(0, 400)}`);
        diff++;
      }
    }
    bad += diff ? 1 : 0;
    console.log(`${d}: ${mine.length} / ${ref.length} lines, ${diff} differ; compile ${(t1 - t0).toFixed(0)} ms, run ${(t2 - t1).toFixed(0)} ms; ${out.warnings.length} warnings`);
    for (const w of out.warnings.filter((w) => !w.startsWith("begin is greater")).slice(0, 5)) console.log("   W " + w);
  }
  process.exit(bad ? 1 : 0);
}
