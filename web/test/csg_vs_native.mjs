// Every part of every design: JS engine -> CSG -> native OpenSCAD (Manifold) -> STL, compared with the
// STL that `make` built from the design file (output/<design>/stl/). Volume to 1e-4 relative and the
// bounding box to 0.01 mm must match; the surface area is reported only (Manifold leaves sliver faces
// whose area depends on the union order: native OpenSCAD rendering its own CSG export scatters as much).   usage: node test/csg_vs_native.mjs [design ...]
import fs from "fs";
import path from "path";
import { execFileSync } from "child_process";
import { loadDesign } from "../src/scad/engine.js";
import { CsgBuilder } from "../src/scad/csg.js";
import { readFiles } from "./engine_vs_native.mjs";
import { metrics } from "./stl_metrics.mjs";
const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname), "../..");
const TMP = fs.mkdtempSync("/tmp/csgtest-");
const files = readFiles();
const designs = process.argv.slice(2).length ? process.argv.slice(2) : fs.readdirSync(path.join(ROOT, "designs")).filter((f) => !f.startsWith("_")).map((f) => f.replace(".scad", ""));
let bad = 0, n = 0;
for (const d of designs) {
  const G = loadDesign(files, `designs/${d}.scad`, { part: '"none"' }).run().G;
  for (const [p, sided] of G.ALL_PARTS) for (const side of sided ? ["left", "right"] : ["left"]) {
    const stl = path.join(ROOT, "output", d, "stl", sided ? `${p}_${side}.stl` : `${p}.stl`);
    if (!fs.existsSync(stl)) { console.log(`${d} ${p} ${side}: no reference STL`); continue; }
    const t0 = performance.now();
    const gb = new CsgBuilder();
    loadDesign(files, `designs/${d}.scad`, { part: JSON.stringify(p), side: JSON.stringify(side) }).run({}, gb);
    const f = path.join(TMP, `${d}_${p}_${side}.scad`);
    fs.writeFileSync(f, gb.text());
    const t1 = performance.now();
    execFileSync("openscad", ["--backend=Manifold", "-q", "-o", f.replace(".scad", ".stl"), f]);
    const t2 = performance.now();
    const a = metrics(f.replace(".scad", ".stl")), b = metrics(stl);
    const rel = (x, y) => Math.abs(x - y) / Math.max(1e-9, Math.abs(y));
    const ok = rel(a.vol, b.vol) < 1e-4 && [...a.lo, ...a.hi].every((x, i) => Math.abs(x - [...b.lo, ...b.hi][i]) < 0.01);
    n++; if (!ok) bad++;
    console.log(`${ok ? "ok  " : "DIFF"} ${d} ${p} ${side}: js ${(t1 - t0).toFixed(0)} ms, render ${(t2 - t1).toFixed(0)} ms; vol ${a.vol} / ${b.vol}, area ${a.area} / ${b.area}, tris ${a.n} / ${b.n}${ok ? "" : `, bbox ${JSON.stringify([a.lo, a.hi])} / ${JSON.stringify([b.lo, b.hi])}`}`);
  }
}
console.log(`${n - bad} / ${n} parts match`);
process.exit(bad ? 1 : 0);
