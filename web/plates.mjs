#!/usr/bin/env node
// =====================================================================
//  A Bambu Studio project of a design's STLs: every part on a print plate with its settings (src/bambu.js), as the web app exports it
// =====================================================================
//  usage: node web/plates.mjs designs/x.scad stldir outdir [--printer "P1S"]
//  Writes outdir/<design>_bambu.3mf (more than 36 plates: _bambu_1.3mf, ...). A <part>_right.stl that is missing is made from the left one
//  (its mirror image); any other missing part, or one that does not fit the printer, is an error.
// =====================================================================
import fs from "fs";
import path from "path";
import { fileURLToPath } from "url";
import { loadDesign } from "./src/scad/engine.js";
import { bambuProjects, BAMBU_BEDS, BAMBU_VALUES } from "./src/bambu.js";
import { printerFor } from "./src/printers.js";
import { zipSmall } from "./src/zip.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const args = process.argv.slice(2), i = args.indexOf("--printer"), want = i < 0 ? "" : args.splice(i, 2)[1];
const [design, stl, out] = args, BAMBU_PRINTERS = Object.keys(BAMBU_BEDS);
if (args.length !== 3 || args.some((a) => a.startsWith("--")) || (want && !BAMBU_PRINTERS.includes(want))) { console.error(`usage: node web/plates.mjs designs/x.scad stldir outdir [--printer "${BAMBU_PRINTERS.join('" | "')}"]`); process.exit(2); }
const files = {};
for (const d of ["lib", "designs", "airfoils"])
  for (const f of fs.readdirSync(path.join(ROOT, d))) if (f.endsWith(".scad")) files[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");
const main = path.relative(ROOT, path.resolve(design)).split(path.sep).join("/"), name = path.basename(design, ".scad");
const G = loadDesign(files, main, { part: '"none"' }).run().G, parts = [], missing = [];
for (const [p, sided] of G.ALL_PARTS) for (const side of sided ? ["_left", "_right"] : [""]) {
  const f = path.join(stl, `${p}${side}.stl`), l = path.join(stl, `${p}_left.stl`), mirror = side === "_right" && !fs.existsSync(f);
  if (fs.existsSync(mirror ? l : f)) parts.push({ name: p + side, stl: fs.readFileSync(mirror ? l : f), mirror }); else missing.push(p + side);
}
if (missing.length) { console.error(`no STL of ${missing.join(", ")} in ${stl}: make stl first`); process.exit(1); }
const printer = want || printerFor(G.bed, BAMBU_BEDS), r = bambuProjects({ name, parts, v: Object.fromEntries(BAMBU_VALUES.map((n) => [n, G[n]])), printer });
for (const p of r.projects) {
  const file = path.join(out, p.name);
  fs.writeFileSync(file, new Uint8Array(await (await zipSmall(p.files)).arrayBuffer()));
  console.log(`${file}  ${(fs.statSync(file).size / 1e6).toFixed(1)} MB`);
}
console.log(`${printer}: ${r.plates.length} plates: ${r.plates.map((p) => p.name).join(", ")}`);
for (const n of r.notes) console.log("! " + n);
process.exit(r.notes.length ? 1 : 0);
