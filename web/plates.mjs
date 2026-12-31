#!/usr/bin/env node
// =====================================================================
//  Slicer projects of a design's STLs, as the web app exports them: every part on a print plate with its settings, for Bambu Studio
//  (src/bambu.js) or, for a Prusa printer, PrusaSlicer (src/prusa.js)
// =====================================================================
//  usage: node web/plates.mjs designs/x.scad stldir outdir [--printer "P1S"]
//  Writes outdir/<design>_bambu.3mf (more than 36 plates: _bambu_1.3mf, ...); for a Prusa printer (--printer "MK4S") one project per
//  material: <design>_lwpla_1.3mf, ..., _pla.3mf, _tpu.3mf, _petg.3mf; --beds 1: every bed in a file of its own. A <part>_right.stl that is missing is made from the left one
//  (its mirror image); any other missing part, or one that does not fit the printer, is an error.
// =====================================================================
import fs from "fs";
import path from "path";
import { fileURLToPath } from "url";
import { loadDesign } from "./src/scad/engine.js";
import { bambuProjects, BAMBU_BEDS, BAMBU_VALUES } from "./src/bambu.js";
import { prusaProjects, PRUSA_BEDS, MAX_BEDS } from "./src/prusa.js";
import { printerFor } from "./src/printers.js";
import { zipSmall } from "./src/zip.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const args = process.argv.slice(2), opt = (n) => { const i = args.indexOf(n); return i < 0 ? "" : args.splice(i, 2)[1]; };
const want = opt("--printer"), beds = +(opt("--beds") || MAX_BEDS), [design, stl, out] = args, PRINTERS = [...Object.keys(BAMBU_BEDS), ...Object.keys(PRUSA_BEDS)];
if (args.length !== 3 || args.some((a) => a.startsWith("--")) || (want && !PRINTERS.includes(want)) || !(beds >= 1 && beds <= MAX_BEDS)) {
  console.error(`usage: node web/plates.mjs designs/x.scad stldir outdir [--printer NAME] [--beds 1..${MAX_BEDS}]\nNAME: ${PRINTERS.join(" | ")}`); process.exit(2); }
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
const printer = want || printerFor(G.bed, BAMBU_BEDS), r = (PRUSA_BEDS[printer] ? prusaProjects : bambuProjects)({ name, parts, beds, v: Object.fromEntries(BAMBU_VALUES.map((n) => [n, G[n]])), printer });
for (const p of r.projects) {
  const file = path.join(out, p.name);
  fs.writeFileSync(file, new Uint8Array(await (await zipSmall(p.files)).arrayBuffer()));
  console.log(`${file}  ${(fs.statSync(file).size / 1e6).toFixed(1)} MB`);
}
console.log(`${printer}: ${r.plates.length} plates: ${r.plates.map((p) => p.name).join(", ")}`);
for (const n of r.notes) console.log("! " + n);
process.exit(r.notes.length ? 1 : 0);
