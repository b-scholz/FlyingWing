#!/usr/bin/env node
// =====================================================================
//  OpenSCAD echo runner on the JS engine (the browser designer's engine, from the command line)
// =====================================================================
//  node web/cli.mjs design.scad -o out.echo [-D name=value ...]
//  Writes the ECHO lines (and WARNING / ERROR lines) like `openscad -o out.echo`, ~20x faster than
//  desktop OpenSCAD for this library (verified against it: make web-test). No geometry: modules run for
//  their echo / assert only. Includes resolve like OpenSCAD: relative to the including file, absolute
//  paths as they are. Needs Node.js only (no npm packages).
// =====================================================================
import fs from "fs";
import path from "path";
import { loadDesign } from "./src/scad/engine.js";

const args = process.argv.slice(2);
let input = null, out = null;
const defs = {};
for (let i = 0; i < args.length; i++) {
  if (args[i] === "-o") out = args[++i];
  else if (args[i] === "-D") { const d = args[++i]; const k = d.indexOf("="); defs[d.slice(0, k).trim()] = d.slice(k + 1); }
  else input = args[i];
}
if (!input) { console.error("usage: node web/cli.mjs design.scad -o out.echo [-D name=value ...]"); process.exit(2); }

// the engine works on normalised paths without a leading "/": map them back to the disk
// (Windows: C:/dir/file, as it is on the disk)
const abs = path.resolve(input);
const WIN = path.sep === "\\", key = (p) => (WIN ? p.replace(/\\/g, "/") : p).replace(/^\/+/, "");
const files = new Proxy({}, {
  get(t, p) {
    if (typeof p !== "string") return undefined;
    if (!(p in t)) { const f = WIN ? p : "/" + p; t[p] = fs.existsSync(f) && fs.statSync(f).isFile() ? fs.readFileSync(f, "utf8") : undefined; }
    return t[p];
  },
});
const lines = [];
let rc = 0;
try {
  const r = loadDesign(files, key(abs), defs).run();
  lines.push(...r.echo);
  for (const w of r.warnings) if (!w.startsWith("begin is greater")) lines.push(`WARNING: ${w}`);
} catch (e) {
  lines.push(`ERROR: ${e.message}`);
  rc = 1;
}
const text = lines.join("\n") + "\n";
if (out) fs.writeFileSync(out, text); else process.stdout.write(text);
process.exit(rc);
