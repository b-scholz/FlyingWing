#!/usr/bin/env node
// =====================================================================
//  STLs of a design's parts without desktop OpenSCAD: the JS engine (the browser designer's) evaluates the design,
//  OpenSCAD as WebAssembly (Manifold) renders each part - what the web app does, from the command line
// =====================================================================
//  usage: node web/stl.mjs designs/x.scad outdir [--parts root,elevon] [--one-side] [--jobs N]
//  Writes outdir/<part>.stl or <part>_left.stl / <part>_right.stl (--one-side: left only, the right one is its mirror image).
//  Prints one line per finished part ("part name ms"); exit 1 if one fails. Needs the packages of web/ (npm ci).
// =====================================================================
import fs from "fs";
import os from "os";
import path from "path";
import { fork } from "child_process";
import { fileURLToPath } from "url";
import { loadDesign } from "./src/scad/engine.js";
import { CsgBuilder, rounded } from "./src/scad/csg.js";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const args = process.argv.slice(2);
const opt = (n) => { const i = args.indexOf(n); return i < 0 ? undefined : args.splice(i, 2)[1]; };
const flag = (n) => { const i = args.indexOf(n); return i >= 0 && !!args.splice(i, 1); };
const only = opt("--parts")?.split(","), jobs = +(opt("--jobs") ?? Math.max(1, Math.min(6, Math.floor(os.cpus().length / 2)))), oneSide = flag("--one-side"), csg = opt("--csg"), rot = opt("--label-rot");
const [design, out] = args;
if (!design || !out) { console.error("usage: node web/stl.mjs designs/x.scad outdir [--parts a,b] [--one-side] [--jobs N] | --csg assembly out.csg [--label-rot 270]"); process.exit(2); }

const files = {};
for (const d of ["lib", "designs", "airfoils"])
  for (const f of fs.readdirSync(path.join(ROOT, d))) if (f.endsWith(".scad")) files[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");
const main = path.relative(ROOT, path.resolve(design)).split(path.sep).join("/");
if (!(main in files)) { console.error(`${design}: not a design of this repository`); process.exit(2); }

// --csg PART: the evaluated tree of a view (assembly, exploded) as an OpenSCAD file "out": desktop OpenSCAD draws it without
// evaluating the design itself, which takes it many minutes
if (csg) {
  const gb = new CsgBuilder();
  loadDesign(files, main, { part: JSON.stringify(csg), ...(rot ? { label_rot: rot } : {}) }).run({}, gb);
  const fd = fs.openSync(out, "w");
  let buf = [], n = 0;
  const flush = () => { fs.writeSync(fd, buf.join("").replace(/(\.\d{4})\d+/g, "$1"));   // (0.1 um is plenty for a picture)
    buf = []; n = 0; };
  gb.write((t) => { buf.push(t); n += t.length; if (n > 1 << 24) flush(); });
  flush(); fs.closeSync(fd);
  process.exit(0);
}

async function render({ part, side, file }) {
  const { createOpenSCAD } = await import("openscad-wasm");
  const gb = new CsgBuilder();
  let log = [];
  loadDesign(files, main, { part: JSON.stringify(part), side: JSON.stringify(side) }).run({}, gb);
  let stl = null;
  for (const text of [(t) => t, rounded]) {
    log = [];
    const o = (await createOpenSCAD({ print: (s) => log.push(s), printErr: (s) => log.push(s) })).getInstance();
    o.FS.writeFile("/in.scad", text(gb.text()));
    let rc; try { rc = o.callMain(["/in.scad", "--backend=Manifold", "--export-format=binstl", "-o", "/out.stl"]); } catch (e) { log.push(String(e)); }
    try { stl = rc ? null : o.FS.readFile("/out.stl"); } catch { stl = null; }
    if (stl) break;
  }
  if (!stl) throw new Error(log.slice(-3).join(" / ") || "OpenSCAD failed");
  fs.writeFileSync(file + ".tmp", stl); fs.renameSync(file + ".tmp", file);
}

if (process.send) {                      // a worker: one part per process (the memory of a large part goes back to the system)
  process.once("message", async (t) => {
    let error = null;
    try { await render(t); } catch (e) { error = String(e?.message || e); }
    process.send({ error }, () => process.exit(error ? 1 : 0));
  });
} else {
  const G = loadDesign(files, main, { part: '"none"' }).run().G;
  const todo = G.ALL_PARTS.filter(([p]) => !only || only.includes(p)).flatMap(([part, sided]) =>
    (sided ? (oneSide ? ["left"] : ["left", "right"]) : [""]).map((side) => ({ part, side: side || "left", name: side ? `${part}_${side}` : part })));
  const heavy = (n) => (/^body_/.test(n) ? 0 : /^(wing|root|mid|flap|outer|tip|flaperon|elevon)/.test(n) ? 1 : 2);
  todo.sort((a, b) => heavy(a.name) - heavy(b.name));
  fs.mkdirSync(out, { recursive: true });
  let bad = 0, next = 0, done = 0;
  await Promise.all(Array.from({ length: Math.min(jobs, todo.length) }, async () => {
    while (next < todo.length) {
      const t = todo[next++], t0 = Date.now();
      const error = await new Promise((resolve) => {
        const w = fork(fileURLToPath(import.meta.url), process.argv.slice(2), { execArgv: ["--max-old-space-size=4096"] });
        let e = "the renderer ended without a result";
        w.on("message", (m) => { e = m.error; });
        w.on("exit", () => resolve(e));
        w.send({ ...t, file: path.join(out, t.name + ".stl") });
      });
      done++; if (error) bad++;
      console.log(error ? `FAILED ${t.name}: ${error}` : `part ${t.name} ${((Date.now() - t0) / 1000).toFixed(0)} s (${done} of ${todo.length})`);
    }
  }));
  process.exit(bad ? 1 : 0);
}
