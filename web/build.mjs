// =====================================================================
//  Build: one self-contained HTML file (dist/flyingwing.html)
// =====================================================================
//  Inlines into a single page: the app (three.js viewer, UI), the engine worker (JS OpenSCAD engine),
//  the STL worker (OpenSCAD 2025.07 WebAssembly with its binary embedded), and the repository's
//  lib/, designs/ and airfoils/ sources. Workers start from Blob URLs, so the page works from file://
//  - double-click it, no server, nothing to install.
//  usage: node build.mjs [--dev]   (--dev: no minification)
// =====================================================================
import * as esbuild from "esbuild";
import fs from "fs";
import path from "path";
import { fileURLToPath } from "url";
import { execSync } from "child_process";
import { BAMBU_BEDS } from "./src/bambu.js";
import { PRUSA_BEDS } from "./src/prusa.js";
import { PLATE_VALUES } from "./src/plates.js";

const HERE = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(HERE, "..");
const dev = process.argv.includes("--dev");
const minify = !dev;

function repoFiles() {
  const files = {};
  for (const d of ["lib", "designs", "airfoils"])
    for (const f of fs.readdirSync(path.join(ROOT, d)).sort())
      if (f.endsWith(".scad") && !f.startsWith("_")) files[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");
  return files;
}
async function bundle(entry, extra = {}) {
  const r = await esbuild.build({
    entryPoints: [path.join(HERE, entry)], bundle: true, format: "iife", platform: "browser", target: "es2022",
    minify, write: false, loader: { ".css": "text", ".scad": "text" }, logLevel: "warning", legalComments: "none",
    // openscad-wasm carries a Node code path (fs, path, module) never taken in the browser
    external: ["fs", "path", "module", "url", "crypto", "worker_threads"],
    ...extra,
  });
  return r.outputFiles[0].text;
}

const t0 = Date.now();
let rev = "unversioned";
try { rev = execSync("git rev-parse --short HEAD", { cwd: ROOT, stdio: ["ignore", "pipe", "ignore"] }).toString().trim() + (execSync("git status --porcelain lib designs airfoils", { cwd: ROOT }).toString().trim() ? "+changes" : ""); } catch { /* not a repo */ }
const wasmPkg = JSON.parse(fs.readFileSync(path.join(HERE, "node_modules/openscad-wasm/package.json"), "utf8"));
const BUILD_INFO = `built ${new Date().toISOString().slice(0, 16).replace("T", " ")} from ${rev}; OpenSCAD 2025.07.18 WebAssembly (openscad-wasm ${wasmPkg.version}), three.js`;

const ENGINE_SRC = await bundle("src/worker_engine.js");
const STL_SRC = await bundle("src/worker_stl.js");
const PLATES_SRC = await bundle("src/worker_plates.js");
const SLICERS = { bambu: BAMBU_BEDS, prusa: PRUSA_BEDS, values: PLATE_VALUES };          // (the page itself needs no more of the printer profiles)
const FILES = repoFiles();
// the scripts that install and start the local server, offered by the page when no server answers
const SETUP = Object.fromEntries(["flyingwing_server.sh", "flyingwing_server.bat"].map((f) => {
  const t = fs.readFileSync(path.join(ROOT, "setup", f), "utf8").replace(/\r\n/g, "\n"); return [f, f.endsWith(".bat") ? t.replace(/\n/g, "\r\n") : t]; }));
const virtual = {
  name: "virtual-bundle",
  setup(b) {
    b.onResolve({ filter: /^virtual:bundle$/ }, () => ({ path: "bundle", namespace: "virtual" }));
    b.onLoad({ filter: /.*/, namespace: "virtual" }, () => ({
      contents: `export const ENGINE_SRC = ${JSON.stringify(ENGINE_SRC)};\nexport const STL_SRC = ${JSON.stringify(STL_SRC)};\nexport const PLATES_SRC = ${JSON.stringify(PLATES_SRC)};\nexport const SLICERS = ${JSON.stringify(SLICERS)};\n` +
                `export const FILES = ${JSON.stringify(FILES)};\nexport const BUILD_INFO = ${JSON.stringify(BUILD_INFO)};\n` +
                `export const SETUP = ${JSON.stringify(SETUP)};\n`,
      loader: "js",
    }));
  },
};
const APP = await bundle("src/app.js", { plugins: [virtual] });
const css = fs.readFileSync(path.join(HERE, "src/style.css"), "utf8");
let html = fs.readFileSync(path.join(HERE, "src/index.html"), "utf8");
// inline: a literal "</script" inside the code would end the script element
const safe = (s) => s.replace(/<\/script/gi, "<\\/script").replace(/<!--/g, "<\\!--");
html = html.replace("/*__CSS__*/", () => css).replace("/*__APP__*/", () => safe(APP));
fs.mkdirSync(path.join(HERE, "dist"), { recursive: true });
const out = path.join(HERE, "dist/flyingwing.html");
fs.writeFileSync(out, html);
console.log(`-> ${path.relative(ROOT, out)}  ${(html.length / 1e6).toFixed(1)} MB (engine ${(ENGINE_SRC.length / 1e3).toFixed(0)} kB, OpenSCAD WASM worker ${(STL_SRC.length / 1e6).toFixed(1)} MB, ` +
            `${Object.keys(FILES).length} .scad files ${(JSON.stringify(FILES).length / 1e3).toFixed(0)} kB) in ${((Date.now() - t0) / 1000).toFixed(1)} s`);
