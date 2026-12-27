// =====================================================================
//  Build: the print-test page (dist/printtest.html), one self-contained file
// =====================================================================
//  Instructions: docs/print-test.md, the single source ("<!-- page: ... -->" comments there place the download buttons
//  and the calculator). Test pieces: printtest/printtest.scad rendered here by OpenSCAD WebAssembly, so the page needs
//  Node only and always matches the sources. usage: node printtest.mjs
// =====================================================================
import * as esbuild from "esbuild";
import fs from "fs";
import path from "path";
import { fileURLToPath } from "url";
import { marked } from "marked";
import { createOpenSCAD } from "openscad-wasm";

const HERE = path.dirname(fileURLToPath(import.meta.url)), ROOT = path.resolve(HERE, "..");
const read = (f) => fs.readFileSync(path.join(ROOT, f), "utf8");
const REPO = "https://github.com/b-scholz/FlyingWing/blob/main/";
const t0 = Date.now();

async function openscad(args, out) {
  const log = [], o = (await createOpenSCAD({ print: (s) => log.push(s), printErr: (s) => log.push(s) })).getInstance();
  for (const d of ["lib", "printtest"]) o.FS.mkdir("/" + d);
  for (const f of ["lib/util.scad", "lib/printtest.scad", "printtest/printtest.scad"]) o.FS.writeFile("/" + f, read(f));
  const rc = o.callMain(["/printtest/printtest.scad", ...args, "-o", out]);
  let data = null;
  try { data = o.FS.readFile(out); } catch { /* none */ }
  if (rc || !data) throw new Error(`OpenSCAD (${args.join(" ")}): rc ${rc}\n${log.slice(-12).join("\n")}`);
  return data;
}
// ---- parameters and parts
const NAMES = ["temps", "band_h", "coupon_h", "lws", "clearances", "slits", "angles", "lw", "slit", "bridge", "clearance", "rods", "section_rods", "parts",
  "beam_d", "beam_l", "beam_glue", "beam_arm", "bar_t"];
const echo = new TextDecoder().decode(await openscad(["-D", 'part="none"'], "/p.echo"));
const vals = JSON.parse(/PTJSON (\[.*\])"/.exec(echo)[1]);
if (vals.length !== NAMES.length) throw new Error("printtest.scad's PTJSON has changed: update NAMES here and in tools/print_test.py");
const P = Object.fromEntries(NAMES.map((n, i) => [n, vals[i]]));
const jobs = P.parts.filter((p) => p !== "test_coupon").map((p) => [p, p, []]);
for (const w of P.lws) jobs.push([`test_coupon_lw${w.toFixed(2).replace(".", "")}`, "test_coupon", ["-D", `pt_line_width=${w}`, "-D", `pt_bridge=${2 * w}`]]);
const FILES = {}, SIZE = {};
for (const [name, part, extra] of jobs) {
  const stl = await openscad(["-D", `part="${part}"`, ...extra, "--backend=Manifold", "--export-format=binstl"], "/o.stl");
  const n = new DataView(stl.buffer, stl.byteOffset).getUint32(80, true);
  if (n < 12 || stl.length !== 84 + 50 * n) throw new Error(`${name}: not a binary STL (${n} triangles)`);
  FILES[name] = Buffer.from(stl).toString("base64"); SIZE[name] = stl.length;
}
// ---- measurement sheets (the rows of tools/print_test.py plan)
const F = ["id", "piece", "temp_C", "flow", "line_width", "layer_h", "mass_g", "skin_mm", "rib_fused", "crush_g", "crack", "surface", "fit", "slicer_kept", "overhang_ok", "notes"];
const row = (o) => F.map((k) => o[k] ?? "").join(",");
const base = { line_width: P.lw, layer_h: 0.2 };
const measurements = [F.join(","),
  ...P.temps.map((T) => row({ ...base, id: `T${T}`, piece: "test_tower band", temp_C: T, flow: 0.5 })),
  ...P.lws.map((w) => { const g = w.toFixed(2).replace(".", ""); return row({ ...base, id: `C${g}`, piece: `test_coupon_lw${g}`, line_width: w }); }),
  ...P.rods.flatMap((d) => P.clearances.map((c) => row({ ...base, id: `F${d}_${c}`, piece: `test_fit_d${d} (clearance ${c})` }))),
  ...P.slits.map((s) => row({ ...base, id: `S${s}`, piece: `test_slits (slit ${s} mm)` })),
  ...P.angles.map((g) => row({ ...base, id: `O${g}`, piece: `test_overhang (band ${g} deg)` }))].join("\r\n") + "\r\n";

// ---- the page's body from the markdown
const button = (n) => `<button type="button" data-file="${n}">${n}.stl<small>${Math.max(1, Math.round(SIZE[n] / 1024))} kB</small></button>`;
const order = Object.keys(FILES).sort((a, b) => a.localeCompare(b, "en", { numeric: true }));
const CALC = `<h4 id="calculator">Calculator</h4>
<p>Enter one row per tube; empty cells are skipped. The readings stay in this browser.</p>
<div class="scroll"><table id="beam"><thead><tr><th>Free length (mm)<th>Line width (mm)<th>Cross&shy;bar (g)<th>Weight F (g)<th>A: drop left (mm)<th>A: drop right (mm)<th>B: drop left (mm)<th>B: drop right (mm)<th>Broke at (g)<th>Broken at the<th></tr></thead><tbody></tbody></table></div>
<div class="dl"><button type="button" id="addRow">Add tube</button><button type="button" id="clearRows">Clear readings</button></div>
<div class="scroll"><table><thead><tr><th>Constant<th>Your print<th>Book value</tr></thead><tbody id="constants" aria-live="polite"></tbody></table></div>
<ul id="notes"></ul>
<div class="dl"><button type="button" class="primary" id="dlMat">Download material.json</button><button type="button" id="dlBeam">Download beam.csv</button></div>`;
let used = new Set();
const md = read("docs/print-test.md").replace(/<!-- page: (.*?) -->/g, (_, what) => {
  if (what === "calculator") return CALC;
  if (what === "download all") return `<div class="dl"><button type="button" class="primary" data-zip="test_ rig_" data-name="flyingwing-print-test.zip">Download everything (.zip)</button>` +
    `<button type="button" data-csv="measurements.csv">measurements.csv</button></div>`;
  const pre = what.replace(/^download /, "").split(" "), names = order.filter((n) => pre.some((p) => n.startsWith(p)));
  if (!names.length) throw new Error(`docs/print-test.md: no part for "${what}"`);
  names.forEach((n) => used.add(n));
  return `<div class="dl">${names.map(button).join("")}</div>`;
});
const missing = order.filter((n) => !used.has(n));
if (missing.length) throw new Error(`docs/print-test.md offers no download for ${missing.join(", ")}`);
const toc = [], ids = new Set();
const slug = (t) => t.toLowerCase().replace(/<[^>]+>|&[a-z#0-9]+;/g, "").replace(/[^\w\s-]/g, "").trim().replace(/\s/g, "-");
let body = marked.parse(md).replace(/<h([23])>(.*?)<\/h\1>/g, (_, l, t) => {
  let id = slug(t); while (ids.has(id)) id += "-1"; ids.add(id);
  toc.push(`<a class="h${l}" href="#${id}">${t}</a>`);
  return `<h${l} id="${id}">${t}</h${l}>`;
});
const MIME = { ".png": "image/png", ".jpg": "image/jpeg", ".svg": "image/svg+xml" };
body = body.replace(/<img src="([^"]+)"/g, (_, src) => `<img loading="lazy" src="data:${MIME[path.extname(src)]};base64,${fs.readFileSync(path.join(ROOT, "docs", src)).toString("base64")}"`)
  .replace(/href="(?!https?:|#)([^"]+)"/g, (_, h) => `href="${REPO}${path.posix.normalize("docs/" + h)}"`)
  .replace(/<table>/g, '<div class="scroll"><table>').replace(/<\/table>(?!<\/div>)/g, "</table></div>");

const GEO = { d: P.beam_d, e: P.bar_t / 2, arm: P.beam_arm, beam_l: P.beam_l, lw: P.lw };
const js = (await esbuild.build({
  entryPoints: [path.join(HERE, "src/printtest_app.js")], bundle: true, format: "iife", target: "es2022", minify: true, write: false, legalComments: "none",
  plugins: [{ name: "virtual", setup(b) {
    b.onResolve({ filter: /^virtual:printtest$/ }, () => ({ path: "p", namespace: "v" }));
    b.onLoad({ filter: /.*/, namespace: "v" }, () => ({ loader: "js", contents: `export const FILES=${JSON.stringify(FILES)};export const GEO=${JSON.stringify(GEO)};export const CSVS=${JSON.stringify({ "measurements.csv": measurements })};` }));
  } }],
})).outputFiles[0].text.replace(/<\/script/gi, "<\\/script");
const html = `<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>FlyingWing print test</title><style>${read("web/src/printtest.css")}</style></head>
<body><header><b>FlyingWing</b> print test<a href="https://b-scholz.github.io/FlyingWing/">Open the designer</a></header>
<div class="wrap"><nav aria-label="Contents">${toc.join("")}</nav><main>${body}</main></div>
<script>${js}</script></body></html>
`;
fs.mkdirSync(path.join(HERE, "dist"), { recursive: true });
fs.writeFileSync(path.join(HERE, "dist/printtest.html"), html);
console.log(`-> web/dist/printtest.html  ${(html.length / 1e6).toFixed(1)} MB, ${order.length} STLs in ${((Date.now() - t0) / 1000).toFixed(1)} s`);
