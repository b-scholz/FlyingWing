// =====================================================================
//  The browser's design report against make_report.py's: same data (tools/report_data.scad run by the JS engine),
//  sections 1-6 and the appendix must have the same text and tables. Writes both and the HTML / PDF to /tmp/fw_report_parity/.
//  usage: node test/report_parity.mjs [design ...]   (needs web/node_modules and Python with numpy + matplotlib, $PYTHON)
// =====================================================================
import * as esbuild from "esbuild";
import { spawn, spawnSync } from "child_process";
import fs from "fs";
import os from "os";
import path from "path";
import { loadDesign } from "../src/scad/engine.js";

const HERE = path.dirname(new URL(import.meta.url).pathname), ROOT = path.resolve(HERE, "../.."), OUT = path.join(os.tmpdir(), "fw_report_parity");
const PY = process.env.PYTHON || (fs.existsSync(path.join(ROOT, ".venv/bin/python")) ? path.join(ROOT, ".venv/bin/python") : "python3");
fs.mkdirSync(OUT, { recursive: true });
const BUNDLE = path.join(OUT, `report_${process.pid}.mjs`);
await esbuild.build({ stdin: { contents: 'export * from "./src/report_data.js"; export * from "./src/report_charts.js"; export * from "./src/report_doc.js"; export * from "./src/flight.js"; export { designChain } from "./src/model.js";', resolveDir: path.join(HERE, "..") },
  bundle: true, format: "esm", outfile: BUNDLE, loader: { ".css": "text" }, logLevel: "warning" });
const R = await import(BUNDLE);
fs.rmSync(BUNDLE);

const files = {};
for (const d of ["lib", "designs", "airfoils"]) for (const f of fs.readdirSync(path.join(ROOT, d))) if (f.endsWith(".scad")) files[`${d}/${f}`] = fs.readFileSync(path.join(ROOT, d, f), "utf8");
const snippet = fs.readFileSync(path.join(ROOT, "tools/report_data.scad"), "utf8");
const all = spawnSync("git", ["ls-files", "designs"], { cwd: ROOT }).stdout.toString().trim().split("\n").map((f) => path.basename(f, ".scad"));
const designs = process.argv.length > 2 ? process.argv.slice(2) : all;
if (designs.length > 1) {                                   // one process per design, a few at a time
  const todo = [...designs]; let failed = 0;
  await Promise.all(Array.from({ length: Math.min(4, Math.max(1, os.cpus().length >> 1)) }, async () => {
    while (todo.length) {
      const c = spawn(process.execPath, [process.argv[1], todo.shift()], { stdio: ["ignore", "pipe", "inherit"], env: { ...process.env, PARITY_CHILD: "1" } }); let t = "";
      c.stdout.on("data", (d) => (t += d));
      if (await new Promise((r) => c.on("close", r))) failed++;
      process.stdout.write(t);
    }
  }));
  console.log(failed ? `report parity: FAIL (${failed} designs)` : "report parity: ok");
  process.exit(failed ? 1 : 0);
}
let bad = 0;
for (const name of designs) {
  const p = `designs/${name}.scad`;
  const r = loadDesign({ ...files, [p]: files[p] + "\n" + snippet + "\nRD_TXT = str(RD);\n" }, p, { part: '"none"' }).run();
  const D = R.reportData(r.G.RD_TXT, name);
  const clean = r.echo.map((l) => l.replace(/^ECHO: /, "").replace(/^"|"$/g, ""));
  const bases = R.designChain(files, p).filter((q) => q !== p).reverse().map((q) => [q, files[q]]);
  const P = R.performance(D), est = R.estimates(D, P, { texts: R.designChain(files, p).map((q) => files[q]), base: { D, P } });
  const missing = [];
  const md = R.reportMarkdown(D, { est, missing, stamp: "Generated", design: p, text: files[p], bases, fails: [], warns: [], lines: clean, parts: r.G.ALL_PARTS.map((q) => q[0]) });
  const dir = path.join(OUT, name); fs.rmSync(dir, { recursive: true, force: true }); fs.mkdirSync(dir, { recursive: true });
  fs.writeFileSync(path.join(dir, "data.json"), JSON.stringify({ design: p, name, sc: D.sc, polar_cols: R.POLAR_COLS, polar: D.polar, items: D.items }));
  const q = spawnSync(PY, ["tools/make_report.py", p, "--out", dir, "--stl", dir], { cwd: ROOT });
  if (q.status !== 0) { console.log(q.stderr.toString()); process.exit(1); }
  const py = fs.readFileSync(path.join(dir, "README.md"), "utf8");
  fs.writeFileSync(path.join(dir, "web.md"), md);
  const figs = R.reportCharts(D, P, clean, est), o = { title: `${name}: design report`, name };
  fs.writeFileSync(path.join(dir, "web.html"), R.reportHtml(md, figs, o)); fs.writeFileSync(path.join(dir, "web.pdf"), R.reportPdf(md, figs, o)); fs.writeFileSync(path.join(dir, "web.txt"), R.reportText(md));
  // sections 1-6 and the appendix, without images and the lines that name files of the report folder
  const pick = (s) => ["1 Overview", "2 Configuration", "3 Weights and balance", "4 Performance", "5 Spanwise loading", "6 Stability", "Appendix: all parameters"].flatMap((h) => {
    const t = s.split(`\n## ${h}\n`)[1]; if (t === undefined) return [`${h}: missing`];
    return [h, ...t.split(/\n## /)[0].split("\n").filter((l) => l.trim() && !/^!\[|^\*\([^)]*: not generated\)\*$|performance\.csv/.test(l)).map((l) => l.replace("; VLM values from `vlm.txt`.", ".").replace(/; the trimmed VLM value includes the elevon[^.]*\.\*$/, ".*"))];
  });
  const a = pick(py), b = pick(md), n = Math.max(a.length, b.length); let d = 0;
  for (let i = 0; i < n; i++) if (a[i] !== b[i] && d++ < 3) console.log(`${name} line ${i}:\n  make: ${(a[i] ?? "-").slice(0, 300)}\n  web:  ${(b[i] ?? "-").slice(0, 300)}`);
  console.log(`${name}: ${d ? `${d} DIFFERENT lines` : "same text"} (${n} lines)`);
  // (a free-flying design: every phrase of src/report_free.js still finds its text in the report)
  if (missing.length) console.log(`${name}: phrases of report_free.js without their text:\n  ${missing.join("\n  ")}`);
  if (d || missing.length) bad++;
}
process.exit(bad ? 1 : 0);
