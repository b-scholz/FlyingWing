// =====================================================================
//  The designer's report downloads in headless Chrome: dist/flyingwing.html (file://, no server), wing1m with a
//  changed span; the Report tab's HTML and PDF buttons and the ZIP's report.html / report.pdf.
//  Checks: the HTML has the key figures, the changed parameter, the 3D view and every report line's text; the PDF
//  is well formed (xref offsets point at their objects, %%EOF), has pages, fonts, the view image and the report's
//  text. Writes them to /tmp/fw_report_e2e/ for a look.
//  usage: node test/report_e2e.mjs   (after node build.mjs; CHROME=/path/to/chrome)
// =====================================================================
import { spawn } from "child_process";
import fs from "fs";
import os from "os";
import path from "path";

const HERE = path.dirname(new URL(import.meta.url).pathname);
const DIST = path.resolve(HERE, "../dist/flyingwing.html");
const OUT = path.join(os.tmpdir(), "fw_report_e2e");
const CHROME = process.env.CHROME || ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome", "/usr/bin/google-chrome",
  "/usr/bin/chromium", "/usr/bin/chromium-browser"].find((p) => fs.existsSync(p));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let chrome;
const fail = (m) => { console.log("report e2e: FAIL " + m); chrome?.kill(); process.exit(1); };
if (!CHROME) { console.log("skipped: no Chrome (CHROME=/path/to/chrome)"); process.exit(0); }
if (!fs.existsSync(DIST)) fail("no dist/flyingwing.html (node build.mjs)");

const prof = fs.mkdtempSync(path.join(os.tmpdir(), "fw-rep-"));
chrome = spawn(CHROME, ["--headless=new", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--no-first-run",
  "--remote-debugging-port=9334", `--user-data-dir=${prof}`, "--allow-file-access-from-files", "about:blank"], { stdio: "ignore" });
let tabs;
for (let i = 0; i < 50; i++) { try { tabs = await (await fetch("http://127.0.0.1:9334/json")).json(); break; } catch { await sleep(200); } }
const ws = new WebSocket(tabs.find((t) => t.type === "page").webSocketDebuggerUrl);
await new Promise((r) => (ws.onopen = r));
let seq = 0; const pending = new Map();
ws.onmessage = (m) => { const d = JSON.parse(m.data); if (d.id && pending.has(d.id)) { pending.get(d.id)(d); pending.delete(d.id); } };
const cdp = (method, params = {}) => new Promise((r) => { const id = ++seq; pending.set(id, r); ws.send(JSON.stringify({ id, method, params })); });
const js = async (expr) => {
  const r = await cdp("Runtime.evaluate", { expression: expr, awaitPromise: true, returnByValue: true });
  if (r.result?.exceptionDetails) fail("page: " + JSON.stringify(r.result.exceptionDetails.exception?.description || r.result.exceptionDetails.text));
  return r.result?.result?.value;
};
const until = async (expr, what, s = 120) => {
  for (let i = 0; i < s * 2; i++) { if (await js(expr)) return; await sleep(500); }
  fail(`timeout: ${what}`);
};

await cdp("Page.navigate", { url: "file://" + DIST });
await sleep(1000);
await js(`localStorage.setItem("fw-designer", JSON.stringify({ base: "designs/wing1m.scad", name: "rep_test", title: "Report test",
  overrides: { span: "1050" }, blocks: "" })); true`);
await cdp("Page.reload");
await until(`["ok", "warn"].includes(document.querySelector("#status")?.className)`, "first evaluation", 180);
// capture the downloads: every blob handed to an <a download>, as base64 by file name
await js(`window.__dl = {}; HTMLAnchorElement.prototype.click = function () {
  const n = this.download; fetch(this.href).then((r) => r.arrayBuffer()).then((b) => { let s = ""; const u = new Uint8Array(b);
    for (let i = 0; i < u.length; i += 32768) s += String.fromCharCode(...u.subarray(i, i + 32768)); window.__dl[n] = btoa(s); }); }; true`);
await js(`document.querySelector("#dlReportHtml").click(); document.querySelector("#dlReportPdf").click(); document.querySelector("#dlReport").click(); true`);
await until(`Object.keys(window.__dl).length >= 3`, "downloads", 30);
const got = await js(`window.__dl`);
fs.mkdirSync(OUT, { recursive: true });
const buf = (n) => { if (!got[n]) fail("no download " + n + " (" + Object.keys(got) + ")"); return Buffer.from(got[n], "base64"); };
const html = buf("rep_test_report.html").toString("utf8"), pdf = buf("rep_test_report.pdf"), txt = buf("rep_test_report.txt").toString("utf8");
fs.writeFileSync(path.join(OUT, "report.html"), html); fs.writeFileSync(path.join(OUT, "report.pdf"), pdf);

// HTML: figures, the change, the view, the report's lines
for (const s of ["Key figures", "Design checks", "Parameters changed from designs/wing1m.scad", "<code>span</code>", "data:image/png;base64,", "Report test"])
  if (!html.includes(s)) fail("html lacks " + s);
const lines = txt.split("\n").filter((l) => l && !l.startsWith("PARTS [") && !/^=== .* ===$/.test(l));
const plain = html.replace(/<[^>]+>/g, "").replace(/&amp;/g, "&").replace(/&lt;/g, "<").replace(/&gt;/g, ">").replace(/&quot;/g, '"').replace(/\s+/g, " ");
const missing = lines.filter((l) => !plain.includes(l.replace(/\s+/g, " ").trim()));
if (missing.length) fail(`html lacks ${missing.length} report lines, e.g. ${missing[0]}`);
if (!txt.includes("span 1050 mm")) fail("report text does not show the changed span");

// PDF: structure (header, xref offsets, trailer), pages, fonts, image, text
const ps = pdf.toString("latin1");
if (!ps.startsWith("%PDF-1.4") || !ps.trimEnd().endsWith("%%EOF")) fail("pdf header / EOF");
const sx = +ps.match(/startxref\n(\d+)/)[1];
if (!ps.slice(sx).startsWith("xref")) fail("startxref offset");
const xr = ps.slice(sx).split("\n"), n = +xr[1].split(" ")[1];
for (let i = 1; i < n; i++) { const o = +xr[2 + i].slice(0, 10); if (!ps.slice(o).startsWith(`${i} 0 obj`)) fail(`xref entry ${i} -> ${o}`); }
const pages = +ps.match(/\/Count (\d+)/)[1];
if (pages < 2) fail("pdf pages " + pages);
if (!/\/Subtype \/Image \/Width \d+ \/Height \d+ .*\/DCTDecode/.test(ps)) fail("pdf has no view image");
for (const s of ["/Helvetica-Bold", "(Key figures)", "(Design checks)", "(span =)", "(Report)"]) if (!ps.includes(s)) fail("pdf lacks " + s);
if (!/\(span 1050 mm, wing area/.test(ps)) fail("pdf lacks the report text");

// the ZIP carries both too
await js(`window.__dl = {}; document.querySelector("#expZip").disabled = false; document.querySelector("#expZip").click(); true`);
await until(`Object.keys(window.__dl).length >= 1`, "zip", 30);
const zipb = Buffer.from((await js(`window.__dl`))["rep_test.zip"] || "", "base64").toString("latin1");
for (const s of ["rep_test/report.html", "rep_test/report.pdf", "rep_test/report.txt"]) if (!zipb.includes(s)) fail("zip lacks " + s);

console.log(`report e2e: ok (html ${(html.length / 1024).toFixed(0)} kB, pdf ${pages} pages ${(pdf.length / 1024).toFixed(0)} kB, ${lines.length} report lines; ${OUT})`);
chrome.kill();
process.exit(0);
