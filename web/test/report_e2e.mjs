// =====================================================================
//  The designer's design report in headless Chrome: dist/flyingwing.html (file://, no server), wing1000_fin_motor with a changed
//  span; the report on the page, its HTML and PDF buttons and the ZIP's report.html / report.pdf.
//  Checks: the HTML has the sections of `make report`, sixteen charts, three pictures, the changed parameter and every
//  line of the design checks (its details as checks.js formats them), and so has the text; the Design step its figures; the PDF is well formed (xref offsets point at their objects, %%EOF), has pages, fonts,
//  the pictures and the text. Writes them to <tmp>/fw_report_e2e/ for a look. (The text against make_report.py's:
//  report_parity.mjs.)
//  usage: node test/report_e2e.mjs   (after node build.mjs; CHROME=/path/to/chrome)
// =====================================================================
import { spawn } from "child_process";
import fs from "fs";
import os from "os";
import path from "path";
import { parseChecks } from "../src/checks.js";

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
if (await fetch("http://127.0.0.1:9334/json").then(() => true, () => false)) fail("port 9334 is taken: a Chrome of an earlier test still runs");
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
// (work saved before the designs were renamed: wing1m is wing1000_fin_motor now)
await js(`localStorage.setItem("fw-designer", JSON.stringify({ base: "designs/wing1m.scad", name: "rep_test", title: "Report test",
  overrides: { span: "1050" }, blocks: "" })); true`);
await cdp("Page.reload");
// the waiting symbols turn until the 3D view and the figures are there
const shown = (id) => `(document.querySelector("${id}") && getComputedStyle(document.querySelector("${id}")).display !== "none")`;
await until(`${shown("#viewWait")} && ${shown("#sumWait")}`, "waiting symbols at the start", 20);
await until(`["ok", "warn"].includes(document.querySelector("#status")?.className)`, "first evaluation", 180);
if (await js(shown("#viewWait"))) fail("the 3D view is there, its waiting symbol still turns");
await until(`!${shown("#sumWait")} && document.querySelectorAll("#dash svg").length > 0`, "the Summary's waiting symbol goes", 60);
// capture the downloads: every blob handed to an <a download>, as base64 by file name
await js(`window.__dl = {}; HTMLAnchorElement.prototype.click = function () {
  const n = this.download; fetch(this.href).then((r) => r.arrayBuffer()).then((b) => { let s = ""; const u = new Uint8Array(b);
    for (let i = 0; i < u.length; i += 32768) s += String.fromCharCode(...u.subarray(i, i + 32768)); window.__dl[n] = btoa(s); }); }; true`);
await js(`document.querySelector("#dlReportHtml").click(); document.querySelector("#dlReportPdf").click(); document.querySelector("#dlReport").click(); true`);
await until(`Object.keys(window.__dl).length >= 3`, "downloads", 120);
const got = await js(`window.__dl`);
fs.mkdirSync(OUT, { recursive: true });
const buf = (n) => { if (!got[n]) fail("no download " + n + " (" + Object.keys(got) + ")"); return Buffer.from(got[n], "base64"); };
const html = buf("rep_test_report.html").toString("utf8"), pdf = buf("rep_test_report.pdf"), txt = buf("rep_test_report.txt").toString("utf8");
fs.writeFileSync(path.join(OUT, "report.html"), html); fs.writeFileSync(path.join(OUT, "report.pdf"), pdf);

// HTML: the sections, tables, charts and pictures of `make report`, the changed parameter, the design checks' text
for (const s of ["rep_test: design report", "At a glance", "Handling", "All design checks and dimensions", "Print heights", "1 Overview", "2 Configuration", "3 Weights and balance", "4 Performance", "5 Spanwise loading", "6 Stability", "7 Parts and checks", "Flight and load estimates", "Compared with the starting design", "Circling flight", "Wind and speed to fly", "Flight time and distance", "Take-off weight", "Battery position and balance range", "Loads and spar strength", "Servo torque", "Bill of materials",
  "Appendix: all parameters", "Set by <code>rep_test.scad</code>", "<code>span</code>", "<code>1050</code>", "Report test", "Base design <code>designs/wing1000_fin_motor.scad</code>", "--accent: #2a78d6"]) if (!html.includes(s)) fail("html lacks " + s);
const vis = await js(`[document.querySelectorAll("#dash .tile").length, document.querySelectorAll("#dash svg").length, document.querySelectorAll("#dash .hrow").length, document.querySelector("#checks .verdict")?.textContent].join()`);
if (!/^6,16,6,(✓ All|✕ \d+) design check/.test(vis)) fail("Design step: " + vis);
if (/Dynamic modes|vortex|VLM value/i.test(html.replace(/<h2[^>]*>Appendix[^]*/, ""))) fail("html: a section of the full report");
if (/not generated|undefined|NaN/.test(html.replace(/<style[^]*?<\/style>/, "").replace(/data:image[^"]*/g, ""))) fail("html: a missing figure or value");
const count = (re) => (html.match(re) || []).length;
if (count(/<svg /g) !== 16 || count(/data:image\/png;base64,/g) !== 3) fail(`html: ${count(/<svg /g)} charts, ${count(/data:image\/png;base64,/g)} pictures (16 and 3 expected)`);
const raw = (await js(`document.querySelector("#reportText").textContent`)).split("\n"), lines = raw.filter((l) => l && !/^(PARTS \[|BOM\||=== )/.test(l));
const checks = parseChecks(raw), squash = (s) => s.replace(/\s+/g, "");
if (checks.length !== lines.length) fail(`${checks.length} checks from ${lines.length} report lines`);
const plain = html.replace(/<[^>]+>/g, "").replace(/&lt;/g, "<").replace(/&gt;/g, ">").replace(/&quot;/g, '"').replace(/&amp;/g, "&").replace(/\s+/g, " ");
const missing = checks.flatMap((c) => [c.title, ...c.details]).filter((s) => !squash(plain).includes(squash(s)));
if (missing.length) fail(`html lacks ${missing.length} check texts, e.g. ${missing[0]}`);
fs.writeFileSync(path.join(OUT, "report.txt"), txt);
if (!/1050 mm/.test(txt) || !txt.includes("AT A GLANCE") || checks.some((c) => !txt.includes(c.title.split(" ")[0]))) fail("report text");
if (txt.split("\n").some((l) => [...l].length > 100)) fail("report text: a line over 100 columns");
// View shows the same document
await js(`document.querySelector("#viewReport").click(); true`);
await until(`document.querySelector("#reportFrame").contentDocument?.querySelectorAll("svg").length === 16`, "report tab", 60);
await until(`!${shown("#repWait")}`, "the report's waiting symbol goes", 5);
await cdp("Emulation.setDeviceMetricsOverride", { width: 1500, height: 900, deviceScaleFactor: 1, mobile: false });
await sleep(500);
fs.writeFileSync(path.join(OUT, "tab.png"), Buffer.from((await cdp("Page.captureScreenshot")).result.data, "base64"));

// PDF: structure (header, xref offsets, trailer), pages, fonts, image, text
const ps = pdf.toString("latin1");
if (!ps.startsWith("%PDF-1.4") || !ps.trimEnd().endsWith("%%EOF")) fail("pdf header / EOF");
const sx = +ps.match(/startxref\n(\d+)/)[1];
if (!ps.slice(sx).startsWith("xref")) fail("startxref offset");
const xr = ps.slice(sx).split("\n"), n = +xr[1].split(" ")[1];
for (let i = 1; i < n; i++) { const o = +xr[2 + i].slice(0, 10); if (!ps.slice(o).startsWith(`${i} 0 obj`)) fail(`xref entry ${i} -> ${o}`); }
const pages = +ps.match(/\/Count (\d+)/)[1];
if (pages < 2) fail("pdf pages " + pages);
if ((ps.match(/\/Subtype \/Image \/Width \d+ \/Height \d+ .*\/DCTDecode/g) || []).length !== 3) fail("pdf: 3 pictures expected");
const words = [...ps.matchAll(/\(((?:[^()\\]|\\.)*)\) Tj/g)].map((m) => m[1]).join(" ");
for (const s of ["/Helvetica-Bold", "/Symbol"]) if (!ps.includes(s)) fail("pdf lacks " + s);
for (const s of ["rep_test: design report", "1 Overview", "3 Weights and balance", "rep_test: performance", "1 / " + pages]) if (!words.includes(s)) fail("pdf lacks " + s);

// the ZIP (of one small part) carries both too
await js(`window.__dl = {}; document.querySelector('#tabs [data-tab="export"]').click(); { const p = document.querySelector("#expFormat"); p.value = "stl"; p.dispatchEvent(new Event("change")); } document.querySelector("#expAll").click(); document.querySelector("#x-hinges input").click(); document.querySelector("#expRun").click(); true`);
await until(`Object.keys(window.__dl).length >= 1`, "zip", 180);
const zipb = Buffer.from((await js(`window.__dl`))["rep_test.zip"] || "", "base64").toString("latin1");
for (const s of ["rep_test/report.html", "rep_test/report.pdf", "rep_test/report.txt"]) if (!zipb.includes(s)) fail("zip lacks " + s);

console.log(`report e2e: ok (html ${(html.length / 1024).toFixed(0)} kB, pdf ${pages} pages ${(pdf.length / 1024).toFixed(0)} kB, ${lines.length} report lines; ${OUT})`);
chrome.kill();
process.exit(0);
