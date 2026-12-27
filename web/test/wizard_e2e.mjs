// =====================================================================
//  The new-design wizard and the optimiser in headless Chrome (dist/flyingwing.html, no server): a tail-heavy choice
//  (1.86 m, motor, fin, full-span elevons with wing servos) must come out balanced with a longer nose; the optimiser
//  must run on it and Apply its result; the downloaded .scad must load again unchanged. Then a 1 m design that takes its
//  airfoils from another design's file: they must be in the downloaded .scad.
//  usage: node test/wizard_e2e.mjs   (after node build.mjs; CHROME=/path/to/chrome)
// =====================================================================
import { spawn } from "child_process";
import fs from "fs";
import os from "os";
import path from "path";

const HERE = path.dirname(new URL(import.meta.url).pathname);
const DIST = path.resolve(HERE, "../dist/flyingwing.html");
const CHROME = process.env.CHROME || ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome", "/usr/bin/google-chrome",
  "/usr/bin/chromium", "/usr/bin/chromium-browser"].find((p) => fs.existsSync(p));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let chrome;
const fail = (m) => { console.log("wizard e2e: FAIL " + m); chrome?.kill(); process.exit(1); };
if (!CHROME) { console.log("skipped: no Chrome (CHROME=/path/to/chrome)"); process.exit(0); }
if (!fs.existsSync(DIST)) fail("no dist/flyingwing.html (node build.mjs)");

const prof = fs.mkdtempSync(path.join(os.tmpdir(), "fw-wiz-"));
chrome = spawn(CHROME, ["--headless=new", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--no-first-run",
  "--remote-debugging-port=9336", `--user-data-dir=${prof}`, "--allow-file-access-from-files", "about:blank"], { stdio: "ignore" });
let tabs;
for (let i = 0; i < 50; i++) { try { tabs = await (await fetch("http://127.0.0.1:9336/json")).json(); break; } catch { await sleep(200); } }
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


const saved = () => js(`JSON.parse(localStorage.getItem("fw-designer"))`);
const idle = `["ok", "warn"].includes(document.querySelector("#status")?.className)`;
// one design through the wizard: [step title -> the value of its radio button], then Create
async function wizard(choices, name) {
  await js(`document.querySelector("#wizardBtn").click(); true`);
  for (const v of choices) {
    await js(`(() => { const d = document.querySelector("dialog.wizard"); [...d.querySelectorAll(".choice")].find((c) => c.querySelector("b").textContent.trim().startsWith(${JSON.stringify(v)})).querySelector("input").click(); return true; })()`);
    await js(`[...document.querySelectorAll("dialog.wizard .wzfoot button")].find((b) => b.textContent === "Next").click(); true`);
  }
  await js(`(() => { const i = document.querySelector("dialog.wizard .form input"); i.value = "${name}"; i.dispatchEvent(new Event("change")); return true; })()`);
  await until(`[...document.querySelectorAll("dialog.wizard .wzfoot button")].some((b) => b.textContent === "Create design" && !b.disabled)`, "the wizard's balance", 240);
  const hints = await js(`[...document.querySelectorAll("dialog.wizard .wzbody .hint, dialog.wizard .wzbody .fail")].map((e) => e.textContent)`);
  await js(`[...document.querySelectorAll("dialog.wizard .wzfoot button")].find((b) => b.textContent === "Create design").click(); true`);
  await until(`!document.querySelector("dialog.wizard")`, "the dialog to close", 20);
  await sleep(500);
  await until(idle, "the new design's evaluation", 180);
  return hints;
}
await cdp("Page.navigate", { url: "file://" + DIST });
await sleep(1500);
await js(`window.confirm = () => true; document.querySelector("dialog.wizard")?.close(); true`);
let hints = await wizard(["1.86 m", "Sport", "Electric", "Vertical fin", "Full-span elevons, a servo in each wing"], "wiz_a");
let s = await saved();
if (!(+s.overrides.nose_ext > 0)) fail("no longer nose: " + JSON.stringify(s.overrides) + hints);
if (hints.some((h) => h.startsWith("balance:"))) fail("not balanced: " + hints);
const report = await js(`document.querySelector("#scadText").textContent`);
if (!report.includes("nose_ext")) fail("the design file lacks nose_ext");

// a short optimiser run (sweep only plus the load), applied
await js(`(() => { const set = (id, v) => { const e = document.querySelector(id); e.value = v; e.dispatchEvent(new Event("change")); };
  document.querySelector('#tabs [data-tab="opt"]').click(); set("#optRounds", "1"); set("#optSweeps", "14, 16");
  document.querySelectorAll("#optAf input[type=checkbox]").forEach((c) => { if (c.checked) c.click(); }); document.querySelector("#optRun").click(); return true; })()`);
await until(`/done|error/.test(document.querySelector("#optLog").textContent)`, "the optimiser", 400);
const log = await js(`document.querySelector("#optLog").textContent`);
if (!/done: L\/D \d/.test(log)) fail("optimiser: " + log.slice(-600));
await js(`document.querySelector("#optApply").click(); true`);
s = await saved();
if (!s.overrides.load_shape) fail("Apply changed nothing: " + JSON.stringify(s.overrides));
await sleep(500); await until(idle, "the applied design's evaluation", 180);

// a design with another design's airfoils
await wizard(["1 m", "Sport", "Electric", "Winglets", "Elevons, a servo in each wing"], "wiz_b");
const text = await js(`document.querySelector("#scadText").textContent`);
for (const m of new Set(text.match(/airfoil_\w+_slice\(\)/g))) if (!text.includes("function " + m.replace("()", " ()")) && !text.includes("function " + m)) {
  const n = m.match(/airfoil_(\w+)_slice/)[1].toLowerCase();
  if (!text.toLowerCase().includes(`airfoils/${n}.scad`)) fail(`the design file lacks airfoil ${n}`);
}
const before = await saved();
await js(`(async () => { const dt = new DataTransfer(); dt.items.add(new File([document.querySelector("#scadText").textContent], "wiz_b.scad"));
  const i = document.querySelector("#loadFile"); i.files = dt.files; await i.onchange({ target: i }); return true; })()`);
await sleep(500); await until(idle, "the loaded design's evaluation", 180);
const after = await saved();
const same = (a, b) => JSON.stringify(Object.entries(a).filter(([k]) => a[k] !== b[k]).map(([k]) => k));
if (after.base !== before.base || same(before.overrides, after.overrides) !== "[]") fail("loading the file changed: " + same(before.overrides, after.overrides));
if ((after.blocks.match(/_slice/g) || []).length < 1) fail("the loaded file lost its airfoils");
console.log("wizard e2e: ok (nose +" + (hints.join(" ").match(/the nose (\d+)/) || [])[1] + " mm; " + log.trim().split("\n").pop() + ")");
chrome.kill(); process.exit(0);
