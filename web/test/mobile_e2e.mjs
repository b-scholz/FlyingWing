// =====================================================================
//  The designer on emulated phones and tablets in headless Chrome: dist/flyingwing.html (file://, no server)
//  Checks per device: which panes are there for each button of the bar, nothing wider than the screen, the buttons large enough
//  for a finger; the steps bring their pane; a tap on a figure shows its text; turning the device keeps the pane and the aircraft in view;
//  a failed check in the header leads to the checks; the wizard fills the phone and ends in the 3D view; a wide screen has no bar.
//  usage: node test/mobile_e2e.mjs   (after node build.mjs; CHROME=/path/to/chrome)
// =====================================================================
import { spawn } from "child_process";
import fs from "fs";
import os from "os";
import path from "path";

const HERE = path.dirname(new URL(import.meta.url).pathname);
const DIST = path.resolve(HERE, "../dist/flyingwing.html"), PORT = 9341;
const CHROME = process.env.CHROME || ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome", "/usr/bin/google-chrome",
  "/usr/bin/chromium", "/usr/bin/chromium-browser"].find((p) => fs.existsSync(p));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let chrome;
const fail = (m) => { console.log("mobile e2e: FAIL " + m); chrome?.kill(); process.exit(1); };
if (!CHROME) { console.log("skipped: no Chrome (CHROME=/path/to/chrome)"); process.exit(0); }
if (!fs.existsSync(DIST)) fail("no dist/flyingwing.html (node build.mjs)");

const prof = fs.mkdtempSync(path.join(os.tmpdir(), "fw-mobile-"));
if (await fetch(`http://127.0.0.1:${PORT}/json`).then(() => true, () => false)) fail(`port ${PORT} is taken: a Chrome of an earlier test still runs`);
chrome = spawn(CHROME, ["--headless=new", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--no-first-run",
  `--remote-debugging-port=${PORT}`, `--user-data-dir=${prof}`, "--allow-file-access-from-files", "about:blank"], { stdio: "ignore" });
let tabs;
for (let i = 0; i < 50; i++) { try { tabs = await (await fetch(`http://127.0.0.1:${PORT}/json`)).json(); break; } catch { await sleep(200); } }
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
const until = async (expr, what, s = 120) => { for (let i = 0; i < s * 4; i++) { if (await js(expr)) return; await sleep(250); } fail(`timeout: ${what}`); };
const size = async (w, h) => { await cdp("Emulation.setDeviceMetricsOverride", { width: w, height: h, deviceScaleFactor: 1, mobile: true }); await sleep(400); };
const point = (sel) => js(`(() => { const r = document.querySelector(${JSON.stringify(sel)}).getBoundingClientRect(); return [r.x + r.width / 2, r.y + r.height / 2]; })()`);
// a real tap at the middle of an element (it must be reachable there, not covered)
const tap = async (sel) => {
  const [x, y] = await point(sel);
  if (!await js(`(() => { const e = document.elementFromPoint(${x}, ${y}); return !!e && (e.closest(${JSON.stringify(sel)}) !== null); })()`)) fail(`${sel} cannot be tapped at ${x}, ${y}`);
  await cdp("Input.dispatchTouchEvent", { type: "touchStart", touchPoints: [{ x, y }] });
  await cdp("Input.dispatchTouchEvent", { type: "touchEnd", touchPoints: [] });
  await sleep(350);
};
const panes = () => js(`["params", "center", "right"].filter((i) => document.getElementById(i).getBoundingClientRect().width > 0).join("+")`);
const settled = async (what) => { await sleep(900); await until(`["ok", "warn", "err"].includes(document.querySelector("#status").className)`, what, 180); };
const wider = () => js(`(() => { const W = innerWidth, H = innerHeight, bad = [...document.querySelectorAll("header *, #paneBar *, #vtools *, #params *, #right *, dialog[open] *")].filter((e) => {
  const r = e.getBoundingClientRect(); return r.width && (r.right > W + 1 || r.left < -1) && !e.closest(".pop, pre, svg, table, .srvcard"); });
  const bar = document.querySelector("#paneBar").getBoundingClientRect();
  return [document.documentElement.scrollWidth > W ? "the page" : "", bar.height && bar.bottom > H + 1 ? "the bar below the screen" : "", ...bad.slice(0, 3).map((e) => e.tagName + "#" + e.id + "." + e.className)].filter(Boolean).join(", "); })()`);

await cdp("Emulation.setTouchEmulationEnabled", { enabled: true, maxTouchPoints: 5 });
// the wizard on a phone
await size(390, 844);
await cdp("Page.navigate", { url: "file://" + DIST });
await until(`!!document.querySelector("dialog.wizard")?.open`, "the first visit's wizard", 60);
if (await js(`document.querySelector("dialog.wizard").getBoundingClientRect().width`) !== 390 || await wider()) fail("the wizard on a phone: " + await wider());
await js(`[...document.querySelectorAll(".wzfoot button")].find((b) => b.textContent === "Next").click()`);
await until(`!document.querySelector("#wzCreate").disabled`, "the wizard's check", 180);
if (await wider()) fail("the wizard's second page: " + await wider());
await tap("#wzCreate"); await settled("the new design");
if (await panes() !== "center") fail("after the wizard: " + await panes());

const ONE = { params: "params", view: "center", right: "right" }, TWO = { params: "params+center", view: "center", right: "center+right" };
for (const [name, w, h, want] of [["phone", 390, 844, ONE], ["small phone", 360, 640, ONE], ["phone sideways", 844, 390, TWO], ["small phone sideways", 667, 375, TWO], ["tablet", 820, 1180, TWO], ["tablet sideways", 1024, 768, TWO]]) {
  await size(w, h);
  for (const p of ["params", "right", "view"]) {
    await tap(`#paneBar [data-show=${p}]`);
    if (await panes() !== want[p]) fail(`${name}, ${p}: ${await panes()}`);
    if (await wider()) fail(`${name}, ${p}, wider than the screen: ${await wider()}`);
  }
  for (const [step, label] of [["optimise", "Optimise"], ["export", "Print"], ["help", "Help"], ["summary", "Analysis"]]) {
    await tap(`#tabs [data-tab=${step}]`);
    const got = await panes(), full = step === "export";
    if (got !== (full ? "right" : want.right) || await js(`document.querySelector("#paneRight").textContent`) !== label) fail(`${name}, step ${step}: ${got}`);
    if (await wider()) fail(`${name}, step ${step}, wider than the screen: ${await wider()}`);
  }
  const small = await js(`[...document.querySelectorAll("header button, header summary, #paneBar button, #t-summary button")].filter((b) => { const r = b.getBoundingClientRect(); return r.width && r.height < 34; }).map((b) => b.textContent).join(", ")`);
  if (small) fail(`${name}, too small for a finger: ${small}`);
}

// a figure's text by a tap; gone after scrolling
await size(390, 844);
await until(`document.querySelectorAll("#dash [data-tip]").length > 5`, "the figures");
await js(`document.querySelector("#dash [data-tip]").id = "tipHere"; document.querySelector("#tipHere").scrollIntoView({ block: "center" })`); await sleep(400);
await tap("#tipHere");
if (await js(`document.querySelector("#tip").hidden || !document.querySelector("#tip").textContent`)) fail("no text on tapping a figure");
await js(`document.querySelector("#t-summary").scrollTop += 60`); await sleep(300);
if (!await js(`document.querySelector("#tip").hidden`)) fail("a figure's text stays after scrolling");

// turned: the pane stays, the 3D view fills its room
await tap("#paneBar [data-show=view]");
for (const [w, h] of [[844, 390], [390, 844]]) {
  await size(w, h);
  const c = await js(`(() => { const a = document.querySelector("#viewer").getBoundingClientRect(), b = document.querySelector("#viewer canvas").getBoundingClientRect(); return [a.width - b.width, a.height - b.height, a.width, document.querySelector("main").dataset.pane]; })()`);
  if (Math.abs(c[0]) > 1 || Math.abs(c[1]) > 1 || c[2] < 300 || c[3] !== "view") fail("the 3D view after turning: " + c);
}

// a failed check: from the header to the checks
await tap("#paneBar [data-show=params]");
await js(`(() => { document.querySelector("#expert").open = true; const f = document.querySelector("#pfilter"); f.value = "rear_spar_end"; f.dispatchEvent(new Event("input")); })()`); await sleep(500);
await js(`(() => { const i = [...document.querySelectorAll("#pexpert .prow")].find((r) => r.querySelector("code").textContent === "rear_spar_end").querySelector(".pin input"); i.value = "480"; i.dispatchEvent(new Event("change", { bubbles: true })); })()`);
await settled("the changed value");
if (await panes() !== "params") fail("a change leaves the settings: " + await panes());
if (!await js(`["warn", "err"].includes(document.querySelector("#status").className)`)) fail("no failed check: " + await js(`document.querySelector("#status").textContent`));
if (await wider()) fail("with a failed check, wider than the screen: " + await wider());
await tap("#status");
if (await panes() !== "right" || !await js(`!!document.querySelector("#checks .chk.fail")`)) fail("the way to the failed checks: " + await panes());

// a wide screen: all three, no bar
await size(1300, 900);
if (await panes() !== "params+center+right" || await js(`document.querySelector("#paneBar").offsetWidth`) !== 0) fail("a wide screen: " + await panes());

console.log("mobile e2e: ok (6 screens)");
chrome.kill();
process.exit(0);
