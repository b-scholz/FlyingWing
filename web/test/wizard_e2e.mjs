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
if (await fetch("http://127.0.0.1:9336/json").then(() => true, () => false)) fail("port 9336 is taken: a Chrome of an earlier test still runs");
chrome = spawn(CHROME, ["--headless=new", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--no-first-run", "--window-size=1500,950",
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
// one design through the wizard: the wingspan (cm) on its first page, the choices on the second, then Create
async function wizard(choices, name) {
  await js(`document.querySelector("#wizardBtn").click(); true`);
  for (const v of choices) {
    if (typeof v === "number") await js(`(() => { const i = document.querySelector("#wzSpan"); i.value = ${v}; i.dispatchEvent(new Event("input")); i.dispatchEvent(new Event("change"));
      [...document.querySelectorAll("dialog.wizard .wzfoot button")].find((b) => b.textContent === "Next").click(); return true; })()`);
    else await js(`(() => { const d = document.querySelector("dialog.wizard"); [...d.querySelectorAll(".choice")].find((c) => c.querySelector("b").textContent.trim().startsWith(${JSON.stringify(v)})).querySelector("input").click(); return true; })()`);
  }
  await js(`(() => { const i = document.querySelector("#wzName"); i.value = "${name}"; i.dispatchEvent(new Event("change")); return true; })()`);
  await until(`[...document.querySelectorAll("dialog.wizard .wzfoot button")].some((b) => b.textContent === "Create design" && !b.disabled)`, "the wizard's balance", 240);
  const hints = await js(`[...document.querySelectorAll("dialog.wizard .wzbody .hint, dialog.wizard .wzbody .fail")].map((e) => e.textContent)`);
  await js(`[...document.querySelectorAll("dialog.wizard .wzfoot button")].find((b) => b.textContent === "Create design").click(); true`);
  await until(`!document.querySelector("dialog.wizard")`, "the dialog to close", 20);
  await sleep(500);
  await until(idle, "the new design's evaluation", 180);
  return hints;
}
await cdp("Page.navigate", { url: "file://" + DIST });
// (the first visit opens the wizard once the page has started, however long that takes: close that one first)
await until(`!!document.querySelector("dialog.wizard")?.open`, "the first visit's wizard", 60);
await js(`window.confirm = () => true; document.querySelector("dialog.wizard").close(); true`);
await until(`!document.querySelector("dialog.wizard")`, "the first visit's wizard to close", 20);
let hints = await wizard([186, "Sport", "Electric", "Vertical fin", "Full-span elevons, a servo in each wing"], "wiz_a");
let s = await saved();
if (!(+s.overrides.nose_ext > 0)) fail("no longer nose: " + JSON.stringify(s.overrides) + hints);
if (hints.some((h) => h.startsWith("balance:"))) fail("not balanced: " + hints);
const report = await js(`document.querySelector("#scadText").textContent`);
if (!report.includes("nose_ext")) fail("the design file lacks nose_ext");

// a short optimiser run (sweep only plus the load), applied
await js(`(() => { const set = (id, v) => { const e = document.querySelector(id); e.value = v; e.dispatchEvent(new Event("change")); };
  document.querySelector('#tabs [data-tab="optimise"]').click(); set("#optRounds", "1"); set("#optSweeps", "14, 16");
  document.querySelectorAll("#optAf input[type=checkbox]").forEach((c) => { if (c.checked) c.click(); }); document.querySelector("#optRun").click(); return true; })()`);
await until(`/done|error/.test(document.querySelector("#optLog").textContent)`, "the optimiser", 400);
const log = await js(`document.querySelector("#optLog").textContent`);
if (!/done: L\/D \d/.test(log)) fail("optimiser: " + log.slice(-600));
await js(`document.querySelector("#optApply").click(); true`);
s = await saved();
if (!s.overrides.load_shape) fail("Apply changed nothing: " + JSON.stringify(s.overrides));
await sleep(500); await until(idle, "the applied design's evaluation", 180);

// any wingspan: the number of wing sections follows from it
await wizard([150, "Sport", "Electric", "Vertical fin", "Elevons, a servo in each wing"], "wiz_150");
s = await saved();
if (+s.overrides.span !== 1500 || s.overrides.wing_sections !== "3" || !(+s.overrides.flap_len > 100)) fail("a wing of 1.5 m: " + JSON.stringify(s.overrides));

// ... down to a wing in one part, whose elevon runs along all of it (elevons on the outer wing only are not offered)
await wizard([58, "Sport", "Electric", "Vertical fin", "Full-span elevons, servos in the fuselage"], "wiz_58");
s = await saved();
if (+s.overrides.span !== 580 || s.overrides.wing_sections !== "1") fail("a wing of 58 cm: " + JSON.stringify(s.overrides));

// no remote control: no question about control surfaces, no elevons, servos or hinges among the parts, balanced by its twist
await wizard([100, "Free flying", "Glider", "Vertical fin"], "wiz_free");
s = await saved();
if (s.overrides.servo_place !== '"none"' && !/servo_place\s*=\s*"none"/.test(await js(`document.querySelector("#scadText").textContent`)) && !/freeflight/.test(s.base)) fail("free flying: " + s.base + JSON.stringify(s.overrides));
const freeSum = await js(`document.querySelector("#t-summary").textContent`);
if (/TOO (TAIL|NOSE)-HEAVY|undefined|NaN/.test(freeSum)) fail("free flying: " + freeSum.slice(0, 800));
await js(`document.querySelector('#tabs [data-tab="export"]').click(); true`);
await until(`document.querySelectorAll('[id^="x-"]').length > 4`, "the parts of the free-flying design", 60);
const freeParts = await js(`[...document.querySelectorAll('[id^="x-"]')].map((e) => e.id).join(" ")`);
await js(`document.querySelector('#tabs [data-tab="summary"]').click(); true`);
if (!/joiner/.test(freeParts) || /elevon|hinge|servo/.test(freeParts)) fail("free flying: parts " + freeParts);

// the panes: dragging the right splitter widens the 3D view, a double click puts the default back
const paneW = () => js(`document.querySelector("#center").getBoundingClientRect().width`);
const w0 = await paneW();
await js(`(() => { const s = document.querySelector('.split[data-pane="pr"]'), r = s.getBoundingClientRect(), y = r.top + 50, ev = (t, x, o = s) => o.dispatchEvent(new PointerEvent(t, { bubbles: true, clientX: x, clientY: y, pointerId: 1, button: 0, buttons: 1 }));
  s.setPointerCapture = () => {}; ev("pointerdown", r.left + 3); ev("pointermove", r.left - 97); ev("lostpointercapture", r.left - 97); return true; })()`);
const w1 = await paneW();
if (Math.abs(w0 - w1 - 100) > 6) fail(`splitter: the 3D view went from ${w0} to ${w1}`);
await js(`document.querySelector('.split[data-pane="pr"]').dispatchEvent(new MouseEvent("dblclick", { bubbles: true })); true`);
if (Math.abs(await paneW() - w0) > 2) fail("splitter: no way back to the default");

// a design with another design's airfoils
await wizard([100, "Sport", "Electric", "Winglets", "Elevons, a servo in each wing"], "wiz_b");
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

// the expert settings: parameters that need each other change together (the search-and-rescue wing with flaps, then with
// full-span elevons from the fuselage), without a design error or a failed check
await js(`localStorage.setItem("fw-designer", JSON.stringify({ base: "designs/wing2200_winglet_motor_sar.scad", name: "sar_e2e", title: "", overrides: {} })); true`);
await cdp("Page.reload"); await sleep(1500);
await until(idle, "the 2.2 m design", 180);
const setParam = async (n, v) => {
  await js(`(() => { const i = document.querySelector('.prow[data-p="${n}"] input, .prow[data-p="${n}"] select');
    if (i.type === "checkbox") i.checked = ${v === "true"}; else i.value = "${v}"; i.dispatchEvent(new Event("change")); return true; })()`);
  // (settled: done twice in a row, 1.5 s apart - the evaluation starts a moment after the change)
  for (let k = 0; k < 2; k++) { await sleep(1500); await until(idle + ` || document.querySelector("#status")?.className === "err"`, n, 180); }
  const cls = await js(`document.querySelector("#status").className`), rep = await js(`document.querySelector("#t-summary").textContent`);
  if (!["ok", "warn"].includes(cls) || /TOO TALL|DOES NOT FIT/.test(rep)) fail(`${n} = ${v}: ${cls} ${await js(`document.querySelector("#status").textContent`)}`);
  return (await saved()).overrides;
};
let o = await setParam("flaperon", "true");
if (o.flaperon !== "true" || o.servo_place !== '"fuselage"') fail("flaperon did not set servo_place: " + JSON.stringify(o));
if (!/servo_place/.test(await js(`document.querySelector("#paramNote").textContent`))) fail("no note on the linked settings");
o = await setParam("elevon_root", "true");
if (o.flaperon || o.elevon_root !== "true" || o.hinge_stations !== "[]" || o.servo_place !== '"fuselage"') fail("elevon_root: " + JSON.stringify(o));
o = await setParam("elevon_root", "false");
if (o.elevon_root || o.servo_place) fail("elevon_root off: " + JSON.stringify(o));
o = await setParam("servo_place", "fuselage");
if (o.elevon_root !== "true") fail("servo_place: " + JSON.stringify(o));

// the optimiser's last step alone: flaps with badly placed hinges get better ones, and the design report stays clean
await js(`localStorage.setItem("fw-designer", JSON.stringify({ base: "designs/wing2200_winglet_motor_sar.scad", name: "sar_e2e", title: "",
  overrides: { flaperon: "true", servo_place: '"fuselage"', flaperon_hinge_stations: "[0.4008, 0.4711, 0.6957, 0.8594]" } })); true`);
await cdp("Page.reload"); await sleep(1500); await until(idle, "the 2.2 m design with flaps", 180);
await js(`document.querySelector('[data-tab="optimise"]').click(); document.querySelector('#optWhat input[value=structure]').click(); document.querySelector("#optRun").click(); true`);
await until(`/^done/m.test(document.querySelector("#optLog").textContent)`, "rods and hinges", 180);
const slog = await js(`document.querySelector("#optLog").textContent`);
if (!/flaperon hinges: s .* instead of/.test(slog) || !/carbon rods:/.test(slog)) fail("rods and hinges: " + slog);
await js(`document.querySelector("#optApply").click(); true`); await sleep(2500); await until(idle, "the applied hinges", 180);
o = (await saved()).overrides;
const fh = JSON.parse(o.flaperon_hinge_stations);
if (fh[0] > 0.2 || fh[fh.length - 1] < 0.8 || fh.length < 4) fail("flaperon hinges: " + o.flaperon_hinge_stations);
if (!["ok", "warn"].includes(await js(`document.querySelector("#status").className`))) fail("the design with the new hinges fails");
console.log("wizard e2e: ok (nose +" + (hints.join(" ").match(/the nose (\d+)/) || [])[1] + " mm; " + log.trim().split("\n").pop() + ")");
chrome.kill(); process.exit(0);
