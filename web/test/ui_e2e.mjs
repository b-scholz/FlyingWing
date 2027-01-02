// =====================================================================
//  The designer's page in headless Chrome: dist/flyingwing.html (file://, no server)
//  Checks: the wizard's two pages (a choice keeps the typed name and the focus) and that a new design counts as unchanged; the settings
//  in plain words (units, one choice for several parameters, back to the start, Undo all); the expert settings; the
//  menus; the steps and their ticks; the repair wizard: a failed check is found and repaired, nothing changes before the result is accepted, Undo brings the design back.
//  usage: node test/ui_e2e.mjs   (after node build.mjs; CHROME=/path/to/chrome)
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
const fail = (m) => { console.log("ui e2e: FAIL " + m); chrome?.kill(); process.exit(1); };
if (!CHROME) { console.log("skipped: no Chrome (CHROME=/path/to/chrome)"); process.exit(0); }
if (!fs.existsSync(DIST)) fail("no dist/flyingwing.html (node build.mjs)");

const prof = fs.mkdtempSync(path.join(os.tmpdir(), "fw-ui-"));
if (await fetch("http://127.0.0.1:9339/json").then(() => true, () => false)) fail("port 9339 is taken: a Chrome of an earlier test still runs");
chrome = spawn(CHROME, ["--headless=new", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--no-first-run", "--window-size=1500,950",
  "--remote-debugging-port=9339", `--user-data-dir=${prof}`, "--allow-file-access-from-files", "about:blank"], { stdio: "ignore" });
let tabs;
for (let i = 0; i < 50; i++) { try { tabs = await (await fetch("http://127.0.0.1:9339/json")).json(); break; } catch { await sleep(200); } }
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
const settled = async (what) => { await sleep(900); await until(`["ok", "warn", "err"].includes(document.querySelector("#status")?.className)`, what, 180); };
const text = (s) => js(`document.querySelector("${s}")?.textContent ?? ""`);
const set = (key, v, i = 0) => js(`(() => { const e = document.querySelectorAll('.srow[data-s="${key}"] input, .srow[data-s="${key}"] select')[${i}]; e.focus(); e.value = ${JSON.stringify(String(v))}; e.dispatchEvent(new Event("change", { bubbles: true })); return e.value; })()`);

// the wizard
await cdp("Page.navigate", { url: "file://" + DIST });
await until(`!!document.querySelector("dialog.wizard")?.open`, "the first visit's wizard", 60);
if (await js(`document.querySelectorAll(".wzsteps li").length`) !== 2) fail("the wizard's pages");
await js(`[...document.querySelectorAll(".wzfoot button")].find((b) => b.textContent === "Next").click(); const n = document.querySelector("#wzName"); n.value = "ui test"; n.dispatchEvent(new Event("change")); document.querySelector('.choice input[value="winglet"]').focus(); document.querySelector('.choice input[value="winglet"]').click(); true`);
const wz = await js(`[document.querySelectorAll(".choice").length, document.querySelectorAll(".choice .ic svg").length, document.querySelector("#wzName").value, document.activeElement.value, document.querySelector("#wzCreate").disabled].join()`);
if (wz !== "14,14,ui_test,winglet,true") fail("the wizard's second page: " + wz);
await until(`!document.querySelector("#wzCreate").disabled`, "the wizard's check", 180);
if (!/All design checks pass/.test(await text("#wzVerdict"))) fail("the wizard's verdict: " + await text("#wzVerdict"));
await js(`document.querySelector("#wzCreate").click(); true`); await settled("the new design");
const start = await saved();
if (start.name !== "ui_test" || start.overrides.winglet !== "true" && !/winglet/.test(start.base)) fail("the new design: " + JSON.stringify(start));
if (await text("#pcount") !== "nothing changed yet" || !(await js(`document.querySelector("#resetBtn").hidden`))) fail("a new design counts as changed: " + await text("#pcount"));

// the settings
if (await js(`document.querySelectorAll("#settings .srow").length`) !== 13) fail("settings: " + await text("#settings"));
await set("span", 104); await settled("the longer span");
if ((await saved()).overrides.span !== "1040") fail("Wingspan 104 cm: " + JSON.stringify((await saved()).overrides.span));
if ((await saved()).overrides.wing_sections !== "3") fail("104 cm need three sections per wing on this printer: " + JSON.stringify((await saved()).overrides));
if (await js(`document.activeElement.closest(".srow")?.dataset.s`) !== "span") fail("the focus left the changed setting");
await set("controls", "fuselage"); await settled("servos in the fuselage");
let o = (await saved()).overrides;
if (o.servo_place !== '"fuselage"' || o.elevon_root !== "true") fail("Control surfaces: " + JSON.stringify(o));
await js(`document.querySelector('.srow[data-s="controls"] .reset').click(); true`); await settled("the controls back");
o = (await saved()).overrides;
if (o.servo_place !== start.overrides.servo_place || o.elevon_root !== start.overrides.elevon_root) fail("back to the start: " + JSON.stringify(o));
// the fuselage pins: thicker and deeper holes; one too thick for the wall fails a check; none
await set("align_rod", 1.5); await settled("1.5 mm pins"); await set("align_rod", 12, 1); await settled("12 mm deep"); await set("align_clear", 0.25); await settled("the pins' clearance");
o = (await saved()).overrides;
if (o.align_rod !== "[1.5, 12]" || o.align_clear !== "0.25" || await js(`document.querySelector("#status").className`) !== "ok") fail("fuselage pins: " + JSON.stringify(o) + await text("#checks"));
await set("align_rod", 3); await settled("3 mm pins");
if (!/TOO THICK/i.test(await text("#checks"))) fail("3 mm pins on a 1 m wing pass: " + await text("#checks"));
await set("align_rod", 0); await settled("no pins");
if (await js(`document.querySelectorAll('.srow[data-s="align_clear"]').length`)) fail("a clearance without pins");
await js(`document.querySelector('.srow[data-s="align_rod"] .reset').click(); true`); await settled("the pins back");
await js(`document.querySelector('.srow[data-s="align_clear"] .reset').click(); true`); await settled("their clearance back");
// no remote control: neither elevons nor servos nor a trim table over elevon angles; and back
await set("controls", "free"); await settled("free flying");
if ((await saved()).overrides.servo_place !== '"none"' || await js(`document.querySelector("#status").className`) === "err") fail("free flying: " + JSON.stringify((await saved()).overrides) + await text("#checks"));
if (/undefined|NaN|elevon .*°/i.test(await text("#t-summary"))) fail("free flying, the summary: " + await text("#t-summary"));
await js(`document.querySelector('.srow[data-s="controls"] .reset').click(); true`); await settled("the controls back");
await js(`document.querySelector('.srow[data-s="span"] .reset').click(); true`); await settled("the span back");
if (await text("#pcount") !== "nothing changed yet") fail("the span taken back leaves changes: " + JSON.stringify((await saved()).overrides));
if (!(await js(`document.querySelector('.srow[data-s="controls"] option[value="flaperon"]').disabled`))) fail("flaperons offered on a wing in two parts");
await set("span", 70); await settled("a shorter span");
if (await js(`document.querySelector("#status").className`) === "err") fail("70 cm: " + await text("#checks"));
await js(`document.querySelector("#expert").open = true; const f = document.querySelector("#pfilter"); f.value = "washout"; f.dispatchEvent(new Event("input")); true`);
if (!(await js(`!!document.querySelector('#pexpert .prow[data-p="washout"] input')`))) fail("the search in the expert settings");
await js(`window.confirm = () => true; document.querySelector("#resetBtn").click(); true`); await settled("undo all");
if (JSON.stringify((await saved()).overrides) !== JSON.stringify(start.overrides)) fail("Undo all changes");

// a design error: the way back
await js(`(() => { const f = document.querySelector("#pfilter"); f.value = "rear_spar_end"; f.dispatchEvent(new Event("input")); const i = document.querySelector('#pexpert .prow[data-p="rear_spar_end"] input'); i.value = "900"; i.dispatchEvent(new Event("change")); return true; })()`); await settled("a rod longer than the wing");
if (!/Design error/.test(await text("#checks"))) fail("no design error: " + await text("#checks"));
await js(`document.querySelector("#goBack").click(); true`); await settled("back");
if (JSON.stringify((await saved()).overrides) !== JSON.stringify(start.overrides)) fail("back to the last working design");

// the menus
await js(`document.querySelector("#fileMenu").open = true; document.querySelector("#viewer").click(); true`);
if (await js(`document.querySelector("#fileMenu").open`)) fail("the File menu stays open");
await js(`document.querySelector("#viewMenu").open = true; document.dispatchEvent(new KeyboardEvent("keydown", { key: "Escape" })); true`);
if (await js(`document.querySelector("#viewMenu").open`)) fail("Esc does not close the menu");

// the steps
const steps = () => js(`[...document.querySelectorAll("#tabs button")].map((b) => b.textContent + (b.classList.contains("on") ? "*" : "") + (b.classList.contains("done") ? "+" : "")).join(" ")`);
if (await steps() !== "1Design*+ 2Optimise 3Print Help") fail("the steps: " + await steps());
await js(`document.querySelector("#nextOpt").click(); true`);
if (await steps() !== "1Design+ 2Optimise* 3Print Help" || await js(`document.querySelector("#t-opt").hidden || !document.querySelector("#t-server").hidden`)) fail("Next: Optimise: " + await steps());
await js(`document.querySelector("#optHow input[value=server]").click(); true`);
if (await js(`!document.querySelector("#t-opt").hidden || document.querySelector("#t-server").hidden`)) fail("Thorough");
await js(`document.querySelector("#optHow input[value=opt]").click(); document.querySelector("#nextPrint").click(); true`);
if (await steps() !== "1Design+ 2Optimise 3Print* Help") fail("Next: Print: " + await steps());

// the repair wizard: a rod that is too long for the thin tip
await js(`localStorage.setItem("fw-designer", JSON.stringify({ base: "designs/wing1000_fin_motor.scad", name: "fix_e2e", title: "", overrides: { rear_spar_end: "440" }, blocks: "" })); true`);
await cdp("Page.reload"); await sleep(1000); await settled("a design with a failed check");
if (!/check.* failed/.test(await text("#status")) || /\+/.test((await steps()).split(" ")[0])) fail("no failed check to repair: " + await text("#status"));
const openIt = async () => { await js(`document.querySelector("#fixBtn").click(); true`); await until(`!!document.querySelector("#repairDlg .rpf, #repairDlg .okl, #repairDlg .fail")`, "the wizard's findings", 180); };
await openIt();
if (!(await js(`!!document.querySelector('#repairDlg .rpf[data-f="fits"]')`))) fail("the wizard's findings: " + await text("#repairDlg"));
// left as it is: nothing to do, and Cancel changes nothing
await js(`for (const q of document.querySelectorAll("#repairDlg select")) { q.value = "skip"; q.dispatchEvent(new Event("change")); } true`);
if (!(await js(`document.querySelector("#rpRun").disabled`))) fail("everything left as it is, but Repair is offered");
await js(`document.querySelector("#repairDlg .wzfoot button").click(); true`); await sleep(300);
if (await js(`!!document.querySelector("#repairDlg")`) || JSON.stringify((await saved()).overrides) !== '{"rear_spar_end":"440"}') fail("Cancel changed the design");
await openIt();
await js(`document.querySelector("#rpRun").click(); true`);
await until(`!!document.querySelector("#rpApply")`, "the repair", 240);
if (JSON.stringify((await saved()).overrides) !== '{"rear_spar_end":"440"}') fail("the design changed before the result was accepted");
if (!/Faileddesignchecks40/.test((await text("#repairDlg .rpt")).replace(/\s/g, ""))) fail("the result: " + await text("#repairDlg .rpt"));
await js(`document.querySelector("#rpApply").click(); true`); await sleep(500); await settled("the repaired design");
if (!/^Repaired/.test(await text("#fixed")) || !/All design checks pass/.test(await text("#checks"))) fail("the repair: " + await text("#checks"));
const fixed = (await saved()).overrides, note = await text("#fixed li");
await js(`document.querySelector("#fixUndo").click(); true`); await settled("undo");
if (JSON.stringify((await saved()).overrides) !== '{"rear_spar_end":"440"}' || !/failed/.test(await text("#status"))) fail("Undo of the repair");

console.log(`ui e2e: ok (repaired: ${note} ${JSON.stringify(fixed)})`);
chrome.kill();
process.exit(0);
