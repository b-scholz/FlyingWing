// =====================================================================
//  The designer's view menu and its Print step in headless Chrome: dist/flyingwing.html (file://, no server)
//  Checks: the view menu holds whole-aircraft views only (a saved part view falls back to the assembly); every printed
//  part has a preview window with a picture and its size; dragging turns a preview, a click enlarges it; exporting the
//  chosen parts puts their STLs into the previews and into a ZIP; a changed design drops them and draws the previews again.
//  usage: node test/parts_e2e.mjs   (after node build.mjs; CHROME=/path/to/chrome)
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
const fail = (m) => { console.log("parts e2e: FAIL " + m); chrome?.kill(); process.exit(1); };
if (!CHROME) { console.log("skipped: no Chrome (CHROME=/path/to/chrome)"); process.exit(0); }
if (!fs.existsSync(DIST)) fail("no dist/flyingwing.html (node build.mjs)");

const prof = fs.mkdtempSync(path.join(os.tmpdir(), "fw-parts-"));
if (await fetch("http://127.0.0.1:9338/json").then(() => true, () => false)) fail("port 9338 is taken: a Chrome of an earlier test still runs");
chrome = spawn(CHROME, ["--headless=new", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--no-first-run",
  "--remote-debugging-port=9338", `--user-data-dir=${prof}`, "--allow-file-access-from-files", "about:blank"], { stdio: "ignore" });
let tabs;
for (let i = 0; i < 50; i++) { try { tabs = await (await fetch("http://127.0.0.1:9338/json")).json(); break; } catch { await sleep(200); } }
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


const setParam = (n, v) => js(`(() => { const i = document.querySelector('.prow[data-p="${n}"] input'); i.value = "${v}"; i.dispatchEvent(new Event("change")); return true; })()`);
const drawn = `document.querySelectorAll(".pcard").length > 0 && [...document.querySelectorAll(".pcard")].every((c) => / mm high/.test(c.querySelector(".dims").textContent) && !c.querySelector("canvas").classList.contains("old"))`;
const hash = (n) => js(`document.querySelector("#x-${n} canvas").toDataURL().length + ":" + document.querySelector("#x-${n} canvas").toDataURL().slice(-3000)`);

await cdp("Page.navigate", { url: "file://" + DIST });
await sleep(1000);
await js(`localStorage.setItem("fw-designer", JSON.stringify({ base: "designs/wing1000_fin_motor.scad", name: "parts_test", title: "", overrides: {}, blocks: "", view: "body_nose", side: "right" })); true`);
await cdp("Page.reload");
await until(`["ok", "warn"].includes(document.querySelector("#status")?.className)`, "first evaluation", 180);
const views = await js(`[...document.querySelector("#view").options].map((o) => o.value).join() + " " + document.querySelector("#view").value`);
if (views !== "assembly,exploded,exploded_flap assembly") fail("view menu: " + views);

await js(`document.querySelector('#tabs [data-tab="export"]').click(); true`);
await until(drawn, "previews", 120);
const cards = await js(`[...document.querySelectorAll(".pcard")].map((c) => { const q = c.querySelector("canvas"), d = q.getContext("2d").getImageData(0, 0, q.width, q.height).data; let ink = 0;
  for (let i = 0; i < d.length; i += 4) if (Math.abs(d[i] - d[0]) + Math.abs(d[i + 1] - d[1]) + Math.abs(d[i + 2] - d[2]) > 30) ink++; return [c.id.slice(2), ink / (d.length / 4)]; })`);
const blank = cards.filter(([, ink]) => ink < 0.01);
if (cards.length < 15 || blank.length) fail(`${cards.length} previews, blank: ${blank.join(" ")}`);
for (const n of ["root_left", "root_right", "body_nose", "hinges"]) if (!cards.some(([c]) => c === n)) fail("no preview of " + n);

// drag, enlarge
const h0 = await hash("body_nose");
await js(`(() => { const c = document.querySelector("#x-body_nose canvas"); c.setPointerCapture = () => {}; for (const [t, x] of [["down", 20], ["move", 60], ["move", 90], ["up", 90]]) c.dispatchEvent(new PointerEvent("pointer" + t, { clientX: x, clientY: 50, bubbles: true })); return true; })()`);
await sleep(700);
if ((await hash("body_nose")) === h0) fail("dragging does not turn the preview");
await js(`document.querySelector("#x-fin canvas").click(); true`); await sleep(300);
if (!(await js(`document.querySelector("#partDlg").open && document.querySelector("#partName").textContent === "fin" && document.querySelector("#partView canvas").clientWidth > 300`))) fail("enlarged part");
await js(`document.querySelector("#partClose").click(); true`);

// export two small parts: the ZIP comes by itself, with them only
await js(`window.__zip = []; HTMLAnchorElement.prototype.click = function () { const n = this.download; fetch(this.href).then((r) => r.arrayBuffer()).then((b) => window.__zip.push(n + " " + new TextDecoder("latin1").decode(b).match(/stl\\/\\w+\\.stl/g))); }; true`);
const h1 = await hash("motor_mount");
await js(`document.querySelector("#expAll").click(); for (const n of ["hinges", "motor_mount"]) document.querySelector("#x-" + n + " input").click(); window.__label = document.querySelector("#expRun").textContent; document.querySelector("#expRun").click(); true`);
if ((await js(`window.__label`)) !== "Download 2 parts (ZIP)") fail("the button: " + await js(`window.__label`));
await until(`!document.querySelector("#expRun").disabled`, "export", 120);
const st = await js(`["hinges", "motor_mount", "fin"].map((n) => !document.querySelector("#x-" + n + " .dl").hidden).join() + " " + document.querySelector("#expProg").textContent`);
await until(`window.__zip.length > 0`, "the ZIP", 60);
const zipped = await js(`window.__zip.join("; ")`);
if (!zipped.startsWith("parts_test.zip") || !zipped.includes("stl/hinges.stl") || !zipped.includes("stl/motor_mount.stl") || zipped.includes("fin.stl")) fail("the ZIP: " + zipped);
if (!/^true,true,false 2 parts in parts_test.zip/.test(st)) fail("export: " + st);
if ((await hash("motor_mount")) === h1) fail("the preview does not show the exported STL");
// the same parts as a Bambu Studio project (the STLs are there already): two plates, for the printer chosen
await js(`window.__zip = []; const p = document.querySelector("#expPrinter"); window.__printers = p.options.length; p.value = "P1S"; p.dispatchEvent(new Event("change")); document.querySelector("#expBambu").click(); true`);
await until(`window.__zip.length > 0 && !document.querySelector("#expBambu").disabled`, "the Bambu Studio project", 60);
const bam = await js(`window.__zip.join("; ") + " | " + document.querySelector("#expProg").textContent + " | " + window.__printers + " " + localStorage.getItem("fw-printer")`);
if (!/^parts_test_bambu\.3mf null \| 2 print plates for the P1S in parts_test_bambu\.3mf \| 1\d P1S$/.test(bam)) fail("the Bambu Studio project: " + bam);
// and as PrusaSlicer projects: TPU and PETG are two files, in a ZIP
await js(`window.__zip = []; const q = document.querySelector("#expPrusaPrinter"); window.__printers = q.options.length; q.value = "MK4S"; q.dispatchEvent(new Event("change")); document.querySelector("#expPrusa").click(); true`);
await until(`window.__zip.length > 0 && !document.querySelector("#expPrusa").disabled`, "the PrusaSlicer project", 60);
const pru = await js(`window.__zip.join("; ") + " | " + document.querySelector("#expProg").textContent + " | " + window.__printers + " " + localStorage.getItem("fw-prusa")`);
if (!/^parts_test_prusa\.zip .*\| 2 PrusaSlicer projects \(2 beds\) for the MK4S in parts_test_prusa\.zip \| 11 MK4S$/.test(pru)) fail("the PrusaSlicer project: " + pru);

// another design: the STLs go, the previews follow
const d0 = await js(`document.querySelector("#x-fin .dims").textContent`);
await setParam("fin_h", 60);
await until(`document.querySelector("#x-fin .dims").textContent !== ${JSON.stringify(d0)} && ${drawn}`, "previews of the changed design", 120);
if (!(await js(`document.querySelector("#x-hinges .dl").hidden`))) fail("STLs of the old design kept");

console.log(`parts e2e: ok (${cards.length} previews)`);
chrome.kill();
process.exit(0);
