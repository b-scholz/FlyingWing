// End-to-end test of the designer with the local server: headless Chrome (DevTools protocol) opens the designer
// from tools/server.py, presses Run on a changed design (FW_QUICK=1: a short run without VLM and FEM), watches the progress, opens the
// reports, the ZIP and the new design; then a single optimiser task with "apply". Leaves nothing behind (the test designs and
// their output folders are removed).
// usage: node test/server_e2e.mjs        (needs Google Chrome / Chromium: CHROME=/path; starts the server on the first free port from 8766)
import { spawn } from "child_process";
import fs from "fs";
import os from "os";
import path from "path";

const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname), "../..");
let PORT = 8766;      // (a server that already runs there would be tested instead of this one)
while (await fetch(`http://127.0.0.1:${PORT}/`).then(() => true, () => false)) PORT++;
const URL0 = `http://127.0.0.1:${PORT}`, NAME = "e2e_server_test";
const CHROME = process.env.CHROME || ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome", "/usr/bin/google-chrome",
  "/usr/bin/chromium", "/usr/bin/chromium-browser"].find((p) => fs.existsSync(p));
const PY = fs.existsSync(path.join(ROOT, ".venv/bin/python")) ? path.join(ROOT, ".venv/bin/python") : "python3";
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const fail = (m) => { console.log("FAIL: " + m); cleanup(); process.exit(1); };
let srv, chrome;
function cleanup() {
  srv?.kill(); chrome?.kill();
  for (const n of [NAME, `${NAME}_opt`]) try { fs.rmSync(path.join(ROOT, "designs", n + ".scad"), { force: true }); fs.rmSync(path.join(ROOT, "output", n), { recursive: true, force: true }); } catch {}
}
if (!CHROME) { console.log("skipped: no Chrome (CHROME=/path/to/chrome)"); process.exit(0); }

srv = spawn(PY, [path.join(ROOT, "tools/server.py"), "--port", String(PORT)], { cwd: ROOT, stdio: "ignore", env: { ...process.env, FW_QUICK: "1" } });
for (let i = 0; i < 50; i++) { try { await fetch(URL0 + "/api/info"); break; } catch { await sleep(200); } }
const prof = fs.mkdtempSync(path.join(os.tmpdir(), "fw-e2e-"));
if (await fetch("http://127.0.0.1:9333/json").then(() => true, () => false)) fail("port 9333 is taken: a Chrome of an earlier test still runs");
chrome = spawn(CHROME, ["--headless=new", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--no-first-run",
  "--remote-debugging-port=9333", `--user-data-dir=${prof}`, "about:blank"], { stdio: "ignore" });
let tabs;
for (let i = 0; i < 50; i++) { try { tabs = await (await fetch("http://127.0.0.1:9333/json")).json(); break; } catch { await sleep(200); } }
const page = tabs.find((t) => t.type === "page");
const ws = new WebSocket(page.webSocketDebuggerUrl);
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

// a changed design: wing1000_fin_motor with a longer span (state in local storage, as the designer keeps it)
await cdp("Page.navigate", { url: URL0 + "/" });
await sleep(1500);
await js(`localStorage.setItem("fw-designer", JSON.stringify({ base: "designs/wing1000_fin_motor.scad", name: "${NAME}", title: "server test",
  overrides: { span: "1050" }, blocks: "" })); true`);
await cdp("Page.reload");
await until(`document.querySelector("#srvStatus")?.textContent.startsWith("Connected")`, "connect");
await until(`document.querySelector("#status")?.className === "ok" || document.querySelector("#status")?.className === "warn"`, "first evaluation");
await js(`document.querySelector("#tabs [data-tab=optimise]").click(); document.querySelector("#optHow input[value=server]").click(); true`);
const target = await js(`document.querySelector("#srvTarget").textContent`);
if (!target.includes(NAME)) fail("target " + target);
for (const [m, w] of [["analyse", "reports of"], ["structure", "new design"], ["all", "new design"]]) {
  const t = await js(`document.querySelector('#srvMode input[value=${m}]').click(); document.querySelector("#srvTarget").textContent`);
  if (!t.includes(w)) fail(`mode ${m}: ${t}`);
}
console.log("connected; " + target);
// OpenFOAM: offered when the server has it, a hint how to get it when not; the boxes reach the run's arguments
const foam = (await (await fetch(URL0 + "/api/info")).json()).tools.openfoam;
if (await js(`document.querySelector("#srvCfd").disabled === ${foam} || document.querySelector("#srvFoamHint").hidden !== ${foam}`)) fail("the OpenFOAM option does not fit the server");
const sent = await js(`(async () => { const real = window.fetch, q = (s) => document.querySelector(s); let body; window.fetch = (u, o) => o?.method === "POST" && /jobs$/.test(u) ? (body = o.body, Promise.reject(new Error("test"))) : real(u, o);
  const was = q("#srvCfd").disabled; for (const s of ["#srvCfd", "#srvFilms"]) { q(s).disabled = false; q(s).checked = true; } q("#srvCfdLevel").value = "medium"; q("#srvRun").click();
  for (let i = 0; i < 100 && !body; i++) await new Promise((r) => setTimeout(r, 100));
  window.fetch = real; for (const s of ["#srvCfd", "#srvFilms"]) { q(s).checked = false; q(s).disabled = was; } return body; })()`);
if (!/"--cfd","medium","--films"/.test(sent)) fail("OpenFOAM arguments: " + sent);
console.log(`OpenFOAM option ok (${foam ? "installed" : "not installed here"})`);

// the full run
await js(`document.querySelector("#srvRun").click(); true`);
await until(`!document.querySelector("#srvProgress").hidden && document.querySelectorAll("#srvSteps > div").length > 5`, "progress shown", 30);
await until(`!document.querySelector("#srvResult").hidden`, "result of the run", 400);
const res = await js(`document.querySelector("#srvResult").textContent`);
if (!res.includes(`New design: ${NAME}_opt`)) fail(res + "\n" + (await js(`document.querySelector("#srvLog").textContent`)).slice(-2000));
if (await js(`document.querySelectorAll("#srvFlow li.done").length`) !== 4) fail("stages not done");
for (const [f, what] of [["report/report.html", "Before and after"], ["report/build.html", "1050 mm"]]) {
  const t = await (await fetch(`${URL0}/out/${NAME}_opt/${f}`)).text();
  if (!t.includes(what)) fail(`${f} without "${what}"`);
}
const zr = await fetch(`${URL0}/out/${NAME}_opt/${NAME}_opt_documents.zip`), z = Buffer.from(await zr.arrayBuffer()).toString("latin1");
if (!/attachment/.test(zr.headers.get("content-disposition")) || !z.includes("/report.html") || !z.includes("/build.html") || /\.stl/.test(z)) fail("documents ZIP");
console.log("full run ok: progress, before and after, reports, ZIP");
await js(`document.querySelector("#srvLoad").click(); true`);
await until(`document.querySelector("#dname").value === "${NAME}_opt"`, "new design opened", 60);
if (JSON.parse(await js(`localStorage.getItem("fw-designer")`)).overrides.span !== "1050") fail("the new design lost the span");
console.log("new design opened");
await js(`(async () => { const s = document.querySelector("#srvOpen"); s.append(new Option("${NAME}")); s.value = "${NAME}"; document.querySelector("#srvOpenBtn").click(); })(); true`);
await until(`document.querySelector("#dname").value === "${NAME}"`, "first design opened again", 60);
await until(`["ok", "warn"].includes(document.querySelector("#status").className)`, "evaluation");

// optimiser with apply, then load the result
await js(`document.querySelector("#srvArgs").value = "--rounds 1 --moves sweep --sms 10 --bay any"; document.querySelector("#srvApply").checked = true;
  [...document.querySelectorAll("#srvTasks button")].find((b) => b.textContent === "Optimise (lifting line)").click(); true`);
await until(`/optimize on ${NAME}: (done|failed)/.test(document.querySelector("#srvJob").textContent)`, "optimiser job", 600);
if (!(await js(`document.querySelector("#srvJob").textContent`)).includes("done")) fail(await js(`document.querySelector("#srvLog").textContent`));
await until(`document.querySelector("#srvResult").textContent.includes("The task changed")`, "result offered", 10);
await js(`document.querySelector("#srvLoad").click(); true`);
await until(`document.querySelector("#srvSaved").textContent === "result loaded"`, "result loaded", 60);
const ov = JSON.parse(await js(`localStorage.getItem("fw-designer")`)).overrides;
if (ov.span !== "1050" || ov.sweep === undefined) fail("overrides after loading: " + JSON.stringify(ov));
console.log(`optimiser result loaded: sweep = ${ov.sweep}, span = ${ov.span}`);
console.log("server e2e: ok");
cleanup();
process.exit(0);
