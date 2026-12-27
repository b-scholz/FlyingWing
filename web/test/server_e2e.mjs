// End-to-end test of the designer with the local server: headless Chrome (DevTools protocol) opens the designer
// from tools/server.py, saves a changed design to the repository, runs the build instructions and a short optimiser
// run with "apply", loads the result back and checks the values arrived. Leaves nothing behind (the test design
// and its output folder are removed).
// usage: node test/server_e2e.mjs        (needs Google Chrome / Chromium: CHROME=/path; starts the server on :8766)
import { spawn } from "child_process";
import fs from "fs";
import os from "os";
import path from "path";

const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname), "../..");
const PORT = 8766, URL0 = `http://127.0.0.1:${PORT}`, NAME = "e2e_server_test";
const CHROME = process.env.CHROME || ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome", "/usr/bin/google-chrome",
  "/usr/bin/chromium", "/usr/bin/chromium-browser"].find((p) => fs.existsSync(p));
const PY = fs.existsSync(path.join(ROOT, ".venv/bin/python")) ? path.join(ROOT, ".venv/bin/python") : "python3";
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const fail = (m) => { console.log("FAIL: " + m); cleanup(); process.exit(1); };
let srv, chrome;
function cleanup() {
  try { fs.rmSync(path.join(ROOT, "designs", NAME + ".scad"), { force: true }); fs.rmSync(path.join(ROOT, "output", NAME), { recursive: true, force: true }); } catch {}
  srv?.kill(); chrome?.kill();
}
if (!CHROME) { console.log("skipped: no Chrome (CHROME=/path/to/chrome)"); process.exit(0); }

srv = spawn(PY, [path.join(ROOT, "tools/server.py"), "--port", String(PORT)], { cwd: ROOT, stdio: "ignore" });
for (let i = 0; i < 50; i++) { try { await fetch(URL0 + "/api/info"); break; } catch { await sleep(200); } }
const prof = fs.mkdtempSync(path.join(os.tmpdir(), "fw-e2e-"));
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
  overrides: { span: "1050" }, blocks: "" })); localStorage.setItem("fw-server", "${URL0}"); true`);
await cdp("Page.reload");
await until(`document.querySelector("#srvStatus")?.textContent.startsWith("connected")`, "connect");
await until(`document.querySelector("#status")?.className === "ok" || document.querySelector("#status")?.className === "warn"`, "first evaluation");
const target = await js(`document.querySelector("#srvTarget").textContent`);
if (!target.includes(`${NAME}.scad`)) fail("target " + target);
console.log("connected; runs on " + target);

// build instructions: saves designs/<NAME>.scad, runs make build-guide
await js(`[...document.querySelectorAll("#srvTasks button")].find((b) => b.textContent === "Build instructions").click(); true`);
await until(`/build-guide on ${NAME}: (done|failed)/.test(document.querySelector("#srvJob").textContent)`, "build-guide job");
if (!(await js(`document.querySelector("#srvJob").textContent`)).includes("done")) fail(await js(`document.querySelector("#srvLog").textContent`));
await until(`[...document.querySelectorAll("#srvOut a")].some((a) => a.textContent === "build.md")`, "build.md link", 20);
const md = await (await fetch(`${URL0}/out/${NAME}/report/build.md`)).text();
if (!md.includes("1050 mm")) fail("build.md does not show the changed span");
console.log("build instructions ok (" + md.split("\n").length + " lines)");

// optimiser with apply, then load the result
await js(`document.querySelector("#srvArgs").value = "--rounds 1 --moves sweep --sms 10 --bay any"; document.querySelector("#srvApply").checked = true;
  [...document.querySelectorAll("#srvTasks button")].find((b) => b.textContent === "Optimise (lifting line)").click(); true`);
await until(`/optimize on ${NAME}: (done|failed)/.test(document.querySelector("#srvJob").textContent)`, "optimiser job", 300);
if (!(await js(`document.querySelector("#srvJob").textContent`)).includes("done")) fail(await js(`document.querySelector("#srvLog").textContent`));
await until(`!document.querySelector("#srvResult").hidden`, "result offered", 10);
await js(`document.querySelector("#srvLoad").click(); true`);
await until(`document.querySelector("#srvStatus").textContent === "result loaded"`, "result loaded", 60);
const ov = JSON.parse(await js(`localStorage.getItem("fw-designer")`)).overrides;
if (ov.span !== "1050" || ov.sweep === undefined) fail("overrides after loading: " + JSON.stringify(ov));
console.log(`optimiser result loaded: sweep = ${ov.sweep}, span = ${ov.span}`);
console.log("server e2e: ok");
cleanup();
process.exit(0);
