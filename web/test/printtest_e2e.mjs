// =====================================================================
//  The print-test page in headless Chrome: dist/printtest.html from disk (file://)
// =====================================================================
//  Every download button gives its file (binary STL with its triangle count, the zip, the sheets), the calculator
//  returns the constants a set of ideal readings was made from, the page fits a phone's width, no script errors.
//  usage: node test/printtest_e2e.mjs [screenshot-dir]   (after node printtest.mjs; CHROME=/path/to/chrome)
// =====================================================================
import { spawn } from "child_process";
import fs from "fs";
import os from "os";
import path from "path";

const HERE = path.dirname(new URL(import.meta.url).pathname), DIST = path.resolve(HERE, "../dist/printtest.html");
const CHROME = process.env.CHROME || ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome", "/usr/bin/google-chrome",
  "/usr/bin/chromium", "/usr/bin/chromium-browser"].find((p) => fs.existsSync(p));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
if (!CHROME) { console.log("skipped: no Chrome (CHROME=/path/to/chrome)"); process.exit(0); }
const prof = fs.mkdtempSync(path.join(os.tmpdir(), "fw-pt-"));
if (await fetch("http://127.0.0.1:9337/json").then(() => true, () => false)) { console.log("printtest e2e: FAIL port 9337 is taken: a Chrome of an earlier test still runs"); process.exit(1); }
const chrome = spawn(CHROME, ["--headless=new", "--no-first-run", "--remote-debugging-port=9337", `--user-data-dir=${prof}`, "about:blank"], { stdio: "ignore" });
let bad = 0;
const check = (ok, what) => { console.log(`${ok ? "ok  " : "FAIL"} ${what}`); if (!ok) bad++; };
try {
  let tabs;
  for (let i = 0; i < 60 && !tabs; i++) { try { tabs = await (await fetch("http://127.0.0.1:9337/json")).json(); } catch { await sleep(200); } }
  const ws = new WebSocket(tabs.find((t) => t.type === "page").webSocketDebuggerUrl);
  await new Promise((r) => (ws.onopen = r));
  let seq = 0; const pending = new Map(), errors = [];
  ws.onmessage = (m) => { const d = JSON.parse(m.data); if (d.method === "Runtime.exceptionThrown") errors.push(d.params.exceptionDetails.exception?.description); pending.get(d.id)?.(d); pending.delete(d.id); };
  const cdp = (method, params = {}) => new Promise((r) => { const id = ++seq; pending.set(id, r); ws.send(JSON.stringify({ id, method, params })); });
  const js = async (expression) => { const r = await cdp("Runtime.evaluate", { expression, awaitPromise: true, returnByValue: true });
    if (r.result.exceptionDetails) throw new Error(r.result.exceptionDetails.exception?.description); return r.result.result.value; };
  await cdp("Runtime.enable"); await cdp("Page.enable");
  await cdp("Emulation.setDeviceMetricsOverride", { width: 1200, height: 900, deviceScaleFactor: 1, mobile: false });
  await cdp("Page.navigate", { url: "file://" + DIST });
  for (let i = 0; i < 40 && !(await js("!!document.querySelector('#constants tr')")); i++) await sleep(100);
  // downloads: caught at the anchor's click
  const got = await js(`(async () => {
    const out = [], blobs = []; const mk = URL.createObjectURL; URL.createObjectURL = (b) => { blobs.push(b); return mk.call(URL, b); };
    HTMLAnchorElement.prototype.click = function () { out.push([this.download, blobs.at(-1)]); };
    for (const b of document.querySelectorAll("button[data-file], button[data-zip], button[data-csv]")) b.click();
    return Promise.all(out.map(async ([n, b]) => { const u = await b.arrayBuffer(), v = new DataView(u);
      return { n, size: u.byteLength, tris: n.endsWith(".stl") ? v.getUint32(80, true) : 0, sig: v.getUint32(0, true) }; })); })()`);
  const stl = got.filter((g) => g.n.endsWith(".stl"));
  check(stl.length === 20 && stl.every((g) => g.size === 84 + 50 * g.tris && g.tris > 10), `${stl.length} STL downloads, all whole binary STLs`);
  check(["test_tower.stl", "test_beam_l60.stl", "test_beam_l160.stl", "rig_root.stl", "rig_bar.stl"].every((n) => stl.some((g) => g.n === n)), "tower, tubes and fittings are there");
  const z = got.find((g) => g.n.endsWith(".zip"));
  check(z && z.sig === 0x04034b50 && z.size > stl.reduce((a, g) => a + g.size, 0), "zip of everything");
  check(got.some((g) => g.n === "measurements.csv" && g.size > 1000), "measurements.csv");
  // calculator: readings made from E 1100, G 400, st_z 7, tau 6 (as tests/python/test_material.py)
  const r = await js(`(() => {
    const G0 = 9.81e-3, r = 8, t = 0.45, I = Math.PI*r**3*t, J = 2*I, A = 2*Math.PI*r*t;
    const mk = (L, F) => { const f = F*G0, l = L + 4, d = f*((l**3 - 64)/(3*1100*I) + L/(200*A) + 2e-6*l*l), y = 100*Math.tan(f*100*(L/(400*J) + 2e-5)); return [d, d, d - y, d + y]; };
    const arm = () => { let lo = 0, hi = 5000; for (let i = 0; i < 60; i++) { const F = (lo + hi)/2, u = ((F + 30)*G0*64*r/I/7)**2 + (F*G0*100/(2*Math.PI*r*r*t)/6)**2; if (u < 1) lo = F; else hi = F; } return lo; };
    const set = (tr, v) => { const f = tr.querySelectorAll("input"); v.forEach((x, i) => { if (x !== null) { f[i].value = x; f[i].dispatchEvent(new Event("input")); } }); };
    const R = document.querySelectorAll("#beam tbody tr");
    set(R[0], [60, .45, 30, 300, ...mk(60, 300), arm()]); set(R[2], [160, .45, 30, 150, ...mk(160, 150), 7*I/r/164/G0 - 30]);
    return [...document.querySelectorAll("#constants tr")].map((x) => x.children[1].textContent).join("|") + "#" + document.querySelector("#notes").textContent + "#" + document.querySelector("#dlMat").disabled; })()`);
  check(r === "1100 MPa|400 MPa|7.0 MPa|6.0 MPa##false", `calculator: ${r}`);
  check((await js("[...document.images].every(i => i.src.startsWith('data:')) && document.images.length")) >= 7, "figures embedded");
  check(await js("[...document.querySelectorAll('nav a')].every(a => document.getElementById(decodeURIComponent(a.hash.slice(1))))"), "contents links lead somewhere");
  const shot = async (name) => { if (!process.argv[2]) return; const s = await cdp("Page.captureScreenshot"); fs.writeFileSync(path.join(process.argv[2], name), Buffer.from(s.result.data, "base64")); };
  await shot("top.png");
  await js("document.documentElement.style.scrollBehavior='auto'; document.querySelector('img[alt^=\"The bending-shear\"]').scrollIntoView()"); await sleep(300); await shot("rig.png");
  await js("document.querySelector('#calculator').scrollIntoView()"); await sleep(200); await shot("calc.png");
  await cdp("Emulation.setDeviceMetricsOverride", { width: 390, height: 800, deviceScaleFactor: 1, mobile: true }); await sleep(300);
  check(await js("document.documentElement.scrollWidth <= innerWidth"), "fits a phone's width"); await shot("phone.png");
  check(!errors.length, `no script errors ${errors.join("; ")}`);
} catch (e) { check(false, String(e.stack || e)); }
chrome.kill();
console.log(bad ? `print-test page: ${bad} FAILED` : "print-test page: ok");
process.exit(bad ? 1 : 0);
