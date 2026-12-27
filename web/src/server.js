// =====================================================================
//  Local server panel: drives tools/server.py (make serve) over its JSON / HTTP protocol
// =====================================================================
//  The design is saved as designs/<name>.scad in the repository (the file the web designer generates, or the
//  repository design itself when nothing is changed), then the server runs reports, STLs, checks, optimisers,
//  propulsion and the build instructions on it; their outputs open from the server (output/<name>/...).
//  An optimiser run with "apply" writes its result into the design file: "Load result" brings it back here.
// =====================================================================

const DEFAULT_SERVER = "http://localhost:8765";        // make serve (tools/server.py)
const isLocal = (host) => ["localhost", "127.0.0.1", "[::1]"].includes(host);
// the page's own server (opened from make serve), else the address used last, else the default; the server answers
// only pages of this computer, so a page from the web (github.io) is never its own server
const hosted = location.protocol.startsWith("http") && !isLocal(location.hostname);
function serverAddress() {
  if (location.protocol.startsWith("http") && !hosted) return location.origin;
  const s = localStorage.getItem("fw-server");
  try { return s && isLocal(new URL(s).hostname) && s !== "http://127.0.0.1:8765" ? s : DEFAULT_SERVER; } catch { return DEFAULT_SERVER; }
}

const TASKS = [
  ["report-txt", "Design report", "the OpenSCAD report (report.txt), as in this browser but from desktop OpenSCAD"],
  ["stl", "STLs", "every printable part with desktop OpenSCAD (output/<name>/stl/)"],
  ["check", "Print checks", "geometry and vase-mode checks of the STLs (builds them first)"],
  ["build-guide", "Build instructions", "build.md: printed and bought parts, cut lengths, slicer settings, assembly, balance"],
  ["report", "Full report", "README.md + HTML (+ PDF): VLM, FEM, aeroelastics, flight checks, propulsion ... (minutes)"],
  ["optimize", "Optimise (lifting line)", "tools/optimize_wing.py: designed airfoils, spanwise load, planform"],
  ["optimize-vlm", "Optimise (VLM)", "tools/optimize_vlm.py: vortex lattice"],
  ["propulsion", "Propulsion", "motor / prop / battery selection (apply: writes the chosen setup)"],
  ["avl", "AVL check", "spiral, Dutch roll and roll from AVL beside the VLM, tip-stall margin (avl.md)"],
  ["xfoil", "XFOIL check", "NeuralFoil polars against XFOIL on the design's own wing and elevon sections (xfoil.md)"],
  ["robustness", "Robustness", "CG, twist, Reynolds number and Ncrit errors (robustness.md)"],
  ["loaded-shape", "Loaded shape", "elastic twist and flexible NP at 1 g, body-freedom flutter (apply: writes elastic_twist, np_flex)"],
  ["sweep-corr", "Sweep correction", "the lifting line's centre / tip sweep effects from the VLM (apply: writes sweep_corr)"],
];
const OPT = new Set(["optimize", "optimize-vlm", "propulsion", "loaded-shape", "sweep-corr"]);
const DOCS = [["report/report.html", "report"], ["report/build.html", "build instructions"], ["report/build.md", "build.md"],
  ["report/README.md", "README.md"], ["report/fem.html", "FEM"], ["report/aeroelastic.html", "aeroelastics"],
  ["report/flight.html", "flight checks"], ["report/propulsion.html", "propulsion"], ["report/fc.html", "flight controller"],
  ["report/avl.md", "AVL check"], ["report/xfoil.md", "XFOIL check"], ["report/robustness.md", "robustness"], ["report/loaded.md", "loaded shape"],
  ["report/sweep_corr.md", "sweep correction"],
  ["report/report.pdf", "PDF"], ["stl/report.txt", "report.txt"], ["report/vase_check.txt", "vase check"]];

export function initServer(ctx) {
  const { $, el, state } = ctx;
  let base = serverAddress();
  let info = null, current = null, since = 0, pollTimer = null;
  const api = async (path, opts = {}) => {
    const r = await fetch(base + path, { ...opts, headers: { "Content-Type": "application/json", ...(opts.headers || {}) },
      body: opts.body !== undefined ? JSON.stringify(opts.body) : undefined });
    const t = await r.text();
    let j; try { j = JSON.parse(t); } catch { j = { error: t }; }
    if (!r.ok) { const e = new Error(j.error || r.statusText); e.status = r.status; throw e; }
    return j;
  };
  // the design the jobs run on: the repository design itself (nothing changed, same name) or the generated one
  const baseName = () => state.base.replace(/^designs\/|\.scad$/g, "");
  const target = () => (Object.keys(state.overrides).length === 0 && !state.blocks ? baseName() : state.name);

  function status(t, cls) { const s = $("#srvStatus"); s.textContent = t; s.className = cls || ""; }

  async function connect(quiet) {
    base = $("#srvUrl").value.trim().replace(/\/$/, "") || base;
    localStorage.setItem("fw-server", base);
    try {
      info = await api("/api/info");
      const t = info.tools;
      status(`connected · OpenSCAD ${t.openscad ? "✓" : "✗"} · Node ${t.node ? "✓" : "✗"} · Python ${t.python}`, "ok");
      $("#srvBody").hidden = false;
      const sel = $("#srvOpen"); sel.textContent = "";
      for (const n of info.designs) sel.append(el("option", { value: n }, n));
      sel.value = target();
      renderTarget(); listJobs(); outputs();
    } catch (e) {
      info = null; $("#srvBody").hidden = true;
      if (hosted) return hostedHint("err");
      status(quiet ? "not running (start_server)" : `no server at ${base}: ${e.message} - start it with start_server.bat, .command or .sh (README)`, quiet ? "" : "err");
    }
  }
  // the page from the web: the server refuses it; the way there is the page the server itself delivers
  function hostedHint(cls) {
    status("", cls);
    $("#srvStatus").append("the server answers only pages opened on this computer: start it with ", el("code", {}, "start_server"), ", then open ", el("a", { href: `${base}/` }, `${base}/`));
  }
  function renderTarget() {
    const t = target(), derived = t !== baseName();
    $("#srvTarget").textContent = derived ? `designs/${t}.scad (generated from ${baseName()} + ${Object.keys(state.overrides).length} changed values)`
      : `designs/${t}.scad (the repository design, unchanged)`;
    $("#srvSave").disabled = !derived;
  }

  // ---- files and designs
  async function sync() {
    const files = await api("/api/files");
    ctx.replaceFiles(files);
    status(`repository files loaded (${Object.keys(files).length})`, "ok");
  }
  async function open(n) {
    await sync();
    const d = await api(`/api/designs/${encodeURIComponent(n)}`);
    ctx.openDesign(n, d.text);
    renderTarget(); outputs();
  }
  async function save() {
    const t = target();
    if (t === baseName()) return t;
    if (!/^[A-Za-z0-9][A-Za-z0-9_-]*$/.test(t)) throw new Error("design name: letters, digits, _ and -");
    const text = ctx.designText();
    try {
      await api(`/api/designs/${t}`, { method: "PUT", body: { text } });
    } catch (e) {
      if (e.status !== 409) throw e;
      const old = (await api(`/api/designs/${t}`)).text;
      if (old !== text) {
        const ours = old.includes("Generated by the FlyingWing web designer");
        if (!ours && !confirm(`designs/${t}.scad exists in the repository and was not made by the designer. Overwrite it?`)) throw new Error("not saved");
        await api(`/api/designs/${t}`, { method: "PUT", body: { text, overwrite: true } });
      }
    }
    $("#srvSaved").textContent = `saved designs/${t}.scad`;
    return t;
  }

  // ---- jobs
  async function run(task) {
    try {
      const t = await save();
      const args = OPT.has(task) ? ($("#srvArgs").value.trim().match(/"[^"]*"|\S+/g) || []).map((x) => x.replace(/^"|"$/g, "")) : [];
      const j = await api("/api/jobs", { method: "POST", body: { design: t, task, args, apply: OPT.has(task) && $("#srvApply").checked } });
      watch(j.id);
      listJobs();
    } catch (e) { status(e.message, "err"); }
  }
  function watch(id) {
    current = id; since = 0; $("#srvLog").textContent = ""; $("#srvResult").hidden = true;
    clearTimeout(pollTimer); poll();
  }
  async function poll() {
    if (!current) return;
    try {
      const j = await api(`/api/jobs/${current}?since=${since}`);
      const pre = $("#srvLog");
      const atEnd = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 20;
      if (j.log.length) { pre.textContent += j.log.join("\n") + "\n"; since = j.next; }
      if (atEnd) pre.scrollTop = pre.scrollHeight;
      $("#srvJob").textContent = `${j.task} on ${j.design}: ${j.state}${j.rc !== null ? ` (exit ${j.rc})` : ""}`;
      $("#srvCancel").disabled = !(j.state === "running" || j.state === "queued");
      if (j.state === "running" || j.state === "queued") { pollTimer = setTimeout(poll, 1000); return; }
      listJobs(); outputs();
      if (j.design_changed) {
        $("#srvResult").hidden = false;
        $("#srvResult").dataset.design = j.design;
      }
    } catch (e) { status(e.message, "err"); pollTimer = setTimeout(poll, 3000); }
  }
  async function listJobs() {
    const box = $("#srvJobs"); box.textContent = "";
    let js = [];
    try { js = await api("/api/jobs"); } catch { return; }
    for (const j of js.slice(0, 8)) {
      const age = new Date(j.created * 1000).toLocaleTimeString();
      box.append(el("div", { class: `srvjob ${j.state}` },
        el("a", { href: "#", onclick: (e) => { e.preventDefault(); watch(j.id); } }, `${age} ${j.task} · ${j.design}`),
        ` ${j.state}${j.ended && j.started ? ` (${Math.round(j.ended - j.started)} s)` : ""}`));
    }
  }
  async function outputs() {
    const box = $("#srvOut"); box.textContent = "";
    const t = target();
    let files = [];
    try { files = await api(`/api/outputs/${t}`); } catch { return; }
    const have = new Set(files.map((f) => f.path));
    const links = DOCS.filter(([p]) => have.has(p)).map(([p, label]) => el("a", { href: `${base}/out/${t}/${p}`, target: "_blank" }, label));
    const stls = files.filter((f) => f.path.startsWith("stl/") && f.path.endsWith(".stl"));
    if (!links.length && !stls.length) { box.append(el("span", { class: "hint" }, `nothing in output/${t}/ yet`)); return; }
    box.append(el("div", { class: "srvlinks" }, ...links.flatMap((a, i) => (i ? [" · ", a] : [a]))));
    if (stls.length)
      box.append(el("details", {}, el("summary", {}, `${stls.length} STLs in output/${t}/stl/`),
        ...stls.map((f) => el("div", {}, el("a", { href: `${base}/out/${t}/${f.path}`, download: f.path.slice(4) }, f.path.slice(4)),
          ` ${(f.size / 1e6).toFixed(1)} MB`))));
  }

  // ---- UI
  $("#srvUrl").value = base;
  $("#srvConnect").onclick = () => connect(false);
  $("#srvSync").onclick = () => sync().catch((e) => status(e.message, "err"));
  $("#srvOpenBtn").onclick = () => open($("#srvOpen").value).catch((e) => status(e.message, "err"));
  $("#srvSave").onclick = () => save().then(() => outputs()).catch((e) => status(e.message, "err"));
  $("#srvCancel").onclick = () => current && api(`/api/jobs/${current}/cancel`, { method: "POST", body: {} }).then(poll);
  $("#srvLoad").onclick = () => open($("#srvResult").dataset.design).then(() => { $("#srvResult").hidden = true; status("result loaded", "ok"); })
    .catch((e) => status(e.message, "err"));
  const tb = $("#srvTasks");
  for (const [task, label, title] of TASKS) tb.append(el("button", { title, onclick: () => run(task) }, label));
  if (hosted) hostedHint(""); else connect(true);      // (no request to this computer from a web page unasked)
  return { renderTarget, connected: () => !!info };
}
