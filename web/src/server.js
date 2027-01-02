// =====================================================================
//  Full run: drives the local server (tools/server.py, http://localhost:8765) over its JSON / HTTP protocol
// =====================================================================
//  Run saves the design as designs/<name>.scad in the repository and starts tools/pipeline.py there: analyse the configuration,
//  optimise it into a new design, analyse that, check the parts, write the documents. The page shows the progress, then the figures
//  before and after, the reports and the new design. Without a server: how to install and start it (the scripts of setup/).
//  The single tools stay available under "Advanced".
// =====================================================================

import { GENERATED } from "./model.js";

const DEFAULT_SERVER = "http://localhost:8765";        // make serve (tools/server.py)
const isLocal = (host) => ["localhost", "127.0.0.1", "[::1]"].includes(host);
// the page's own server (opened from make serve), else the default; the server answers
// only pages of this computer, so a page from the web (github.io) is never its own server
const hosted = location.protocol.startsWith("http") && !isLocal(location.hostname);
function serverAddress() {
  if (location.protocol.startsWith("http") && !hosted) return location.origin;
  return DEFAULT_SERVER;
}

const TASKS = [
  ["report-txt", "Design report", "the OpenSCAD report (report.txt), as in this browser but from desktop OpenSCAD"],
  ["stl", "STLs", "every printable part with desktop OpenSCAD (output/<name>/stl/)"],
  ["check", "Print checks", "geometry and vase-mode checks of the STLs (builds them first)"],
  ["build-guide", "Build instructions", "build.md: printed and bought parts, cut lengths, slicer settings, assembly, balance"],
  ["report", "Full report", "README.md + HTML (+ PDF): VLM, FEM, aeroelastics, flight checks, propulsion ... (minutes)"],
  ["optimize", "Optimise (lifting line)", "tools/optimize_wing.py: designed airfoils, spanwise load, planform"],
  ["optimize-vlm", "Optimise (VLM)", "tools/optimize_vlm.py: vortex lattice"],
  ["optimize-structure", "Optimise (rods, hinges)", "tools/optimize_structure.py: carbon rods against flutter and strength, hinge stations (apply: writes both)"],
  ["propulsion", "Propulsion", "motor / prop / battery selection (apply: writes the chosen setup)"],
  ["avl", "AVL check", "spiral, Dutch roll and roll from AVL beside the VLM, tip-stall margin (avl.md)"],
  ["xfoil", "XFOIL check", "NeuralFoil polars against XFOIL on the design's own wing and elevon sections (xfoil.md)"],
  ["cfd", "CFD polars", "the whole aircraft in a Navier-Stokes solver (OpenFOAM): polars, neutral point, drag by part (cfd.md; half an hour or so)"],
  ["robustness", "Robustness", "CG, twist, Reynolds number and Ncrit errors (robustness.md)"],
  ["loaded-shape", "Loaded shape", "elastic twist and flexible NP at 1 g, body-freedom flutter (apply: writes elastic_twist, np_flex)"],
  ["sweep-corr", "Sweep correction", "the lifting line's centre / tip sweep effects from the VLM (apply: writes sweep_corr)"],
];
const FLOW = [["Configuration", "analyse the design as it is"], ["Optimisation", "shape, balance, rods, hinges"], ["Analysis", "the new design, vase-mode check"],
  ["Documents", "reports, build instructions"]];
const PYTHON = "https://www.python.org/downloads/";
const minutes = (s) => (s < 90 ? `${Math.max(5, Math.round(s / 5) * 5)} s` : `${Math.round(s / 60)} min`);
const OPT = new Set(["optimize", "optimize-vlm", "optimize-structure", "propulsion", "loaded-shape", "sweep-corr"]);
const DOCS = [["report/report.html", "report"], ["report/build.html", "build instructions"], ["report/build.md", "build.md"],
  ["report/README.md", "README.md"], ["report/fem.html", "FEM"], ["report/aeroelastic.html", "aeroelastics and hinges"], ["report/spars.html", "carbon rods"],
  ["report/flight.html", "flight checks"], ["report/propulsion.html", "propulsion"], ["report/fc.html", "flight controller"],
  ["report/avl.md", "AVL check"], ["report/xfoil.md", "XFOIL check"], ["report/cfd.md", "CFD polars"], ["report/robustness.md", "robustness"], ["report/loaded.md", "loaded shape"],
  ["report/sweep_corr.md", "sweep correction"],
  ["report/report.pdf", "PDF"], ["stl/report.txt", "report.txt"], ["report/vase_check.txt", "vase check"]];

export function initServer(ctx) {
  const { $, el, state } = ctx;
  let base = serverAddress();
  let info = null, current = null, since = 0, pollTimer = null, retry = null;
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
    clearTimeout(retry);
    base = ($("#srvUrl").value.trim() || base).replace(/\/$/, "");
    try {
      info = await api("/api/info");
      if (!info.tasks?.run) { info = null; throw new Error("old"); }
      const t = info.tools;
      status(`Connected to the server at ${base.replace(/^https?:\/\//, "")}${t.node ? "" : " · Node.js is missing: start it with start_server"}`, t.node ? "ok" : "err");
      $("#srvBody").hidden = false; $("#srvSetup").hidden = true; $("#srvConnect").hidden = true;
      for (const id of ["#srvCfd", "#srvCfdLevel", "#srvFilms"]) { $(id).disabled = !t.openfoam; if (!t.openfoam) $(id).checked = false; }
      $("#srvFoamHint").hidden = !!t.openfoam; $("#srvFoamHint").textContent = "OpenFOAM is not installed here. Stop the server and run tools/install_openfoam.py with the Python in .venv (see the README), then start the server again.";
      const sel = $("#srvOpen"); sel.textContent = "";
      for (const n of info.designs) sel.append(el("option", { value: n }, n));
      sel.value = target();
      renderTarget(); flow(); outputs(); listJobs(true);
    } catch (e) {
      info = null; $("#srvBody").hidden = true; $("#srvConnect").hidden = false;
      if (e.message === "old") status("The server that is running is an older version: stop it (Ctrl-C in its window) and start it again.", "err");
      else status(`No server at ${base}.`, quiet ? "" : "err");
      setupHelp();
      if (!hosted) retry = setTimeout(() => ($("#t-server").hidden || $("#t-optimise").hidden ? (retry = null) : connect(true)), 4000);     // (it connects by itself once the server is up)
    }
  }
  // no server: how to install and start it, this computer's system first
  function setupHelp() {
    const box = $("#srvSetup");
    if (box.childElementCount) { box.hidden = false; return; }
    const link = (url, t) => el("a", { href: url, target: "_blank", rel: "noopener" }, t);
    const get = (f, t) => el("button", { class: "primary", onclick: () => ctx.download(f, ctx.setup[f]) }, t || `Download ${f}`);
    const ua = navigator.userAgent, sys = /Windows/.test(ua) ? "Windows" : /Mac/.test(ua) ? "macOS" : "Linux";
    const python = (extra = "") => el("li", {}, "Install Python 3.11 or later, if it is not there: ", link(PYTHON, "python.org/downloads"), extra);
    const how = {
      Windows: [python(" (tick “Add python.exe to PATH”)."), el("li", {}, get("flyingwing_server.bat")),
        el("li", {}, "Double-click the file. If Windows warns about an unknown publisher: “More info”, “Run anyway”. A window opens; leave it open while you work.")],
      macOS: [python("."), el("li", {}, get("flyingwing_server.sh")),
        el("li", {}, "Open the Terminal and run it (leave the window open while you work):", el("pre", {}, "sh ~/Downloads/flyingwing_server.sh"))],
      Linux: [el("li", {}, "Install Python 3.11 or later with its venv module (Debian, Ubuntu):", el("pre", {}, "sudo apt install python3 python3-venv")), el("li", {}, get("flyingwing_server.sh")),
        el("li", {}, "Run it in a terminal (leave it open while you work):", el("pre", {}, "sh ~/Downloads/flyingwing_server.sh"))] };
    const steps = (n) => el("ol", {}, ...how[n]);
    box.append(el("p", {}, "The thorough optimisation needs the PlankCraft server on this computer. It is free, runs only here, and nothing is uploaded. Set it up once:"),
      el("h4", {}, sys), steps(sys),
      el("p", {}, "The script downloads PlankCraft into the folder ", el("code", {}, "FlyingWing"), " of your home folder, sets everything up in there (the first time this takes a few minutes) and opens ",
        el("a", { href: `${DEFAULT_SERVER}/` }, `${DEFAULT_SERVER}/`), hosted ? ". Continue there: a page from the web cannot use the server." : ". This page connects by itself when the server runs."),
      ...(hosted ? [el("p", {}, "Take your design along: ", el("button", { onclick: () => $("#saveBtn").click() }, "Save the design"), ", then “File”, “Open a design…” there.")] : []),
      el("p", {}, "The next time, run the same script again: it only starts the server. If you have the repository already, start ",
        el("code", {}, "start_server.bat"), " (Windows), ", el("code", {}, "start_server.command"), " (macOS) or ", el("code", {}, "start_server.sh"), " (Linux) in its folder."),
      el("p", {}, "The setup also downloads the flow solver OpenFOAM (220 to 400 MB) for polars and films of the turbulent flow. Without it: put ", el("code", {}, "--no-openfoam"), " after the script's name."),
      el("details", {}, el("summary", {}, "Other systems"), ...Object.keys(how).filter((n) => n !== sys).flatMap((n) => [el("h4", {}, n), steps(n)])),
      el("details", {}, el("summary", {}, "It does not connect"), el("ul", {},
        el("li", {}, "Is the server's window still open, without an error in it?"),
        el("li", {}, "Another program uses port 8765: start the script with ", el("code", {}, "--port 8770"), " and open ", el("code", {}, "http://localhost:8770/"), "."),
        el("li", {}, "The newest version: run the script with ", el("code", {}, "--update"), "."))));
    box.hidden = false;
  }
  const mode = () => $("#srvMode input:checked").value;
  function renderTarget() {
    if (!info) { if (!hosted && !retry) connect(true); return; }
    const t = target();
    $("#srvTarget").textContent = mode() === "analyse" ? `reports of ${t}` : `${t} stays as it is; the result is a new design`;
    $("#srvSave").disabled = t === baseName();
  }

  // ---- files and designs
  async function sync() {
    const files = await api("/api/files");
    ctx.replaceFiles(files);
    $("#srvSaved").textContent = `repository files loaded (${Object.keys(files).length})`;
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
        const ours = GENERATED.test(old);
        if (!ours && !confirm(`designs/${t}.scad exists in the repository and was not made by the designer. Overwrite it?`)) throw new Error("not saved");
        await api(`/api/designs/${t}`, { method: "PUT", body: { text, overwrite: true } });
      }
    }
    $("#srvSaved").textContent = `saved designs/${t}.scad`;
    return t;
  }

  // ---- jobs
  async function start(task, args, apply) {
    const t = await save();
    const j = await api("/api/jobs", { method: "POST", body: { design: t, task, args, apply } });
    watch(j.id); listJobs();
  }
  const foam = () => [...($("#srvCfd").checked ? ["--cfd", $("#srvCfdLevel").value] : []), ...($("#srvFilms").checked ? ["--films"] : [])];
  const fullRun = () => start("run", [...{ analyse: ["--no-optimise"], structure: ["--keep-shape"], all: ["--rounds", String(Math.max(1, Math.min(6, +$("#srvRounds").value || 2)))] }[mode()], ...foam()], false);
  const single = (task) => { $("#srvLogBox").open = true;
    return start(task, OPT.has(task) ? ($("#srvArgs").value.trim().match(/"[^"]*"|\S+/g) || []).map((x) => x.replace(/^"|"$/g, "")) : [], OPT.has(task) && $("#srvApply").checked); };
  const guarded = (f) => (...a) => Promise.resolve(f(...a)).catch((e) => status(e.message, "err"));
  function watch(id) {
    current = id; since = 0; $("#srvLog").textContent = ""; $("#srvResult").hidden = true; $("#srvProgress").hidden = true; flow();
    clearTimeout(pollTimer); poll();
  }
  async function poll() {
    if (!current) return;
    const id = current;
    try {
      const j = await api(`/api/jobs/${id}?since=${since}`);
      if (id !== current) return;
      const pre = $("#srvLog"), live = j.state === "running" || j.state === "queued";
      const atEnd = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 20;
      if (j.log.length) { pre.append(j.log.join("\n") + "\n"); since = j.next; }
      if (atEnd) pre.scrollTop = pre.scrollHeight;
      $("#srvJob").textContent = `${j.task} on ${j.design}: ${j.state}${j.rc !== null ? ` (exit ${j.rc})` : ""}`;
      $("#srvCancel").hidden = !live; $("#srvRun").disabled = live;
      if (j.task === "run") progress(j);
      if (live) { pollTimer = setTimeout(poll, 1000); return; }
      listJobs(); outputs();
      if (j.task === "run") result(j);
      else if (j.design_changed) offer(j.design);
    } catch (e) {
      if (id !== current) return;
      status(e.status ? e.message : "The server does not answer: is its window still open?", "err"); pollTimer = setTimeout(poll, 3000);
      if (e.status === 404) { clearTimeout(pollTimer); current = null; $("#srvRun").disabled = false; $("#srvCancel").hidden = true; }     // (the server was started again)
    }
  }
  // the four stages; phases: the run's (pct 0 ... 100 each)
  function flow(phases, state) {
    const box = $("#srvFlow"); box.textContent = ""; box.hidden = !phases && state !== "done";
    const names = { "Current configuration": 0, Optimisation: 1, Analysis: 2, Documents: 3 }, by = {};
    for (const p of phases || []) by[names[p.name]] = p;
    FLOW.map((f, i) => [...f, by[i]]).filter((f) => !phases || f[2]).forEach(([t, d, p], i) => { const run = state === "running" && p?.steps.some((s) => s.state === "running");
      box.append(el("li", { class: state === "done" || p?.pct >= 100 ? "done" : run ? "running" : "" }, el("b", {}, `${i + 1} ${t}`), el("small", {}, run ? `${p.pct} %` : d))); });
  }
  function progress(j) {
    const p = j.progress, live = j.state === "running" || j.state === "queued";
    $("#srvProgress").hidden = !live && j.state === "done";
    flow(p?.phases, j.state);
    const pct = j.state === "done" ? 100 : p?.pct ?? 0;
    $("#srvBar").firstElementChild.style.width = `${pct}%`; $("#srvBar").setAttribute("aria-valuenow", pct);
    $("#srvPct").textContent = `${Math.round(pct)} %`;
    $("#srvNow").textContent = j.state === "queued" ? "waiting for another run to end" : live ? (p?.running || []).join(" · ") || "starting…" : j.state === "cancelled" ? "stopped" : "failed: see the log";
    $("#srvLeft").textContent = live && p ? `about ${minutes(p.left)} left · step ${p.done} of ${p.total}` : "";
    if (p?.phases) { const box = $("#srvSteps"); box.textContent = "";
      const icon = { done: "✓", running: "▸", failed: "✗", skipped: "–", waiting: "·" };
      for (const s of p.phases.flatMap((x) => x.steps)) box.append(el("div", { class: s.state }, `${icon[s.state]} ${s.title}${s.secs ? ` (${s.secs} s)` : ""}`)); }
  }
  const doc = (n, p, label, cls = "btn") => el("a", { class: cls, href: `${base}/out/${n}/${p}`, target: "_blank", rel: "noopener" }, label);
  const picture = (n, f, alt) => el("a", { href: `${base}/out/${n}/report/${f}`, target: "_blank", rel: "noopener" }, el("img", { src: `${base}/out/${n}/report/${f}?${Date.now()}`, alt, loading: "lazy" }));
  const zipLink = (n) => el("a", { class: "btn", href: `${base}/out/${n}/${n}_documents.zip`, download: `${n}_documents.zip` }, "Download all documents (ZIP)");
  function result(j) {
    const box = $("#srvResult"), r = j.result; box.textContent = ""; box.className = "srvcard";
    if (j.state === "cancelled") return;
    box.hidden = false;
    if (j.state !== "done" || !r) { box.classList.add("err"); box.append(el("b", {}, "The run failed."), " The log below says where; a new run starts from the beginning."); $("#srvLogBox").open = true; return; }
    const word = { better: "▲ better", worse: "▼ worse", same: "=", "": "" };
    box.append(el("b", {}, r.new === r.design ? `${r.new}: analysed` : `New design: ${r.new}`), ` (${minutes(r.seconds)})`,
      r.vase === null ? el("div", { class: "worse" }, "⚠ the print check did not run") : r.vase && r.geometry ? el("div", { class: "better" }, "✓ every part prints: vase mode and size checked")
        : el("div", { class: "worse" }, "⚠ the print check has findings: see ", el("a", { href: `${base}/out/${r.new}/report/report.html#8-parts-and-checks`, target: "_blank" }, "Parts and checks"), " in the report"));
    if (r.metrics?.length) box.append(el("table", {}, el("tr", {}, el("th", {}, ""), el("th", { class: "n" }, "before"), el("th", { class: "n" }, "after"), el("th", {}, "")),
      ...r.metrics.map((m) => el("tr", {}, el("td", {}, m.name), el("td", { class: "n" }, m.before ?? "–"), el("td", { class: "n" }, m.after ?? "–"), el("td", { class: m.verdict }, word[m.verdict])))));
    if (r.polars?.length > 1) { const num = (v, d, u = "") => (v === null || v === undefined ? "–" : v.toFixed(d) + u), row = (t, f) => el("tr", {}, el("td", {}, t), ...r.polars.map((p) => el("td", { class: "n" }, f(p))));
      box.append(el("b", {}, "Polars, method by method"), el("table", { id: "srvPolars" }, el("tr", {}, el("th", {}, "trimmed"), ...r.polars.map((p) => el("th", { class: "n" }, p.name))),
        row("best L/D", (p) => `${num(p.ld, 1)} at ${num(p.ld_v, 1)} m/s`), row("least sink", (p) => `${num(p.sink, 2, " m/s")}`), row("static margin", (p) => num(p.sm, 1, " %")), row("elevon trim at the design CL", (p) => num(p.trim, 1, "°"))),
        picture(r.new, "polars.png", "polars of the methods"), el("p", { class: "hint" }, "The lifting line is quick and rough, the vortex lattice is the one to trust for trim and balance. OpenFOAM sees the whole aircraft but gives too much drag at high lift. ", doc(r.new, "report/report.html#4-performance", "What each method can tell", ""))); }
    for (const f of r.films || []) box.append(el("b", {}, `Turbulent flow at ${f.alpha}°`), picture(r.new, f.file, `turbulent flow at ${f.alpha} degrees`));
    if (r.watch?.length) box.append(el("b", {}, "Look at"), el("ul", { id: "srvWatch" }, ...r.watch.map((w) => el("li", {}, w))));
    if (r.missing?.length) box.append(el("p", { class: "hint" }, `Not available: ${r.missing.join(", ")}.`));
    box.append(el("div", { class: "bar" }, ...(r.new === r.design ? [] : [el("button", { class: "primary", id: "srvLoad", onclick: guarded(() => open(r.new)) }, "Open the new design")]),
      doc(r.new, "report/report.html", "Full report"), ...(r.pdf ? [doc(r.new, "report/report.pdf", "PDF")] : []), doc(r.new, "report/build.html", "Build instructions"), zipLink(r.new)),
      el("p", { class: "hint" }, "The STL files: open the new design, then step 3, Print."));
  }
  // a single task wrote into the design file
  function offer(n) {
    const box = $("#srvResult"); box.textContent = ""; box.className = "srvcard"; box.hidden = false;
    box.append(`The task changed designs/${n}.scad. `, el("button", { class: "primary", id: "srvLoad", onclick: guarded(() => open(n).then(() => { box.hidden = true; $("#srvSaved").textContent = "result loaded"; })) }, "Load result"));
  }
  // resume: show the run that is going on, or the last one of this design
  async function listJobs(resume) {
    const box = $("#srvJobs"); box.textContent = "";
    let js = [];
    try { js = await api("/api/jobs"); } catch { return; }
    if (resume && !current) {
      const j = js.find((x) => x.task === "run" && (x.state === "running" || x.state === "queued")) || js.find((x) => x.task === "run" && x.state === "done" && [x.design, x.new].includes(target()));
      if (j) watch(j.id);
    }
    for (const j of js.slice(0, 8)) {
      const age = new Date(j.created * 1000).toLocaleTimeString();
      box.append(el("div", { class: `srvjob ${j.state}` },
        el("a", { href: "#", onclick: (e) => { e.preventDefault(); watch(j.id); } }, `${age} ${j.task} · ${j.design}`),
        ` ${j.state}${j.ended && j.started ? ` (${Math.round(j.ended - j.started)} s)` : ""}`));
    }
  }
  async function outputs() {
    let list = [], files = [];
    const t = target();
    try { list = await api("/api/designs"); files = await api(`/api/outputs/${t}`); } catch { return; }
    const box = $("#srvOut"); box.textContent = "";
    const rows = list.filter((d) => d.outputs.report || d.outputs.build_html);
    if (!rows.length) box.append(el("span", { class: "hint" }, "none yet"));
    else box.append(el("table", {}, ...rows.map((d) => el("tr", {}, el("td", {}, d.name),
      el("td", {}, ...[d.outputs.report && doc(d.name, "report/report.html", "report", ""), d.outputs.pdf && doc(d.name, "report/report.pdf", "PDF", ""), d.outputs.build_html && doc(d.name, "report/build.html", "build", ""),
        d.outputs.documents && el("a", { href: `${base}/out/${d.name}/${d.name}_documents.zip`, download: `${d.name}_documents.zip` }, "ZIP")].filter(Boolean).flatMap((a, i) => (i ? [" · ", a] : [a]))),
      el("td", {}, el("a", { href: "#", onclick: (e) => { e.preventDefault(); guarded(open)(d.name); } }, "open"))))));
    const have = new Set(files.map((f) => f.path)), links = DOCS.filter(([p]) => have.has(p)).map(([p, label]) => doc(t, p, label, ""));
    if (links.length) box.append(el("details", { class: "srvlinks" }, el("summary", {}, `All documents of ${t}`), ...links.flatMap((a, i) => (i ? [" · ", a] : [a]))));
  }

  // ---- UI
  $("#srvUrl").value = base;
  $("#srvUrl").onchange = () => connect(false);
  $("#srvConnect").onclick = () => connect(false);
  $("#srvRun").onclick = guarded(fullRun);
  $("#srvMode").onchange = renderTarget;
  $("#srvSync").onclick = guarded(sync);
  $("#srvOpenBtn").onclick = guarded(() => open($("#srvOpen").value));
  $("#srvSave").onclick = guarded(() => save().then(() => outputs()));
  $("#srvCancel").onclick = guarded(() => current && api(`/api/jobs/${current}/cancel`, { method: "POST", body: {} }).then(poll));
  const tb = $("#srvTasks");
  for (const [task, label, title] of TASKS) tb.append(el("button", { title, onclick: guarded(() => single(task)) }, label));
  if (hosted) { status(""); setupHelp(); $("#srvConnect").hidden = true; } else connect(true);      // (no request to this computer from a web page unasked)
  return { renderTarget, connected: () => !!info };
}
