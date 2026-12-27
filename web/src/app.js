// =====================================================================
//  FlyingWing designer - the browser application
// =====================================================================
//  State: a base design (designs/*.scad) + overrides {parameter: OpenSCAD expression}. Every edit
//  regenerates the design file (model.js) and re-runs it in the engine worker (JS OpenSCAD engine):
//  report, key figures, checks and the 3D preview. The optimiser runs candidate designs in a pool of
//  engine workers. The STL export evaluates each part to CSG in the engine and renders it with
//  OpenSCAD compiled to WebAssembly (Manifold) in a pool of STL workers.
// =====================================================================
import { ENGINE_SRC, STL_SRC, FILES, BUILD_INFO } from "virtual:bundle";
import { Viewer, snapshot } from "./viewer.js";
import { Pool } from "./pool.js";
import { designParams, designChain, airfoilCatalog, parseAirfoils, airfoilsExpr, generateDesign, importDesign, currentNames } from "./model.js";
import { DEFAULTS as OPT_DEFAULTS, snippet, interpret, feasible, optimize, stateOverrides } from "./optimizer.js";
import { zip } from "./zip.js";
import REPORT_SCAD from "../../tools/report_data.scad";
import { reportData, performance as flightPerformance, reportMarkdown } from "./report_data.js";
import { reportCharts } from "./report_charts.js";
import { reportHtml, reportPdf } from "./report_doc.js";
import { openWizard } from "./wizard.js";
import { initServer } from "./server.js";

const $ = (s) => document.querySelector(s);
const el = (tag, attrs = {}, ...kids) => {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === "class") e.className = v;
    else if (k.startsWith("on")) e.addEventListener(k.slice(2), v);
    else if (k === "html") e.innerHTML = v;
    else if (v !== undefined && v !== null && v !== false) e.setAttribute(k, v === true ? "" : v);
  }
  for (const c of kids.flat()) if (c !== null && c !== undefined) e.append(c instanceof Node ? c : document.createTextNode(String(c)));
  return e;
};
const fmt = (v, d = 3) => (typeof v === "number" ? (Math.abs(v) >= 1000 ? v.toFixed(0) : +v.toPrecision(d + 1) + "") : v === undefined ? "–" : String(v));
const download = (name, data, type = "text/plain") => {
  const url = URL.createObjectURL(data instanceof Blob ? data : new Blob([data], { type }));
  const a = el("a", { href: url, download: name });
  document.body.append(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 5000);
};

const WORK_PATH = "designs/_web.scad";
const CORES = Math.max(2, navigator.hardwareConcurrency || 4);
const REPORT_FAIL = /TOO [A-Z]+|DOES NOT FIT|TOUCHES|OVERLAPS|UNSTABLE|\bFAIL/;
const REPORT_WARN = /OUTSIDE/;
const HIDDEN = new Set(["part", "side"]);      // set by the viewer
// the parameter panel shows these first; every parameter (these too) is in its group under "All parameters"
const ESSENTIALS = [
  ["Configuration", ["span", "wing_sections", "mid_count", "motor", "fin", "winglet", "servo_place", "elevon_root", "flaperon", "bed"]],
  ["Aerodynamics", ["airfoils", "sweep", "washout", "prandtl_twist_k", "target_sm"]],
  ["Weight & balance", ["motor_mass", "battery_cells", "battery_mass", "battery_size", "battery_pos"]],
];

const SUMMARY = [
  ["Geometry", [["span", "Span", "mm"], ["AREA", "Wing area", "dm²", (v) => v / 1e4], ["AR", "Aspect ratio"], ["MAC", "Mean aero chord", "mm"],
                ["sweep", "Sweep (c/4)", "°"], ["washout", "Washout", "°"]]],
  ["Mass", [["M_EMPTY", "Empty mass", "g"], ["AUW", "All-up weight", "g"], ["@load", "Wing loading", "g/dm²"]]],
  ["Performance", [["V_CRUISE", "Speed at design CL", "m/s"], ["cl_design", "Design CL"], ["LD_TGT", "Trimmed L/D (target SM)"],
                   ["LD_BUILT", "Trimmed L/D (as built)"], ["LL_E", "Span efficiency e"], ["CL_STALL", "Stall CL (first strip)"],
                   ["ETA_STALL", "Stall station η"]]],
  ["Stability", [["NP", "Neutral point X", "mm"], ["target_sm", "Target static margin", "%"], ["CG_TGT", "CG for target", "mm"],
                 ["CG_BUILT", "CG as built", "mm"], ["SM_BUILT", "Static margin as built", "%"], ["DE_TRIM", "Elevon trim (target)", "°"],
                 ["DE_BUILT", "Elevon trim (built)", "°"], ["ST_CNB", "Cn_β (yaw)", "/rad"], ["ST_CLB", "Cl_β (roll)", "/rad"]]],
];
const SUMMARY_NAMES = SUMMARY.flatMap(([, rows]) => rows.map((r) => r[0])).filter((n) => !n.startsWith("@"));

// ---------------------------------------------------------------- state
const designs = Object.keys(FILES).filter((p) => p.startsWith("designs/") && !p.startsWith("designs/_")).sort();
const catalog = airfoilCatalog(FILES);
const saved = JSON.parse(currentNames(FILES, localStorage.getItem("fw-designer") || "null"));
const state = {
  base: saved?.base && FILES[saved.base] ? saved.base : designs.includes("designs/wing1000_fin_winglet.scad") ? "designs/wing1000_fin_winglet.scad" : designs[0],
  name: saved?.name || "my_wing",
  title: saved?.title || "",
  overrides: saved?.overrides || {},
  blocks: saved?.blocks || "",          // generated blocks of an imported design (designed airfoils), kept verbatim
  view: saved?.view || "assembly",
  side: saved?.side || "left",
  opt: { ...OPT_DEFAULTS, ...(saved?.opt || {}) },
  optExtra: saved?.optExtra || {},
  params: [], chain: [],
  last: null,            // last engine result
  parts: [],
  stls: new Map(),       // name -> ArrayBuffer
};
function persist() {
  localStorage.setItem("fw-designer", JSON.stringify({ base: state.base, name: state.name, title: state.title, overrides: state.overrides, blocks: state.blocks,
    view: state.view, side: state.side, opt: state.opt, optExtra: state.optExtra }));
}
function designText(extra = {}) {
  return generateDesign({ name: state.name, base: state.base, title: state.title, overrides: { ...state.overrides, ...extra },
    params: state.params, files: FILES, catalog, blocks: state.blocks });
}

// the repository's current files (from the local server): engine sources, designs, catalog; workers restarted
function replaceFiles(nf) {
  for (const k of Object.keys(FILES)) if (!(k in nf)) delete FILES[k];
  Object.assign(FILES, nf);
  const cat = airfoilCatalog(FILES);
  for (const k of Object.keys(catalog)) delete catalog[k];
  Object.assign(catalog, cat);
  designs.splice(0, designs.length, ...Object.keys(FILES).filter((p) => p.startsWith("designs/") && !p.startsWith("designs/_")).sort());
  preview.terminate(); preview = new Pool(ENGINE_SRC, 1, initFiles);
  repPool?.terminate(); repPool = null; repDoc = null;
  optPool?.terminate(); optPool = null;
  if (!FILES[state.base]) state.base = designs[0];
  loadBase(); renderParams(); renderOpt(); state.keepView = true; scheduleEval(0);
}
// a design file from the repository: one made by the designer comes back as base + changed values (+ its generated
// blocks); any other is the base itself, unchanged
function openDesign(name, text) {
  if (text.includes("Generated by the FlyingWing web designer")) {
    const r = importDesign(FILES, `designs/${name}.scad`, text);
    state.base = r.base; state.overrides = r.overrides; state.blocks = r.blocks || "";
    const t = text.match(/\/\/\s*Design "[^"]+":\s*(.*)/);
    if (t) state.title = t[1].trim();
  } else {
    state.base = `designs/${name}.scad`; state.overrides = {}; state.blocks = "";
  }
  state.name = name; $("#dname").value = name; $("#dtitle").value = state.title;
  persist(); loadBase();
  for (const p of state.params) if (state.overrides[p.name]?.trim() === p.expr.trim()) delete state.overrides[p.name];
  for (const n of ["part", "side"]) delete state.overrides[n];
  renderParams(); renderOpt(); state.keepView = false; scheduleEval(0);
}

// ---------------------------------------------------------------- workers
const initFiles = (w) => w.postMessage({ type: "init", files: FILES });
let preview = new Pool(ENGINE_SRC, 1, initFiles);
let optPool = null;
let stlPool = null;

// ---------------------------------------------------------------- viewer
const viewer = new Viewer($("#viewer"));

// ---------------------------------------------------------------- parameters panel
function loadBase() {
  const r = designParams(FILES, state.base);
  state.params = r.params; state.chain = r.chain;
  $("#baseInfo").textContent = `from ${state.base.replace(/^designs\/|\.scad$/g, "")}`;
}
function effective(p) { return state.overrides[p.name] ?? p.expr; }
function kindOf(p) {
  const v = effective(p).trim();
  if (p.name === "airfoils") return "airfoils";
  if (/^(true|false)$/.test(v)) return "bool";
  if (p.options && !/^\s*-?[\d.]+\s*:/.test(p.options) && /^".*"$|^[A-Za-z_]\w*$/.test(v)) return "select";
  if (/^-?(\d+\.?\d*|\.\d+)(e[-+]?\d+)?$/i.test(v)) return "number";
  return v.includes("\n") || v.length > 60 ? "textarea" : "expr";
}
function setOverride(name, text) {
  const p = state.params.find((q) => q.name === name);
  if (p && text.trim() === p.expr.trim()) delete state.overrides[name];
  else state.overrides[name] = text;
  persist();
  renderParamRow(name);
  $("#pcount").textContent = `${Object.keys(state.overrides).length} changed`;
  scheduleEval();
}
function renderParams() {
  const list = $("#plist");
  list.textContent = "";
  const filt = $("#pfilter").value.trim().toLowerCase();
  const changedOnly = $("#pchanged").checked;
  const byName = new Map(state.params.map((p) => [p.name, p]));
  const groups = new Map();
  for (const p of state.params) {
    if (HIDDEN.has(p.name)) continue;
    if (changedOnly && state.overrides[p.name] === undefined) continue;
    if (filt && !(p.name.toLowerCase().includes(filt) || (p.doc + " " + p.above).toLowerCase().includes(filt) || p.group.toLowerCase().includes(filt))) continue;
    if (!groups.has(p.group)) groups.set(p.group, []);
    groups.get(p.group).push(p);
  }
  const open = new Set(JSON.parse(localStorage.getItem("fw-open-groups") || '["Configuration","Aerodynamics","Weight & balance"]'));
  const group = (g, ps, forceOpen) => {
    const n = ps.filter((p) => state.overrides[p.name] !== undefined).length;
    const det = el("details", { class: "pgroup", open: open.has(g) || forceOpen },
      el("summary", {}, g, n ? el("span", { class: "badge" }, n) : null));
    det.addEventListener("toggle", () => {
      det.open ? open.add(g) : open.delete(g);
      localStorage.setItem("fw-open-groups", JSON.stringify([...open]));
    });
    for (const p of ps) det.append(el("div", { class: "prow", "data-p": p.name }));
    return det;
  };
  if (filt || changedOnly) {
    // search / changed: the matching parameters in their groups
    for (const [g, ps] of groups) list.append(group(g, ps, true));
  } else {
    for (const [g, names] of ESSENTIALS) {
      const ps = names.map((n) => byName.get(n)).filter(Boolean);
      if (ps.length) list.append(group(g, ps, false));
    }
    const all = [...groups.values()].flat().length;
    const adv = el("details", { class: "pall", open: open.has("@all") },
      el("summary", {}, `All parameters by group (${all})`));
    adv.addEventListener("toggle", () => {
      adv.open ? open.add("@all") : open.delete("@all");
      localStorage.setItem("fw-open-groups", JSON.stringify([...open]));
    });
    for (const [g, ps] of groups) adv.append(group(g, ps, false));
    list.append(adv);
  }
  for (const p of state.params) renderParamRow(p.name);
  $("#pcount").textContent = `${Object.keys(state.overrides).length} changed`;
}
function renderParamRow(name) {
  const p = state.params.find((q) => q.name === name);
  if (p) for (const row of document.querySelectorAll(`.prow[data-p="${CSS.escape(name)}"]`)) renderRow(row, p);
}
function renderRow(row, p) {
  const name = p.name;
  row.textContent = "";
  const changed = state.overrides[name] !== undefined;
  row.classList.toggle("changed", changed);
  const tip = [p.doc, p.above].filter(Boolean).join("\n") + `\n\nbase value: ${p.expr.length > 200 ? p.expr.slice(0, 200) + "…" : p.expr}\nset in ${p.setIn}`;
  // the generic description of the first definition (a derived design's comment often describes its own value)
  const d = p.doc0 && !/^\(repeated/.test(p.doc0) ? p.doc0 : p.doc;
  const label = el("label", { title: tip }, el("code", {}, name), d ? el("small", {}, d) : null);
  const reset = el("button", { class: "reset", title: "back to the base value", onclick: () => setOverride(name, p.expr) }, "↺");
  const v = effective(p);
  let input;
  switch (kindOf(p)) {
    case "bool":
      input = el("input", { type: "checkbox", onchange: (e) => setOverride(name, e.target.checked ? "true" : "false") });
      input.checked = v.trim() === "true";
      break;
    case "select": {
      const opts = p.options.split(",").map((s) => s.trim()).filter(Boolean);
      const quoted = /^"/.test(p.expr.trim());
      input = el("select", { onchange: (e) => setOverride(name, quoted ? `"${e.target.value}"` : e.target.value) },
        opts.map((o) => el("option", { value: o.replace(/^"|"$/g, "") }, o.replace(/^"|"$/g, ""))));
      input.value = v.trim().replace(/^"|"$/g, "");
      break;
    }
    case "number": {
      const x = parseFloat(v);
      const step = x === 0 ? 0.1 : Math.pow(10, Math.floor(Math.log10(Math.abs(x))) - 1);
      input = el("input", { type: "number", step: String(step), value: v.trim(), onchange: (e) => { if (e.target.value !== "") setOverride(name, e.target.value); } });
      break;
    }
    case "airfoils":
      input = airfoilEditor(p, v);
      break;
    case "textarea":
      input = el("textarea", { spellcheck: "false", rows: Math.min(8, v.split("\n").length + 1), onchange: (e) => setOverride(name, e.target.value) });
      input.value = v;
      break;
    default:
      input = el("input", { type: "text", spellcheck: "false", value: v, onchange: (e) => setOverride(name, e.target.value) });
  }
  row.append(label, el("div", { class: "pin" }, input, changed ? reset : null));
}
function airfoilEditor(p, v) {
  const rows = parseAirfoils(v);
  const box = el("div", { class: "afed" });
  if (!rows.length) {    // an expression the editor does not understand: plain text
    const t = el("textarea", { rows: 4, spellcheck: "false", onchange: (e) => setOverride(p.name, e.target.value) });
    t.value = v; box.append(t); return box;
  }
  const names = Object.keys(catalog).sort();
  const commit = () => setOverride(p.name, airfoilsExpr(rows));
  const tbl = el("table", {}, el("tr", {}, el("th", {}, "u = s/S"), el("th", {}, "airfoil"), el("th", {}, "")));
  rows.forEach((r, i) => {
    const u = el("input", { type: "number", step: "0.05", min: 0, max: 1, value: r.u, onchange: (e) => { r.u = parseFloat(e.target.value); commit(); } });
    const s = el("select", { onchange: (e) => { r.name = e.target.value; r.cm = `airfoil_${r.name}_polar()[1]`; commit(); } },
      names.map((n) => el("option", { value: n, title: catalog[n].title }, n)));
    s.value = r.name;
    const del = el("button", { title: "remove station", onclick: () => { rows.splice(i, 1); commit(); }, disabled: rows.length <= 1 }, "−");
    tbl.append(el("tr", {}, el("td", {}, u), el("td", {}, s), el("td", {}, del)));
  });
  const add = el("button", { onclick: () => {
    const last = rows[rows.length - 1];
    rows.splice(rows.length - 1, 0, { u: rows.length > 1 ? (rows[rows.length - 2].u + last.u) / 2 : 0.5, name: last.name, cm: last.cm });
    commit();
  } }, "+ station");
  box.append(tbl, add, el("small", { class: "hint" }, "Stations along the wing panel (0 = root face, 1 = tip), geometry and polars blended between them."));
  return box;
}

// ---------------------------------------------------------------- evaluation (preview)
let evalTimer = null, evalSeq = 0;
function scheduleEval(delay = 350) {
  clearTimeout(evalTimer);
  evalTimer = setTimeout(runEval, delay);
}
async function runEval() {
  const seq = ++evalSeq;
  preview.cancel();
  const text = designText();
  $("#scadText").textContent = text;
  setStatus("evaluating…", "busy");
  const t0 = performance.now();
  try {
    const r = await preview.run({ type: "eval", path: WORK_PATH, text, part: state.view, side: state.side, mode: "capture", values: [...SUMMARY_NAMES, "ALL_PARTS"] });
    if (seq !== evalSeq) return;
    state.last = r;
    state.parts = r.parts || [];
    viewer.setMeshes(r.meshes, { keepView: state.keepView });
    state.keepView = true;
    renderSummary(r);
    renderReport(r);
    renderViewSelect();
    renderExportList();
    const st = viewer.stats();
    $("#vstat").textContent = `${(st.triangles / 1000).toFixed(0)}k triangles · engine ${(r.ms / 1000).toFixed(1)} s`;
    const fails = r.echo.filter((l) => REPORT_FAIL.test(l)).length;
    setStatus(fails ? `${fails} check${fails > 1 ? "s" : ""} failed` : `ok · ${((performance.now() - t0) / 1000).toFixed(1)} s`, fails ? "warn" : "ok");
  } catch (e) {
    if (e.message === "cancelled" || seq !== evalSeq) return;
    setStatus("error", "err");
    $("#reportText").textContent = e.message;
    $("#checks").textContent = "";
    $("#checks").append(el("div", { class: "fail" }, "Design error: " + e.message));
    showTab("summary");
  }
}
function setStatus(t, cls) { const s = $("#status"); s.textContent = t; s.className = cls || ""; }

function renderSummary(r) {
  const box = $("#figures");
  box.textContent = "";
  const V = r.values;
  for (const [g, rows] of SUMMARY) {
    const t = el("table", { class: "fig" }, el("tr", {}, el("th", { colspan: 3 }, g)));
    for (const [n, label, unit, f] of rows) {
      let v = n === "@load" ? V.AUW / (V.AREA / 1e4) : V[n];
      if (f && typeof v === "number") v = f(v);
      t.append(el("tr", {}, el("td", {}, label), el("td", { class: "num" }, fmt(v)), el("td", { class: "unit" }, unit || "")));
    }
    box.append(t);
  }
  const ch = $("#checks");
  ch.textContent = "";
  const fails = r.echo.filter((l) => REPORT_FAIL.test(l)), warns = r.echo.filter((l) => REPORT_WARN.test(l) && !REPORT_FAIL.test(l));
  const clean = (l) => l.replace(/^ECHO: /, "").replace(/^"|"$/g, "");
  ch.append(el("h4", {}, fails.length ? `${fails.length} failed check${fails.length > 1 ? "s" : ""}` : "All design checks pass"));
  for (const l of fails) ch.append(el("div", { class: "fail" }, clean(l)));
  for (const l of warns) ch.append(el("div", { class: "warnl" }, clean(l)));
  if (r.warnings?.length) {
    const w = r.warnings.filter((x) => !x.startsWith("begin is greater"));
    if (w.length) ch.append(el("details", {}, el("summary", {}, `${w.length} OpenSCAD warnings`), el("pre", {}, w.join("\n"))));
  }
}
// The report as a document in the form of `make report` (report_data.js, report_charts.js, report_doc.js): the numbers of
// tools/report_data.scad and the three pictures come from the engine, in workers of their own; kept until the design changes.
const REPORT_VIEWS = [["assembly", [55, 215]], ["exploded", [20, 270]], ["exploded_flap", [20, 0]]];     // OpenSCAD cameras (Makefile CAM_*)
let repPool = null, repDoc = null;
function buildReport() {
  const text = designText(), last = state.last;
  if (repDoc?.text === text) return repDoc.promise;
  const name = state.name, design = `designs/${name}.scad`, parts = state.parts.map((p) => p[0]);
  repPool ??= new Pool(ENGINE_SRC, Math.min(3, CORES - 1), initFiles);
  repPool.cancel();
  const bases = designChain(FILES, state.base).reverse().map((p) => [p, FILES[p]]);
  const run = async () => {
    const [rd, ...pics] = await Promise.all([repPool.run({ type: "opt", path: WORK_PATH, text, snippet: `${REPORT_SCAD}\nRD_TXT = str(RD);`, values: ["RD_TXT"] }),
      ...REPORT_VIEWS.map(([part]) => repPool.run({ type: "eval", path: WORK_PATH, text, part, side: "left", mode: "capture", values: [] }))]);
    const D = reportData(rd.values.RD_TXT, name), clean = (l) => l.replace(/^ECHO: /, "").replace(/^"|"$/g, ""), d = new Date(), two = (n) => String(n).padStart(2, "0");
    const md = reportMarkdown(D, { design, text, bases, parts, lines: last.echo.map(clean),
      stamp: `Generated ${d.getFullYear()}-${two(d.getMonth() + 1)}-${two(d.getDate())} from \`${design}\`${state.title ? ` (${state.title})` : ""} by the web designer (${BUILD_INFO}).`,
      fails: last.echo.filter((l) => REPORT_FAIL.test(l)).map(clean), warns: last.echo.filter((l) => REPORT_WARN.test(l) && !REPORT_FAIL.test(l)).map(clean) });
    const figs = reportCharts(D, flightPerformance(D));
    REPORT_VIEWS.forEach(([part, cam], i) => { const p = snapshot(pics[i].meshes, cam); if (p) figs[`${part}.png`] = p; });
    return { html: reportHtml(md, figs, { title: `${name}: design report` }), pdf: () => reportPdf(md, figs, { name }) };
  };
  const doc = { text, promise: run() };
  repDoc = doc;
  doc.promise.catch(() => { if (repDoc === doc) repDoc = null; });
  return doc.promise;
}
// the Report tab: the document, made when the tab is open
async function showReport() {
  if (!state.last || $("#t-report").hidden) return;
  const s = $("#reportStatus"), text = designText();
  if ($("#reportFrame").dataset.key === text) return;
  s.textContent = "writing the report…";
  try {
    const r = await buildReport();
    if (designText() !== text) return;
    $("#reportFrame").srcdoc = r.html; $("#reportFrame").dataset.key = text; s.textContent = "";
  } catch (e) { if (e.message !== "cancelled") s.textContent = `no report: ${e.message}`; }
}
async function downloadReport(kind) {
  if (!state.last) return;
  const s = $("#reportStatus"), name = state.name;
  s.textContent = "writing the report…";
  try {
    const r = await buildReport();
    if (kind === "html") download(`${name}_report.html`, r.html, "text/html");
    else download(`${name}_report.pdf`, new Blob([r.pdf()], { type: "application/pdf" }));
    s.textContent = "";
  } catch (e) { s.textContent = `no report: ${e.message}`; }
}
function renderReport(r) {
  $("#reportText").textContent = r.echo.map((l) => l.replace(/^ECHO: /, "").replace(/^"|"$/g, "")).join("\n");
  showReport();
}

// ---------------------------------------------------------------- view selection
function renderViewSelect() {
  const s = $("#view");
  const cur = state.view;
  const opts = [["assembly", "Assembly"], ["exploded", "Exploded view"], ["exploded_flap", "Flap section (exploded)"]];
  for (const [p, sided] of state.parts) opts.push([p, `Part: ${p}${sided ? "" : ""}`]);
  const sig = opts.map((o) => o[0]).join(",");
  if (s.dataset.sig !== sig) {
    s.textContent = "";
    for (const [v, t] of opts) s.append(el("option", { value: v }, t));
    s.dataset.sig = sig;
  }
  s.value = opts.some((o) => o[0] === cur) ? cur : "assembly";
  const sided = state.parts.find((p) => p[0] === s.value)?.[1];
  $("#side").disabled = !sided;
}

// ---------------------------------------------------------------- optimiser
let optRun = null;
function renderOpt() {
  const o = state.opt;
  const names = Object.keys(catalog).filter((n) => !catalog[n].inline).sort();   // (designed ones: only in their design)
  const afBox = $("#optAf");
  afBox.textContent = "";
  for (const n of names) {
    const cb = el("input", { type: "checkbox", value: n, onchange: () => { o.airfoils = [...afBox.querySelectorAll("input:checked")].map((x) => x.value); persist(); } });
    cb.checked = o.airfoils.includes(n);
    afBox.append(el("label", { title: catalog[n].title }, cb, n));
  }
  const bind = (id, key, parse, show) => {
    const e = $(id);
    e.value = show ? show(o[key]) : o[key];
    e.onchange = () => { o[key] = parse(e.value); persist(); };
  };
  const list = (s) => s.split(/[\s,]+/).filter(Boolean).map(Number).filter((x) => isFinite(x));
  bind("#optSweeps", "sweeps", list, (v) => v.join(", "));
  bind("#optWash", "washouts", list, (v) => v.join(", "));
  bind("#optSms", "sms", list, (v) => v.join(", "));
  bind("#optBay", "bay", (v) => v);
  bind("#optYaw", "yawMin", Number);
  bind("#optHinge", "hingeMin", Number);
  bind("#optRounds", "rounds", (v) => Math.max(1, parseInt(v, 10) || 1));
  bind("#optTwist", "twist", (v) => v, (v) => v || "load");
  $("#optShape").checked = o.useShapes !== false;
  $("#optShape").onchange = (e) => { o.useShapes = e.target.checked; persist(); };
  $("#optWorkers").value = o.workers || Math.max(1, CORES - 1);
  $("#optWorkers").onchange = (e) => { o.workers = Math.max(1, parseInt(e.target.value, 10) || 1); persist(); };
  // extra variables
  const sel = $("#optAddParam");
  sel.textContent = "";
  sel.append(el("option", { value: "" }, "add a design parameter…"));
  for (const p of state.params) if (kindOf(p) === "number" && !HIDDEN.has(p.name) && !["sweep", "washout"].includes(p.name)) sel.append(el("option", { value: p.name }, p.name));
  sel.onchange = () => {
    const n = sel.value; if (!n) return;
    const p = state.params.find((q) => q.name === n);
    const x = parseFloat(effective(p));
    state.optExtra[n] = [x * 0.8, x * 0.9, x, x * 1.1, x * 1.2].map((y) => +y.toPrecision(3)).join(", ");
    persist(); renderOptExtra(); sel.value = "";
  };
  renderOptExtra();
}
function renderOptExtra() {
  const box = $("#optExtra");
  box.textContent = "";
  for (const [n, txt] of Object.entries(state.optExtra)) {
    const inp = el("input", { type: "text", value: txt, onchange: (e) => { state.optExtra[n] = e.target.value; persist(); } });
    box.append(el("div", { class: "xrow" }, el("code", {}, n), inp, el("button", { onclick: () => { delete state.optExtra[n]; persist(); renderOptExtra(); } }, "−")));
  }
}
function parseCands(txt) {
  const m = txt.match(/^\s*(-?[\d.]+)\s*:\s*(-?[\d.]+)\s*:\s*(-?[\d.]+)\s*$/);
  if (m) { const [a, s, b] = [+m[1], +m[2], +m[3]]; const r = []; for (let x = a; x <= b + 1e-9; x += s) r.push(+x.toPrecision(6)); return r; }
  return txt.split(/[\s,]+/).filter(Boolean).map(Number).filter((x) => isFinite(x));
}
function optLog(s) { const pre = $("#optLog"); pre.textContent += s + "\n"; pre.scrollTop = pre.scrollHeight; }
async function startOpt() {
  if (optRun) return;
  const o = { ...state.opt };
  const afParam = state.params.find((p) => p.name === "airfoils");
  const rows = afParam ? parseAirfoils(effective(afParam)) : [];
  const tw = (state.overrides.prandtl_twist_k ?? state.params.find((p) => p.name === "prandtl_twist_k")?.expr ?? "").match(/-?[\d.]+/g)?.map(Number);
  const num = (n) => parseFloat(state.overrides[n] ?? state.params.find((p) => p.name === n)?.expr);
  const start = { u: rows.map((r) => r.u), uText: rows.map((r) => r.uText), af0: rows.map((r) => r.name), cm0: rows.map((r) => r.cm),
                  af: rows.length ? rows.map((r) => r.name) : undefined, sweep: num("sweep"), washout: num("washout"),
                  k1: tw?.[0], k2: tw?.[1], extra: {} };
  o.twist = o.twist || "load";
  const ls = (state.overrides.load_shape ?? state.params.find((p) => p.name === "load_shape")?.expr ?? "").match(/-?[\d.]+(?:\s*\/\s*[\d.]+)?/g)
    ?.map((t) => t.includes("/") ? t.split("/").map(Number).reduce((a, b) => a / b) : Number(t));
  if (o.twist === "load" && ls?.length) start.ls = ls;
  const cand = { af: rows.length ? o.airfoils.filter((n) => catalog[n]) : [], sweeps: o.sweeps, washouts: o.washouts,
                 shapes: o.useShapes === false ? [] : OPT_DEFAULTS.shapes, extra: {} };
  for (const [n, txt] of Object.entries(state.optExtra)) { cand.extra[n] = parseCands(txt); start.extra[n] = num(n); }
  const nw = o.workers || Math.max(1, CORES - 1);
  if (!optPool || optPool.n !== nw) { optPool?.terminate(); optPool = new Pool(ENGINE_SRC, nw, initFiles); }
  $("#optLog").textContent = "";
  optLog(`optimiser: ${nw} workers, objective trimmed L/D (lifting line, lib/estimate.scad); bay "${o.bay}", yaw >= ${o.yawMin}, hinge >= ${o.hingeMin} mm`);
  const snip = snippet(o);
  let n = 0;
  const t0 = performance.now();
  const ctl = { stop: false };
  optRun = ctl;
  $("#optRun").disabled = true; $("#optStop").disabled = false; $("#optApply").disabled = true;
  const evalState = async (s) => {
    const text = designText(stateOverrides(s));
    const r = await optPool.run({ type: "opt", path: WORK_PATH, text, snippet: snip, values: ["__opt"] });
    n++;
    $("#optProg").textContent = `${n} designs evaluated · ${(n / ((performance.now() - t0) / 1000)).toFixed(1)}/s`;
    return r.values.__opt;
  };
  try {
    const res = await optimize({ start, cand, o, evalState, log: optLog, stopped: () => ctl.stop,
      progress: (p) => { $("#optMove").textContent = `round ${p.round}: ${p.move} (${p.n} candidates)`; } });
    state.optBest = res;
    $("#optApply").disabled = !(res.res.s > 0);
    optLog(res.res.s > 0 ? `done: L/D ${res.res.r.ld.toFixed(2)} - "Apply" writes the result into the design` : "done: no feasible design found (relax the constraints or widen the candidates)");
  } catch (e) {
    optLog("error: " + e.message);
  } finally {
    optRun = null;
    $("#optRun").disabled = false; $("#optStop").disabled = true; $("#optMove").textContent = "";
  }
}
function applyOpt() {
  const b = state.optBest;
  if (!b) return;
  const ov = stateOverrides(b.best);
  if (state.opt.fixDihedral === null || state.opt.fixDihedral === undefined) ov.dihedral = String(+b.res.r.dihedral.toFixed(1));
  for (const [k, v] of Object.entries(ov)) {
    const p = state.params.find((q) => q.name === k);
    if (p && p.expr.trim() === v.trim()) delete state.overrides[k]; else state.overrides[k] = v;
  }
  persist(); renderParams(); scheduleEval(0);
  optLog(`applied: ${Object.keys(ov).join(", ")}`);
}

// ---------------------------------------------------------------- STL export
function partJobs() {
  const jobs = [];
  for (const [p, sided] of state.parts) for (const side of sided ? ["left", "right"] : [null]) jobs.push({ part: p, side, name: side ? `${p}_${side}` : p });
  return jobs;
}
function renderExportList() {
  const box = $("#expList");
  const jobs = partJobs();
  const sig = jobs.map((j) => j.name).join(",");
  if (box.dataset.sig === sig) return;
  box.dataset.sig = sig;
  box.textContent = "";
  const t = el("table", { class: "exp" }, el("tr", {}, el("th", {}, el("input", { type: "checkbox", checked: true, onchange: (e) => box.querySelectorAll("tbody input").forEach((c) => { c.checked = e.target.checked; }) })),
    el("th", {}, "part"), el("th", {}, "status"), el("th", {}, "size")));
  const tb = el("tbody");
  for (const j of jobs) tb.append(el("tr", { id: `x-${j.name}` }, el("td", {}, el("input", { type: "checkbox", checked: true, value: j.name })),
    el("td", {}, j.name), el("td", { class: "st" }, state.stls.has(j.name) ? "done" : ""), el("td", { class: "sz" }, state.stls.has(j.name) ? kb(state.stls.get(j.name).byteLength) : "")));
  t.append(tb);
  box.append(t);
}
const kb = (n) => (n > 1e6 ? (n / 1e6).toFixed(1) + " MB" : (n / 1e3).toFixed(0) + " kB");
let exporting = false;
async function exportStl() {
  if (exporting) return;
  const chosen = new Set([...document.querySelectorAll("#expList tbody input:checked")].map((c) => c.value));
  const jobs = partJobs().filter((j) => chosen.has(j.name));
  if (!jobs.length) return;
  exporting = true;
  $("#expRun").disabled = true;
  const exact = $("#expExact").checked;
  const nStl = Math.max(1, Math.min(parseInt($("#expWorkers").value, 10) || 2, 8));
  if (!stlPool || stlPool.n !== nStl) { stlPool?.terminate(); stlPool = new Pool(STL_SRC, nStl); }
  const csgPool = optPool && optPool.n >= 2 ? optPool : (optPool = new Pool(ENGINE_SRC, Math.max(2, CORES - 1), initFiles));
  const text = designText();
  const t0 = performance.now();
  let done = 0;
  const cell = (j, cls) => document.querySelector(`#x-${CSS.escape(j.name)} .${cls}`);
  const one = async (j) => {
    try {
      cell(j, "st").textContent = exact ? "OpenSCAD…" : "evaluating…";
      let scad;
      if (exact) {
        // reference path: OpenSCAD evaluates the design file itself (slow: minutes per part)
        const r = await stlPool.run({ name: j.name, files: { ...FILES, [WORK_PATH]: text }, main: WORK_PATH, defines: { part: j.part, side: j.side || "left" } });
        return finish(j, r);
      }
      const c = await csgPool.run({ type: "eval", path: WORK_PATH, text, part: j.part, side: j.side || "left", mode: "csg" });
      scad = c.csg;
      cell(j, "st").textContent = `rendering… (CSG ${(c.ms / 1000).toFixed(1)} s)`;
      const r = await stlPool.run({ name: j.name, scad });
      finish(j, r, c.ms);
    } catch (e) {
      cell(j, "st").textContent = "FAILED: " + e.message;
      cell(j, "st").title = (e.data?.log || []).join("\n");
    }
  };
  const finish = (j, r, csgMs = 0) => {
    state.stls.set(j.name, r.stl);
    done++;
    cell(j, "st").textContent = `done (${((csgMs + r.ms) / 1000).toFixed(1)} s)`;
    cell(j, "sz").textContent = kb(r.stl.byteLength);
    if (r.log?.length) cell(j, "st").title = r.log.join("\n");
    $("#expProg").textContent = `${done} / ${jobs.length} parts · ${((performance.now() - t0) / 1000).toFixed(0)} s`;
  };
  $("#expProg").textContent = `0 / ${jobs.length} parts`;
  await Promise.all(jobs.map(one));
  exporting = false;
  $("#expRun").disabled = false;
  $("#expZip").disabled = state.stls.size === 0;
  $("#expShow").disabled = state.stls.size === 0;
  $("#expProg").textContent = `${done} / ${jobs.length} parts in ${((performance.now() - t0) / 1000).toFixed(0)} s`;
}
async function downloadZip() {
  const files = [];
  const name = state.name;
  for (const [n, buf] of state.stls) files.push({ name: `${name}/stl/${n}.stl`, data: new Uint8Array(buf) });
  files.push({ name: `${name}/${name}.scad`, data: designText() });
  if (state.last) files.push({ name: `${name}/report.txt`, data: state.last.echo.map((l) => l.replace(/^ECHO: /, "").replace(/"/g, "")).join("\n") + "\n" });
  if (state.last) try {
    const r = await buildReport();
    files.push({ name: `${name}/report.html`, data: r.html }, { name: `${name}/report.pdf`, data: r.pdf() });
  } catch (e) { $("#expProg").textContent = `ZIP without report.html / report.pdf: ${e.message}`; }
  files.push({ name: `${name}/README.txt`, data:
    `Design "${name}" from the FlyingWing web designer (${BUILD_INFO}).\n\n` +
    `${name}.scad  the design: put it into designs/ of the repository (it includes ${state.base.replace("designs/", "")})\n` +
    `             and build it there:  make DESIGN=designs/${name}.scad\n` +
    `stl/         the printable parts (OpenSCAD ${"2025.07"} WebAssembly, Manifold backend)\n` +
    `report.txt   the design checks and figures as text (lib/report.scad)\n` +
    `report.html  the design report: weights, performance, stability, charts, parts, all parameters (also report.pdf)\n` });
  download(`${name}.zip`, zip(files));
}

// ---------------------------------------------------------------- tabs, toolbar, startup
let server = null;
function showTab(name) {
  if (name === "server") server?.renderTarget();
  for (const b of document.querySelectorAll("#tabs button")) b.classList.toggle("on", b.dataset.tab === name);
  for (const t of document.querySelectorAll(".tab")) t.hidden = t.id !== `t-${name}`;
  document.querySelector("main").classList.toggle("wide", name === "report");      // the report needs the room
  if (name === "report") showReport();
}
function init() {
  $("#buildInfo").textContent = BUILD_INFO;
  // the wizard checks each configuration: the design report in the optimiser's worker pool, no geometry
  const wizardEval = async (base, overrides) => {
    const nw = Math.max(1, CORES - 1);
    if (!optPool || optPool.n < 2) { optPool?.terminate(); optPool = new Pool(ENGINE_SRC, nw, initFiles); }
    const params = designParams(FILES, base).params;
    const text = generateDesign({ name: "wizard", base, title: "", overrides, params, files: FILES, catalog });
    const r = await optPool.run({ type: "eval", path: WORK_PATH, text, part: "none", mode: "report", values: [] });
    return r.echo.filter((l) => REPORT_FAIL.test(l)).map((l) => l.replace(/^ECHO: /, "").replace(/^"|"$/g, ""));
  };
  $("#wizardBtn").onclick = () => openWizard({ files: FILES, designs, el, evaluate: wizardEval, current: { name: state.name, span: parseFloat(state.overrides.span ?? state.params.find((p) => p.name === "span")?.expr) },
    onCreate: (r) => {
      if (Object.keys(state.overrides).length && !confirm("Start the new design? The values you changed in the current design are discarded (download its .scad first to keep it).")) return;
      state.base = r.base; state.overrides = r.overrides; state.name = r.name; state.title = r.title; state.blocks = "";
      $("#dname").value = state.name; $("#dtitle").value = state.title;
      state.stls.clear();
      persist(); loadBase(); renderParams(); renderOpt(); state.keepView = false; scheduleEval(0);
    } });
  $("#dname").value = state.name;
  $("#dname").onchange = (e) => { state.name = e.target.value.replace(/[^\w-]/g, "_") || "my_wing"; e.target.value = state.name; persist(); $("#scadText").textContent = designText(); };
  $("#dtitle").value = state.title;
  $("#dtitle").onchange = (e) => { state.title = e.target.value; persist(); $("#scadText").textContent = designText(); };
  $("#resetBtn").onclick = () => { if (confirm("Discard all changed values?")) { state.overrides = {}; persist(); renderParams(); scheduleEval(0); } };
  $("#saveBtn").onclick = () => download(`${state.name}.scad`, designText());
  $("#loadBtn").onclick = () => $("#loadFile").click();
  $("#loadFile").onchange = async (e) => {
    const f = e.target.files[0]; if (!f) return;
    try {
      const text = await f.text();
      const r = importDesign(FILES, `designs/${f.name}`, text);
      state.base = r.base; state.overrides = r.overrides; state.blocks = r.blocks || ""; state.name = f.name.replace(/\.scad$/, "");
      $("#dname").value = state.name;
      persist(); loadBase();
      // values equal to the base are not overrides
      for (const p of state.params) if (state.overrides[p.name]?.trim() === p.expr.trim()) delete state.overrides[p.name];
      for (const n of ["part", "side"]) delete state.overrides[n];
      renderParams(); renderOpt(); state.keepView = false; scheduleEval(0);
    } catch (err) { alert("Cannot open the design: " + err.message); }
    e.target.value = "";
  };
  $("#pfilter").oninput = () => renderParams();
  $("#pchanged").onchange = () => renderParams();
  for (const b of document.querySelectorAll("#tabs button")) b.onclick = () => showTab(b.dataset.tab);
  for (const b of document.querySelectorAll("[data-cam]")) b.onclick = () => viewer.view(b.dataset.cam);
  $("#view").onchange = (e) => { state.view = e.target.value; persist(); state.keepView = false; renderViewSelect(); scheduleEval(0); };
  $("#side").value = state.side;
  $("#side").onchange = (e) => { state.side = e.target.value; persist(); scheduleEval(0); };
  $("#ortho").onchange = (e) => viewer.setOrtho(e.target.checked);
  $("#wire").onchange = (e) => viewer.setWire(e.target.checked);
  $("#grid").onchange = (e) => viewer.setGrid(e.target.checked);
  $("#png").onclick = () => { const a = el("a", { href: viewer.screenshot(), download: `${state.name}_${state.view}.png` }); a.click(); };
  $("#copyScad").onclick = () => navigator.clipboard.writeText(designText());
  $("#dlScad").onclick = () => download(`${state.name}.scad`, designText());
  $("#dlReport").onclick = () => state.last && download(`${state.name}_report.txt`, $("#reportText").textContent);
  $("#dlReportHtml").onclick = () => downloadReport("html");
  $("#dlReportPdf").onclick = () => downloadReport("pdf");
  $("#optRun").onclick = startOpt;
  $("#optStop").onclick = () => { if (optRun) optRun.stop = true; };
  $("#optApply").onclick = applyOpt;
  $("#expRun").onclick = exportStl;
  $("#expZip").onclick = downloadZip;
  $("#expShow").onclick = () => viewer.setStls([...state.stls].map(([name, buf]) => ({ name, buf })));
  $("#expWorkers").value = Math.max(1, Math.min(4, Math.floor(CORES / 2)));
  loadBase();
  renderParams();
  renderOpt();
  server = initServer({ $, el, state, designText, replaceFiles, openDesign });
  showTab("summary");
  scheduleEval(0);
  if (!saved) $("#wizardBtn").click();     // first visit: the wizard
}
init();
