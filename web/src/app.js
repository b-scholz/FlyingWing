// =====================================================================
//  FlyingWing designer - the browser application
// =====================================================================
//  State: a base design (designs/*.scad) + overrides {parameter: OpenSCAD expression}. Every edit
//  regenerates the design file (model.js) and re-runs it in the engine worker (JS OpenSCAD engine):
//  report, key figures, checks and the 3D preview. The optimiser runs candidate designs in a pool of
//  engine workers. The STL export evaluates each part to CSG in the engine and renders it with
//  OpenSCAD compiled to WebAssembly (Manifold) in a pool of STL workers.
// =====================================================================
import { ENGINE_SRC, STL_SRC, PLATES_SRC, SLICERS, FILES, BUILD_INFO, SETUP } from "virtual:bundle";
import { printerFor, printersOf } from "./printers.js";
import { Viewer, PartPreview, partSize, snapshot } from "./viewer.js";
import { Pool } from "./pool.js";
import { designParams, designChain, airfoilCatalog, parseAirfoils, airfoilsExpr, generateDesign, importDesign, currentNames } from "./model.js";
import { optimizeStructure } from "./structure.js";
import { DEFAULTS as OPT_DEFAULTS, snippet, interpret, feasible, optimize, stateOverrides, startState } from "./optimizer.js";
import { zip } from "./zip.js";
import REPORT_SCAD from "../../tools/report_data.scad";
import { REPAIR_SNIPPET, REPAIR_VALUES, measure, findings, repairDesign as repairFindings } from "./repair.js";
import { openRepair } from "./repair_ui.js";
import { reportData, performance as flightPerformance, reportMarkdown } from "./report_data.js";
import { reportCharts, figSvg } from "./report_charts.js";
import { ASSUME, estimates } from "./flight.js";
import { circleFig, windFig, enduranceFig, weightFig, rangeFig, loadsFig, servoFig, changeFig } from "./flight_figs.js";
import { reportHtml, reportPdf, reportText } from "./report_doc.js";
import { tiles, handling, balanceFig, marginFig, speedFig, polarFig, glideFig, stallFig, massFig, printFitFig } from "./dashboard.js";
import { CHECK_GROUPS, cleanLines, isFail, isWarn, parseChecks, printFit } from "./checks.js";
import { LAT_SNIPPET } from "./lateral.js";
import { BALANCE_VALUES, balance as balanceDesign, controlPartners, openWizard } from "./wizard.js";
import { initServer } from "./server.js";
import { initPanes, layout, showPane } from "./panes.js";
import { settingRows } from "./settings.js";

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
const HIDDEN = new Set(["part", "side"]);      // set by the viewer and the export
const VIEWS = [["assembly", "Assembly"], ["exploded", "Exploded view"], ["exploded_flap", "Flap section (exploded)"]];
const SUMMARY = [
  ["Geometry", [["span", "Span", "mm"], ["AREA", "Wing area", "dm²", (v) => v / 1e4], ["AR", "Aspect ratio"], ["MAC", "Mean aero chord", "mm"],
                ["sweep", "Sweep (c/4)", "°"], ["washout", "Washout", "°"]]],
  ["Mass", [["M_EMPTY", "Empty mass", "g"], ["AUW", "All-up weight", "g"], ["@load", "Wing loading", "g/dm²"]]],
  ["Performance", [["V_CRUISE", "Speed at design CL", "m/s"], ["cl_design", "Design CL"], ["LD_TGT", "Trimmed L/D (target SM)"],
                   ["LD_BUILT", "Trimmed L/D (as built)"], ["LL_E", "Span efficiency e"], ["CL_STALL", "Stall CL (first strip)"],
                   ["ETA_STALL", "Stall station η"]]],
  ["Stability", [["NP", "Neutral point X", "mm"], ["target_sm", "Target static margin", "%", (v, x) => (x.FREE ? x.SM_TGT : v)], ["CG_TGT", "CG for target", "mm"],
                 ["CG_BUILT", "CG as built", "mm"], ["SM_BUILT", "Static margin as built", "%"], ["DE_TRIM", "Elevon trim (target)", "°", (v, x) => (x.FREE ? undefined : v)],
                 ["DE_BUILT", "Elevon trim (built)", "°", (v, x) => (x.FREE ? undefined : v)], ["CL_BUILT", "Flies by itself at CL", "", (v, x) => (x.FREE ? v : undefined)], ["ST_CNB", "Cn_β (yaw)", "/rad"], ["ST_CLB", "Cl_β (roll)", "/rad"]]],
];
const SUMMARY_NAMES = SUMMARY.flatMap(([, rows]) => rows.map((r) => r[0])).filter((n) => !n.startsWith("@")).concat("FREE", "SM_TGT");

// ---------------------------------------------------------------- state
const designs = Object.keys(FILES).filter((p) => p.startsWith("designs/") && !p.startsWith("designs/_")).sort();
const catalog = airfoilCatalog(FILES);
const saved = JSON.parse(currentNames(FILES, localStorage.getItem("fw-designer") || "null"));
const state = {
  base: saved?.base && FILES[saved.base] ? saved.base : designs.includes("designs/wing1000_fin_winglet.scad") ? "designs/wing1000_fin_winglet.scad" : designs[0],
  name: saved?.name || "my_wing",
  title: saved?.title || "",
  overrides: saved?.overrides || {},
  start: saved?.start || {},            // the overrides the design was made or opened with: "changed" and "undo" compare with them
  blocks: saved?.blocks || "",          // generated blocks of an imported design (designed airfoils), kept verbatim
  view: VIEWS.some(([v]) => v === saved?.view) ? saved.view : "assembly",
  opt: { ...OPT_DEFAULTS, ...(saved?.opt || {}) },
  optExtra: saved?.optExtra || {},
  optDone: saved?.optDone || "",        // the design (designKey) an optimiser result was written into
  fix: null,             // what the repair wizard did: { key, before, notes }
  params: [], chain: [],
  last: null,            // last engine result
  parts: [],
  stls: new Map(),       // name -> ArrayBuffer
};
function persist() {
  localStorage.setItem("fw-designer", JSON.stringify({ base: state.base, name: state.name, title: state.title, overrides: state.overrides, blocks: state.blocks,
    start: state.start, optDone: state.optDone, view: state.view, opt: state.opt, optExtra: state.optExtra }));
}
const designKey = () => JSON.stringify([state.base, Object.entries(state.overrides).sort()]);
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
  repPool?.terminate(); repPool = null; repDoc = null; repNum = null; diagnosis = null;
  partPool?.terminate(); partPool = null; filesRev++;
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
  startHere();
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
  $("#baseInfo").textContent = `based on ${state.base.replace(/^designs\/|\.scad$/g, "")}`;
}
function effective(p) { return state.overrides[p.name] ?? p.expr; }
const param = (name) => state.params.find((p) => p.name === name);
const startValue = (p) => state.start[p.name] ?? p.expr;                       // the value the design was made or opened with
const isChanged = (p) => effective(p).trim() !== startValue(p).trim();
const startHere = () => { state.start = { ...state.overrides }; state.fix = null; persist(); };
function write(name, text) {
  const p = param(name);
  if (p && text.trim() === p.expr.trim()) delete state.overrides[name]; else state.overrides[name] = text;
}
function kindOf(p) {
  const v = effective(p).trim();
  if (p.name === "airfoils") return "airfoils";
  if (/^(true|false)$/.test(v)) return "bool";
  if (p.options && !/^\s*-?[\d.]+\s*:/.test(p.options) && /^".*"$|^[A-Za-z_]\w*$/.test(v)) return "select";
  if (/^-?(\d+\.?\d*|\.\d+)(e[-+]?\d+)?$/i.test(v)) return "number";
  return v.includes("\n") || v.length > 60 ? "textarea" : "expr";
}
function setOverride(name, text) {
  write(name, text);
  // settings that need each other change together (flaperons: fuselage servos; fuselage servos: a surface from the root)
  const also = controlPartners(name, text, (n) => { const p = param(n); return p && effective(p); });
  for (const [n, x] of Object.entries(also)) write(n, x);
  persist();
  for (const n of [name, ...Object.keys(also)]) renderParamRow(n);
  const list = Object.entries(also).map(([n, x]) => `${n} = ${x}`).join(", ");
  $("#paramNote").textContent = list ? `${name} = ${text.trim()} also set ${list}` : "";
  renderSettings();
  scheduleEval();
}
// the settings in plain words (settings.js); the focus stays where it is
function renderSettings() {
  const box = $("#settings"), was = document.activeElement, key = was?.closest?.("#settings .srow")?.dataset.s;
  const at = key ? [...was.closest(".srow").querySelectorAll("input, select, button")].indexOf(was) : -1;
  const rows = settingRows({ el, values: Object.fromEntries(state.params.map((p) => [p.name, effective(p)])), start: Object.fromEntries(state.params.map((p) => [p.name, startValue(p)])),
    // (a moment later: a Tab key first moves the focus on, the new rows then take it over)
    set: (o) => { for (const [n, x] of Object.entries(o)) write(n, x); persist(); setTimeout(() => { renderSettings(); for (const n of Object.keys(o)) renderParamRow(n); }); scheduleEval(); } });
  box.textContent = "";
  for (const [g, rs] of rows) if (rs.length) box.append(el("h4", {}, g), ...rs);
  if (key) box.querySelector(`.srow[data-s="${key}"]`)?.querySelectorAll("input, select, button")[at]?.focus();
  const n = state.params.filter((p) => !HIDDEN.has(p.name) && isChanged(p)).length;
  $("#pcount").textContent = n ? `${n} value${n > 1 ? "s" : ""} changed` : "nothing changed yet";
  $("#resetBtn").hidden = !n;
}
// the expert settings: every parameter in its group
function renderParams() {
  const list = $("#pexpert");
  list.textContent = "";
  const filt = $("#pfilter").value.trim().toLowerCase();
  const changedOnly = $("#pchanged").checked;
  const groups = new Map();
  for (const p of state.params) {
    if (HIDDEN.has(p.name)) continue;
    if (changedOnly && !isChanged(p)) continue;
    if (filt && !(p.name.toLowerCase().includes(filt) || (p.doc + " " + p.above).toLowerCase().includes(filt) || p.group.toLowerCase().includes(filt))) continue;
    if (!groups.has(p.group)) groups.set(p.group, []);
    groups.get(p.group).push(p);
  }
  const open = new Set(JSON.parse(localStorage.getItem("fw-expert-groups") || "[]"));
  for (const [g, ps] of groups) {
    const n = ps.filter(isChanged).length;
    const det = el("details", { class: "pgroup", open: open.has(g) || !!filt || changedOnly }, el("summary", {}, g, n ? el("span", { class: "badge" }, n) : null));
    det.addEventListener("toggle", () => {
      if (filt || changedOnly) return;
      det.open ? open.add(g) : open.delete(g);
      localStorage.setItem("fw-expert-groups", JSON.stringify([...open]));
    });
    for (const p of ps) det.append(el("div", { class: "prow", "data-p": p.name }));
    list.append(det);
  }
  if (!groups.size) list.append(el("p", { class: "hint" }, changedOnly && !filt ? "nothing changed yet" : "no parameter found"));
  for (const p of state.params) renderParamRow(p.name);
  renderSettings();
}
function renderParamRow(name) {
  const p = state.params.find((q) => q.name === name);
  if (p) for (const row of document.querySelectorAll(`.prow[data-p="${CSS.escape(name)}"]`)) renderRow(row, p);
}
function renderRow(row, p) {
  const name = p.name;
  row.textContent = "";
  const changed = isChanged(p), start = startValue(p);
  row.classList.toggle("changed", changed);
  const tip = [p.doc, p.above].filter(Boolean).join("\n") + `\n\nstarting value: ${start.length > 200 ? start.slice(0, 200) + "…" : start}\nset in ${p.setIn}`;
  // the generic description of the first definition (a derived design's comment often describes its own value)
  const d = p.doc0 && !/^\(repeated/.test(p.doc0) ? p.doc0 : p.doc;
  const label = el("label", { title: tip }, el("code", {}, name), d ? el("small", {}, d) : null);
  const reset = el("button", { class: "reset", title: "back to the starting value", "aria-label": `${name}: back to the starting value`, onclick: () => setOverride(name, start) }, "↺");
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
  setStatus("computing…", "busy");
  waiting(true, "#viewWait", ...($("#dash").dataset.key === text ? [] : ["#sumWait"]), ...($("#reportFrame").dataset.key === text ? [] : ["#repWait"]));
  const t0 = performance.now();
  try {
    const r = await preview.run({ type: "eval", path: WORK_PATH, text, part: state.view, side: "left", mode: "capture", cuts: state.view === "exploded", values: [...SUMMARY_NAMES, "ALL_PARTS", "bed", ...SLICERS.values] });
    if (seq !== evalSeq) return;
    state.last = r;
    state.good = { base: state.base, overrides: { ...state.overrides }, key: designKey() };
    state.parts = r.parts || [];
    viewer.setMeshes(r.meshes, { keepView: state.keepView });
    waiting(false, "#viewWait");
    state.keepView = true;
    renderSummary(r);
    renderReport(r);
    showExport();
    const st = viewer.stats();
    $("#vstat").textContent = `${(st.triangles / 1000).toFixed(0)}k triangles · computed in ${((performance.now() - t0) / 1000).toFixed(1)} s`;
    const fails = r.echo.filter(isFail).length;
    setStatus(fails ? `${fails} check${fails > 1 ? "s" : ""} failed` : "Ready", fails ? "warn" : "ok");
    renderSteps();
  } catch (e) {
    if (e.message === "cancelled" || seq !== evalSeq) return;
    setStatus("error", "err"); waiting(false);
    $("#reportText").textContent = e.message;
    $("#checks").textContent = "";
    $("#checks").append(el("div", { class: "chk fail" }, "Design error: " + e.message,
      state.good?.base === state.base && state.good.key !== designKey() ? el("div", {}, el("button", { id: "goBack", class: "primary", onclick: () => { state.overrides = { ...state.good.overrides }; persist(); renderParams(); scheduleEval(0); } }, "Back to the last working design")) : null));
    $("#dash").textContent = ""; delete $("#dash").dataset.key; $("#figures").textContent = "";
    state.last = null; renderSteps();
    showTab("summary");
  }
}
// the turning symbols over the 3D view, the Summary's pictures and the report (index.html shows them from the start)
function waiting(on, ...ids) { for (const id of ids.length ? ids : ["#viewWait", "#sumWait", "#repWait"]) $(id).hidden = !on; }
function setStatus(t, cls) { const s = $("#status"); s.textContent = t; s.className = cls || ""; }

// the Design step: the verdict of the design checks, the key figures as pictures (dashboard.js), every number and check below
function renderSummary(r) {
  const lines = cleanLines(r.echo), checks = parseChecks(lines), by = (s) => checks.filter((c) => c.status === s), bad = by("failed"), warn = by("warning"), good = by("ok");
  const card = (c, cls, icon) => el("div", { class: `chk ${cls}` }, el("b", {}, `${icon} ${c.title}`), el("ul", {}, c.details.map((d) => el("li", { class: isFail(d) || isWarn(d) ? "hot" : null }, d))));
  const ch = $("#checks");
  ch.textContent = "";
  ch.append(el("div", { class: `verdict ${bad.length ? "bad" : "good"}` }, el("b", {}, bad.length ? `✕ ${bad.length} design check${bad.length > 1 ? "s" : ""} failed` : "✓ All design checks pass"),
    el("span", {}, `${good.length} passed${warn.length ? `, ${warn.length} warning${warn.length > 1 ? "s" : ""}` : ""}`),
    el("button", { id: "fixBtn", class: bad.length || warn.length ? "primary" : null, title: "finds what is wrong with stability, balance, strength and fits, and repairs it", onclick: startRepair }, "Repair wizard…"),
    bad.length || warn.length ? null : el("button", { id: "nextOpt", class: "primary", onclick: () => showTab("optimise") }, "Next: Optimise →")));
  ch.append(fixCard(), el("div", { id: "found" }));
  showFindings();
  for (const c of bad) ch.append(card(c, "fail", "✕"));
  for (const c of warn) ch.append(card(c, "warnl", "!"));
  const V = r.values, flap = $("#view option[value=exploded_flap]");
  flap.hidden = flap.disabled = V.FREE === true;                                     // (free flying: no control surfaces to show)
  if (V.FREE && state.view === "exploded_flap") { state.view = "exploded"; $("#view").value = "exploded"; }
  for (const id of ["#optHinge", "#optHinges"]) $(id).closest("label").hidden = V.FREE === true;
  const box = $("#figures"), open = new Set([...box.querySelectorAll("details[open]")].map((d) => d.dataset.k));
  box.textContent = "";
  const values = el("details", { "data-k": "values", open: open.has("values") }, el("summary", {}, "All key figures as a table"));
  for (const [g, rows] of SUMMARY) {
    const t = el("table", { class: "fig" }, el("tr", {}, el("th", { colspan: 3 }, g)));
    for (const [n, label, unit, f] of rows) {
      let v = n === "@load" ? V.AUW / (V.AREA / 1e4) : V[n];
      if (f && typeof v === "number") v = f(v, V);
      if (v === undefined) continue;                                                 // (not for this kind of design)
      t.append(el("tr", {}, el("td", {}, label), el("td", { class: "num" }, fmt(v)), el("td", { class: "unit" }, unit || "")));
    }
    values.append(t);
  }
  const all = el("details", { "data-k": "checks", open: open.has("checks") }, el("summary", {}, `All design checks and dimensions (${checks.length})`));
  for (const g of CHECK_GROUPS) {
    const cs = checks.filter((c) => c.group === g);
    if (cs.length) all.append(el("details", { "data-k": g, open: open.has(g), class: "sub" }, el("summary", {}, `${g} (${cs.length})`),
      cs.map((c) => card(c, { ok: "okl", failed: "fail", warning: "warnl" }[c.status] || "", { ok: "✓", failed: "✕", warning: "!" }[c.status] || ""))));
  }
  box.append(values, all);
  const w = (r.warnings || []).filter((x) => !x.startsWith("begin is greater"));
  if (w.length) box.append(el("details", { "data-k": "warnings", open: open.has("warnings") }, el("summary", {}, `${w.length} OpenSCAD warnings`), el("pre", {}, w.join("\n"))));
  showFigures();
}
// the repair wizard's result (repair.js), with the way back
const plainNote = (n) => cap(n.replace(/^\w+: (?:"target"|-?[\d.]+|\[[^\]]*\]), /, "").replace(/^(?:nose_ext|body_mid_len|target_sm|balance|battery): /, ""));
const cap = (t) => t.charAt(0).toUpperCase() + t.slice(1);
function fixCard() {
  const f = state.fix;
  if (f?.key !== designKey()) return "";
  return el("div", { class: "chk okl", id: "fixed", role: "status" }, el("b", {}, "Repaired"),
    el("button", { id: "fixUndo", onclick: () => { state.overrides = f.before; state.fix = null; persist(); renderParams(); scheduleEval(0); } }, "Undo"),
    el("ul", {}, f.notes.map((n) => el("li", { title: n }, plainNote(n)))));
}
// what the analysis finds (one run of the engine per design text, kept), below the verdict
const REPAIR_SCAD = REPAIR_SNIPPET(REPORT_SCAD), REPAIR_RUN = { type: "eval", path: WORK_PATH, part: "none", mode: "report", values: [...REPAIR_VALUES, "RD_TXT", "STR_TXT"], lat: true };
const measured = (r) => measure({ lines: r.echo, values: r.values, RD_TXT: r.values.RD_TXT, STR_TXT: r.values.STR_TXT, lat: r.lat });
let diagnosis = null;                                       // { text, promise }
function diagnose(text = designText()) {
  if (diagnosis?.text === text) return diagnosis.promise;
  repPool ??= new Pool(ENGINE_SRC, Math.min(3, CORES - 1), initFiles);
  const d = { text, promise: repPool.run({ ...REPAIR_RUN, text: `${text}\n${REPAIR_SCAD}` }).then(measured) };
  diagnosis = d; d.promise.catch(() => { if (diagnosis === d) diagnosis = null; });
  return d.promise;
}
async function showFindings() {
  const text = designText();
  try {
    await reportNumbers(text);                              // (first the figures: a new text drops the old jobs)
    if (designText() !== text) return;
    const list = findings(await diagnose(text)).filter((f) => f.id !== "fits"), box = $("#found");
    if (designText() !== text || !box) return;
    box.textContent = "";
    if (list.length) box.append(el("div", { class: `chk ${list.some((f) => f.level === "fail") ? "fail" : "warnl"}` }, el("b", {}, `The analysis found ${list.length} weak point${list.length > 1 ? "s" : ""}`),
      el("ul", {}, list.map((f) => el("li", { title: f.why }, `${f.title}: ${f.value}`)))));
  } catch { /* (the design changed meanwhile, or cannot be analysed: the wizard says why) */ }
}
function startRepair() {
  const b = $("#fixBtn"), key = designKey();
  if (optRun) { b.textContent = "The optimiser is running"; b.disabled = true; return; }
  let running = false;
  const run = (o, snippet, more = {}) => optPool.run({ ...REPAIR_RUN, lat: false, values: REPAIR_VALUES, text: `${designText(o)}\n${snippet}`, ...more });
  openRepair({ el, analysis: diagnose(),
    repair: (choice, m, log, stopped) => {
      enginePool(); running = true;
      return repairFindings({ motor: m.v.motor === true, fuselageServos: m.v.servo_place === "fuselage",
        analyse: (o) => run(o, REPAIR_SCAD, { values: REPAIR_RUN.values, lat: true }).then(measured),
        evaluate: (o) => run(o, LAT_SNIPPET, { lat: true }).then((r) => ({ np: r.lat.NP, cg0: r.lat.CG0, values: r.values, fails: cleanLines(r.echo).filter(isFail) })), structure: structureHost() }, { choice, start: m, log, stopped }).finally(() => { running = false; });
    },
    onClose: () => { if (running) optPool?.cancel(); },     // (closed in the middle: its waiting jobs are not needed)
    onApply: (r) => {
      if (designKey() !== key) return;
      const before = { ...state.overrides };
      for (const [n, x] of Object.entries(r.ov)) write(n, x);
      state.fix = { key: designKey(), before, notes: r.steps.filter((q) => q.procedure).map((q) => `${q.title}: ${q.procedure.toLowerCase()}, ${q.from} → ${q.to}`) };
      persist(); renderParams(); scheduleEval(0);
    } });
}
// the steps' ticks: 1 the checks pass, 2 an optimiser's result is in the design, 3 its parts are exported
function renderSteps() {
  const ok = !!state.last && !cleanLines(state.last.echo).some(isFail);
  const done = { summary: ok, optimise: ok && (state.optDone === designKey() || (/_opt\d*$/.test(state.name) && !state.params.some(isChanged))),
    export: state.stls.size > 0 && state.stlKey === partsKey() && partJobs().every((j) => state.stls.has(j.name)) };
  for (const b of document.querySelectorAll("#tabs button")) { const d = !!done[b.dataset.tab]; b.classList.toggle("done", d); b.title = d ? "done" : ""; }
}
// the carbon rods' strength, with what it leaves out
const rodNote = (E) => { const L = E.loads, weak = L.worst.factor < ASSUME.sf; return el("p", { class: "hint" }, el("b", {}, `${weak ? "! " : ""}The carbon rods hold the hardest case with a factor of ${L.worst.factor.toFixed(1)}`), ` (${ASSUME.sf} is needed; ${L.worst.name}, simple beam theory). Joints and the printed shell usually fail earlier: check them with Optimise › Thorough (FEM).`); };
// the pictures: the numbers of the report's data, computed in their own worker; the last ones stay (dimmed) meanwhile
async function showFigures() {
  if (!state.last || $("#t-summary").hidden) return;
  const text = designText(), box = $("#dash"), lines = cleanLines(state.last.echo);
  if (box.dataset.key === text) return waiting(false, "#sumWait");
  box.classList.add("old"); waiting(true, "#sumWait");
  try {
    const { D, P, E } = await reportNumbers(text);
    if (designText() !== text) return;
    const W = 345, fig = (f, alt) => f && el("div", { class: "figure", html: figSvg(f, alt, { titles: false, maxWidth: 560 }) });
    const shut = new Set([...box.querySelectorAll("details:not([open])")].map((d) => d.dataset.k));      // groups closed by the user stay closed
    const group = (k, title, ...c) => { const has = c.filter(Boolean); return has.length ? el("details", { "data-k": k, open: !shut.has(k) }, el("summary", {}, title), has) : ""; };
    box.textContent = "";
    box.append(el("div", { class: "tiles" }, tiles(D, P).map((t) => el("div", { class: `tile ${t.level || ""}` }, el("small", {}, t.label), el("div", {}, el("b", {}, t.value), t.unit ? ` ${t.unit}` : ""), el("span", {}, t.sub)))),
      group("changes", "What your changes did", fig(changeFig(E, W), "changes against the starting design")),
      group("balance", "Balance and handling", fig(balanceFig(D, W), "balance: battery, centre of gravity and neutral point"), fig(marginFig(D, W), "static margin"), fig(rangeFig(D, E, W), "static margin over the battery position"),
        el("div", { class: "figure handling" }, el("h5", {}, "Handling"), handling(D).map((h) => el("div", { class: "hrow", title: h.value }, el("span", {}, h.axis), el("span", { class: `pill ${h.level}` }, `${{ ok: "✓", warn: "!", fail: "✕" }[h.level]} ${h.verdict}`), el("small", {}, h.note))))),
      group("speed", "Speed and glide", fig(speedFig(D, P, W), "airspeeds"), fig(polarFig(D, P, W), "speed polar with minimum sink and best glide"), fig(glideFig(D, P, W), "glide ratio over airspeed"), fig(stallFig(D, W), "lift along the wing")),
      group("flying", P.motor ? "Circling, wind and flight time" : "Circling and wind", fig(circleFig(D, P, E, W), "sink rate over the turn radius"), fig(windFig(P, W), "distance over ground in wind"), fig(enduranceFig(E, W), "flight time and distance over airspeed")),
      group("loads", E.servo ? "Loads and servos" : "Loads", fig(loadsFig(E, W), "load factor over airspeed"), rodNote(E), fig(servoFig(E, W), "servo torque over airspeed")),
      group("mass", "Weight and printing", fig(massFig(D, W), "masses"), fig(weightFig(D, P, W), "airspeeds over the all-up weight"), printFit(lines).length ? fig(printFitFig(D, lines, W), "print heights") : null));
    box.dataset.key = text; box.classList.remove("old"); waiting(false, "#sumWait");
  } catch (e) { if (e.message !== "cancelled" && designText() === text) { waiting(false, "#sumWait"); box.classList.remove("old"); box.textContent = ""; box.append(el("p", { class: "hint" }, `no figures: ${e.message}`)); } }
}
// hover texts of the figures (figSvg: data-tip)
function initTips() {
  const tip = $("#tip");
  // (with a finger: a tap shows the text, a tap elsewhere or scrolling hides it)
  document.addEventListener("scroll", () => { tip.hidden = true; }, true);
  for (const ev of ["pointermove", "pointerdown"]) document.addEventListener(ev, (e) => {
    if (e.pointerType === "touch" && ev === "pointermove") return;
    const t = e.target.dataset?.tip;
    tip.hidden = !t;
    if (!t) return;
    if (tip.dataset.t !== t) { tip.dataset.t = t; tip.textContent = ""; t.split("\n").forEach((l, i) => tip.append(el(i ? "div" : "b", {}, l))); }
    tip.style.left = `${Math.max(4, Math.min(innerWidth - tip.offsetWidth - 8, e.clientX + 14))}px`;
    tip.style.top = `${e.clientY + 18 + tip.offsetHeight > innerHeight ? e.clientY - tip.offsetHeight - 10 : e.clientY + 18}px`;
  });
}
// The report as a document in the form of `make report` (report_data.js, report_charts.js, report_doc.js): the numbers of
// tools/report_data.scad and the three pictures come from the engine, in workers of their own; kept until the design changes.
const reportViews = (D) => REPORT_VIEWS.filter(([p]) => !(D.sc.free && p === "exploded_flap"));
const REPORT_VIEWS = [["assembly", [55, 215]], ["exploded", [20, 270]], ["exploded_flap", [20, 0]]];     // OpenSCAD cameras (Makefile CAM_*)
let repPool = null, repDoc = null, repNum = null;
// the numbers of the report (also the Summary's pictures) for a design text: { D, P, E }; a new text drops the old jobs.
// E: the flight and load estimates, compared with the unchanged base design once a value was changed
const readNumbers = (path, text, name) => repPool.run({ type: "opt", path, text, snippet: `${REPORT_SCAD}\nRD_TXT = str(RD);`, values: ["RD_TXT"] })
  .then((r) => { const D = reportData(r.values.RD_TXT, name); return { D, P: flightPerformance(D) }; });
let baseNum = null;                                         // { key, value }: the last base design's numbers
async function baseNumbers() {
  if (!Object.keys(state.overrides).length && !state.blocks) return null;
  const base = state.base, key = filesRev + "\n" + base;
  if (baseNum?.key === key) return baseNum.value;
  const value = await readNumbers(base, FILES[base], base.replace(/^designs\/|\.scad$/g, ""));
  baseNum = { key, value };
  return value;
}
function reportNumbers(text) {
  if (repNum?.text === text) return repNum.promise;
  repPool ??= new Pool(ENGINE_SRC, Math.min(3, CORES - 1), initFiles);
  repPool.cancel(); repDoc = null;
  const texts = [...designChain(FILES, state.base).map((p) => FILES[p]), text];
  const base = baseNumbers().catch((e) => { if (e.message === "cancelled") throw e; return null; });     // (a broken base: no comparison)
  const num = { text, promise: Promise.all([readNumbers(WORK_PATH, text, state.name), base]).then(([n, b]) => ({ ...n, E: estimates(n.D, n.P, { texts, base: b }) })) };
  repNum = num;
  num.promise.catch(() => { if (repNum === num) repNum = null; });
  return num.promise;
}
function buildReport() {
  const text = designText(), last = state.last;
  if (repDoc?.text === text) return repDoc.promise;
  const name = state.name, design = `designs/${name}.scad`, parts = state.parts.map((p) => p[0]);
  const numbers = reportNumbers(text);
  const bases = designChain(FILES, state.base).reverse().map((p) => [p, FILES[p]]);
  const run = async () => {
    const { D, P, E } = await numbers, views = reportViews(D), pics = await Promise.all([
      ...views.map(([part]) => repPool.run({ type: "eval", path: WORK_PATH, text, part, side: "left", mode: "capture", values: [] }))]);
    const lines = cleanLines(last.echo), d = new Date(), two = (n) => String(n).padStart(2, "0");
    const md = reportMarkdown(D, { design, text, bases, parts, lines, est: E,
      stamp: `Generated ${d.getFullYear()}-${two(d.getMonth() + 1)}-${two(d.getDate())} from \`${design}\`${state.title ? ` (${state.title})` : ""} by the web designer (${BUILD_INFO}).`,
      fails: lines.filter(isFail), warns: lines.filter(isWarn) });
    const figs = reportCharts(D, P, lines, E);
    views.forEach(([part, cam], i) => { const p = snapshot(pics[i].meshes, cam); if (p) figs[`${part}.png`] = p; });
    return { html: reportHtml(md, figs, { title: `${name}: design report` }), pdf: () => reportPdf(md, figs, { name }), text: () => reportText(md) };
  };
  const doc = { text, promise: run() };
  repDoc = doc;
  doc.promise.catch(() => { if (repDoc === doc) repDoc = null; });
  return doc.promise;
}
// the report within the page (Design step, View): made when it is open
async function showReport() {
  if (!state.last || $("#t-report").hidden) return;
  const s = $("#reportStatus"), text = designText();
  if ($("#reportFrame").dataset.key === text) return waiting(false, "#repWait");
  s.textContent = ""; waiting(true, "#repWait");
  try {
    const r = await buildReport();
    if (designText() !== text) return;
    $("#reportFrame").srcdoc = r.html; $("#reportFrame").dataset.key = text; waiting(false, "#repWait");
  } catch (e) { if (e.message !== "cancelled" && designText() === text) { s.textContent = `no report: ${e.message}`; waiting(false, "#repWait"); } }
}
async function downloadReport(kind) {
  if (!state.last) return;
  const s = $("#reportStatus"), name = state.name;
  s.textContent = "writing the report…";
  try {
    const r = await buildReport();
    if (kind === "html") download(`${name}_report.html`, r.html, "text/html");
    else if (kind === "txt") download(`${name}_report.txt`, r.text());
    else download(`${name}_report.pdf`, new Blob([r.pdf()], { type: "application/pdf" }));
    s.textContent = "";
  } catch (e) { s.textContent = `no report: ${e.message}`; }
}
function renderReport(r) {
  $("#reportText").textContent = cleanLines(r.echo).join("\n");
  showReport();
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
  for (const [id, key] of [["#optRods", "rods"], ["#optHinges", "hinges"]]) { $(id).checked = o[key] !== false; $(id).onchange = (e) => { o[key] = e.target.checked; persist(); }; }
  $("#optNose").checked = o.autoNose;
  $("#optNose").onchange = (e) => { o.autoNose = e.target.checked; persist(); };
  bind("#optLimits", "limits", (v) => v);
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
// the last step: carbon rods and hinge stations of the design with the overrides ov
const structureHost = () => ({ designOf: designText, batch: optPool.n,
  evalText: (text, name = "STR_TXT") => optPool.run({ type: "opt", path: WORK_PATH, text, snippet: "", values: [name] }).then((r) => r.values[name]),
  numbers: (v) => optPool.run({ type: "opt", path: WORK_PATH, text: designText(v), snippet: `${REPORT_SCAD}\nRD_TXT = str(RD);`, values: ["RD_TXT"] }).then((r) => reportData(r.values.RD_TXT, state.name)),
  failures: (v) => optPool.run({ type: "eval", path: WORK_PATH, text: designText(v), part: "none", mode: "report" }).then((r) => cleanLines(r.echo).filter(isFail)) });
const optStructure = (ov, o, ctl) => optimizeStructure({ ov, want: { rods: o.rods !== false, hinges: o.hinges !== false }, log: optLog, stopped: () => ctl.stop, ...structureHost() });
// ... and the battery into the fuselage: with the result's shape and rods, the nose as long as the balance needs it (src/wizard.js: balance)
async function optBalance(ov) {
  $("#optMove").textContent = "balance: battery and nose";
  const b = await repairDesign(ov);
  for (const n of b.notes) optLog(n);
  return b.overrides;
}
// the automatic repairs and the balance of the design with the overrides ov: { overrides, fails, notes }
function repairDesign(ov) {
  const value = (n) => ov[n] ?? state.overrides[n] ?? param(n)?.expr;
  return balanceDesign({ base: state.base, overrides: {}, notes: [], fuselageServos: /fuselage/.test(value("servo_place")) }, value("motor") === "true",
    (_, v) => optPool.run({ type: "eval", path: WORK_PATH, text: `${designText({ ...ov, ...v })}\n${LAT_SNIPPET}`, part: "none", mode: "report", values: BALANCE_VALUES, lat: true }).then((r) => ({ np: r.lat.NP, cg0: r.lat.CG0, values: r.values, fails: cleanLines(r.echo).filter(isFail) })), false, 1.5);
}
const enginePool = () => { if (!optPool || optPool.n < 2) { optPool?.terminate(); optPool = new Pool(ENGINE_SRC, Math.max(2, CORES - 1), initFiles); } return optPool; };
async function startOpt() {
  if (optRun) return;
  const structOnly = $("#optWhat input:checked").value === "structure";
  const o = { ...state.opt };
  const num = (n) => parseFloat(state.overrides[n] ?? state.params.find((p) => p.name === n)?.expr);
  o.twist = o.twist || "load";
  const start = startState((n) => state.overrides[n] ?? state.params.find((p) => p.name === n)?.expr, o);
  const cand = { af: start.af ? o.airfoils.filter((n) => catalog[n]) : [], sweeps: o.sweeps, washouts: o.washouts,
                 shapes: o.useShapes === false ? [] : OPT_DEFAULTS.shapes, extra: {} };
  for (const [n, txt] of Object.entries(state.optExtra)) { cand.extra[n] = parseCands(txt); start.extra[n] = num(n); }
  const nw = o.workers || Math.max(1, CORES - 1);
  if (!optPool || optPool.n !== nw) { optPool?.terminate(); optPool = new Pool(ENGINE_SRC, nw, initFiles); }
  $("#optLog").textContent = "";
  if (structOnly) optLog("carbon rods and hinge stations of the design as it is");
  else optLog(`optimiser: ${nw} workers, objective trimmed L/D (lifting line, lib/estimate.scad); bay "${o.bay}", yaw >= ${o.yawMin}, hinge >= ${o.hingeMin} mm`);
  const snip = snippet(o);
  let n = 0;
  const t0 = performance.now();
  const ctl = { stop: false };
  optRun = ctl;
  $("#optRun").disabled = true; $("#optStop").hidden = false; $("#optApply").hidden = true; $("#optLog").hidden = false; $("#optProg").textContent = "";
  const evalState = async (s) => {
    const text = designText(stateOverrides(s));
    const r = await optPool.run({ type: "opt", path: WORK_PATH, text, snippet: snip, values: ["__opt"] });
    n++;
    $("#optProg").textContent = `${n} designs evaluated · ${(n / ((performance.now() - t0) / 1000)).toFixed(1)}/s`;
    return r.values.__opt;
  };
  try {
    if (structOnly) {
      $("#optMove").textContent = "carbon rods and hinges";
      const struct = await optStructure({}, { rods: o.rods, hinges: o.hinges }, ctl), any = Object.keys(struct.ov).length > 0;
      state.optBest = { struct, bal: any && !ctl.stop && fits(o) ? await optBalance(struct.ov) : {} }; $("#optApply").hidden = !any;
      optLog(any ? 'done: "Use the result" writes them into the design' : "done: nothing to change");
      return;
    }
    const res = await optimize({ start, cand, o, evalState, log: optLog, stopped: () => ctl.stop,
      progress: (p) => { $("#optMove").textContent = `round ${p.round}: ${p.move} (${p.n} candidates)`; } });
    if (res.res.s > 0 && !ctl.stop && (o.rods !== false || o.hinges !== false)) {
      $("#optMove").textContent = "carbon rods and hinges";
      res.struct = await optStructure(shapeOverrides(res), o, ctl).catch((e) => { optLog(`carbon rods and hinges: not done (${e.message})`); return null; });
    }
    if (res.res.s > 0 && !ctl.stop && fits(o)) res.bal = await optBalance({ ...shapeOverrides(res), ...res.struct?.ov }).catch((e) => { optLog(`balance: not checked (${e.message})`); return {}; });
    state.optBest = res;
    $("#optApply").hidden = !(res.res.s > 0);
    optLog(res.res.s > 0 ? `done: L/D ${res.res.r.ld.toFixed(2)} - "Use the result" writes it into the design` : `done: no feasible design found - the closest one still misses: ${res.res.why}`);
  } catch (e) {
    optLog("error: " + e.message);
  } finally {
    optRun = null;
    $("#optRun").disabled = false; $("#optStop").hidden = true; $("#optMove").textContent = "";
  }
}
const fits = (o) => o.bay === "design" && o.autoNose;      // (else the battery may sit elsewhere: the user's choice)
// the parameters of the search's result
function shapeOverrides(b) {
  const ov = stateOverrides(b.best);
  if (state.opt.fixDihedral === null || state.opt.fixDihedral === undefined) ov.dihedral = String(+b.res.r.dihedral.toFixed(1));
  // the balance the result assumes: its static margin is the target, the battery sits there
  ov.target_sm = String(+b.res.r.sm.toFixed(1));
  if (state.opt.bay === "design") ov.battery_pos = '"target"';
  return ov;
}
function applyOpt() {
  const b = state.optBest;
  if (!b) return;
  const ov = { ...(b.best ? shapeOverrides(b) : {}), ...b.struct?.ov, ...b.bal };
  for (const [k, v] of Object.entries(ov)) write(k, v);
  state.optDone = designKey();
  persist(); renderParams(); scheduleEval(0);
  $("#optApply").hidden = true; $("#optProg").textContent = "The result is in the design.";
  optLog(`applied: ${Object.keys(ov).join(", ")}`);
}

// ---------------------------------------------------------------- STL export: a preview window per printed part
function partJobs() {
  const jobs = [];
  for (const [p, sided] of state.parts) for (const side of sided ? ["left", "right"] : [null]) jobs.push({ part: p, side, name: side ? `${p}_${side}` : p });
  return jobs;
}
const PART_GROUPS = [["Wing", /^(wing|root|mid\d*|outer|flap|tip|winglet)/], ["Control surfaces and servos", /^(elevon|flaperon|servo|hinge|horn)/], ["Fuselage, hatches and joiner", /./]];
const kb = (n) => (n > 1e6 ? (n / 1e6).toFixed(1) + " MB" : (n / 1e3).toFixed(0) + " kB");
// what the parts depend on: the design without its name and title, and the library files
let filesRev = 0;
const partsKey = () => filesRev + "\n" + generateDesign({ name: "parts", base: state.base, title: "", overrides: state.overrides, params: state.params, files: FILES, catalog, blocks: state.blocks });
let partPool = null, partViewer = null, exporting = false;
const previews = { key: null, src: new Map(), view: new Map() };      // part name -> meshes of its outer shape; -> PartPreview
const cell = (name, cls) => document.querySelector(`#x-${CSS.escape(name)} .${cls}`);
const partSource = (name) => (state.stls.has(name) ? { stl: state.stls.get(name) } : previews.src.get(name));

// STLs of an earlier state of the design are dropped: they would no longer fit the other parts
function dropOldStls() {
  if (!state.stls.size || state.stlKey === partsKey()) return;
  state.stls.clear();
  $("#expProg").textContent = "the design changed: its parts must be made again";
}
const chosenParts = () => new Set([...document.querySelectorAll("#expList .pcard input:checked")].map((c) => c.value));
function exportButton() {
  const n = chosenParts().size, all = document.querySelectorAll("#expList .pcard input").length;
  $("#expAll").checked = n === all; $("#expAll").indeterminate = n > 0 && n < all;
  $("#expRun").textContent = exporting ? "Making the parts…" : n === all ? "Download all parts" : `Download ${n} part${n === 1 ? "" : "s"}`;
  $("#expRun").disabled = exporting || !n || (!!printTarget().slicer && !state.last);
  $("#expPrinter").disabled = $("#expFormat").disabled = exporting;
}
// The design's printer (its build volume) decides the download: a project for its brand's slicer (for the exact model chosen here, remembered
// per brand) or, as the second choice, the STL files; a printer of another brand gets the STL files, without a choice.
const printTarget = () => { const [slicer, printer] = $("#expPrinter").value.split(":"); return printer && $("#expFormat").value === "project" ? { slicer, printer } : {}; };
let printersFor = null;
function renderPrinters() {
  const bed = state.last?.values.bed, sel = $("#expPrinter");
  if (exporting || !bed || printersFor === String(bed)) return;
  printersFor = String(bed);
  const has = printersOf(bed, SLICERS), slicer = Object.keys(has)[0];
  sel.replaceChildren(...Object.entries(has).flatMap(([s, names]) => names.map((p) => el("option", { value: `${s}:${p}` }, `${SLICER_UI[s].brand} ${p}`))));
  if (slicer) {
    sel.value = `${slicer}:${localStorage.getItem(SLICER_UI[slicer].store)}`;
    if (!sel.value) sel.value = `${slicer}:${printerFor(bed, SLICERS[slicer])}`;
  }
  showTarget();
}
function showTarget() {
  const t = printTarget(), slicer = $("#expPrinter").value.split(":")[0];
  if (slicer) $("#expFormat").options[0].textContent = SLICER_UI[slicer].project;
  $("#expFormatRow").hidden = !slicer; $("#expPrinterRow").hidden = !t.slicer;
  $("#expWhat").textContent = t.slicer ? SLICER_UI[t.slicer].what : "You get a ZIP with one STL file per part, the design file and its report. You set up the plates and print settings in your slicer yourself.";
  exportButton();
}
function renderExportList() {
  const box = $("#expList"), jobs = partJobs(), sig = jobs.map((j) => j.name).join(",");
  if (box.dataset.sig === sig) return;
  const off = new Set([...box.querySelectorAll(".pcard input:not(:checked)")].map((c) => c.value));
  box.dataset.sig = sig; box.textContent = ""; previews.view.clear();
  const left = new Set(jobs);
  for (const [title, re] of PART_GROUPS) {
    const js = jobs.filter((j) => left.has(j) && re.test(j.part));
    js.forEach((j) => left.delete(j));
    if (!js.length) continue;
    box.append(el("h4", {}, title), el("div", { class: "pgrid" }, js.map((j) => {
      const canvas = el("canvas", { title: "drag to turn, click to enlarge", role: "img", "aria-label": `preview of ${j.name}` });
      const pv = new PartPreview(canvas, /^(body|hatch)_/.test(j.name) ? Math.PI - 0.5 : -0.5); previews.view.set(j.name, pv);   // (the fuselage from above: the fin's groove, the hatch)
      canvas.addEventListener("click", () => { if (!pv.moved) enlarge(j.name); });
      const cb = el("input", { type: "checkbox", value: j.name, onchange: exportButton }); cb.checked = !off.has(j.name);
      return el("div", { class: "pcard", id: `x-${j.name}` }, el("label", {}, cb, el("b", {}, j.name.replace(/_/g, " "))), canvas,
        el("div", { class: "dims" }, "\u00a0"), el("div", { class: "pfoot" }, el("span", { class: "st" }), el("button", { class: "dl", hidden: true, title: "download this STL", onclick: () => state.stls.has(j.name) && download(`${j.name}.stl`, new Blob([state.stls.get(j.name)], { type: "model/stl" })) }, "STL")));
    })));
  }
  exportButton();
}
function drawPart(name) {
  const pv = previews.view.get(name), src = partSource(name), stl = state.stls.get(name);
  if (!pv) return;
  cell(name, "dl").hidden = !stl;
  if (!src) return;
  if (pv.source?.stl !== src.stl || pv.source?.meshes !== src.meshes) {
    pv.set(src);
    const s = partSize(src), bed = state.last?.values.bed;
    cell(name, "dims").textContent = s ? `${s[0].toFixed(0)} × ${s[1].toFixed(0)} mm, ${s[2].toFixed(0)} mm high` : "empty";
    cell(name, "dims").classList.toggle("bad", !!(s && bed && s[2] > bed[2] + 0.01));
  }
}
// the Print step: the list, and the previews that are missing (left parts first; the engine needs 2-3 s per part and worker)
function showExport() {
  dropOldStls();
  if (!state.last || $("#t-export").hidden) return;
  renderPrinters(); renderExportList();
  const key = partsKey(), text = designText();
  if (previews.key !== key) {
    previews.key = key; previews.src.clear(); partPool?.cancel(); previews.busy = false;
    for (const pv of previews.view.values()) pv.canvas.classList.add("old");
    if (!exporting) for (const j of partJobs()) cell(j.name, "st").textContent = "";
  }
  const jobs = partJobs().filter((j) => !partSource(j.name));
  for (const j of partJobs()) if (partSource(j.name)) { drawPart(j.name); previews.view.get(j.name).canvas.classList.remove("old"); }
  if (previews.busy || exporting || !jobs.length) return;
  previews.busy = true;
  partPool ??= new Pool(ENGINE_SRC, Math.max(1, Math.min(6, CORES - 2)), initFiles);
  jobs.sort((a, b) => (a.side === "right") - (b.side === "right"));
  Promise.all(jobs.map(async (j) => {
    const card = $(`#x-${CSS.escape(j.name)}`), done = () => { if (previews.key === key) card.classList.remove("drawing"); };
    cell(j.name, "st").textContent = "preview…"; card.classList.add("drawing");
    try {
      const r = await partPool.run({ type: "eval", path: WORK_PATH, text, part: j.part, side: j.side || "left", mode: "capture", cuts: true, values: [] });
      if (previews.key !== key) return;
      previews.src.set(j.name, { meshes: r.meshes });
      if (cell(j.name, "st")?.textContent === "preview…") cell(j.name, "st").textContent = "";
      drawPart(j.name); previews.view.get(j.name)?.canvas.classList.remove("old"); done();
    } catch (e) { done(); if (e.message !== "cancelled" && previews.key === key && cell(j.name, "st")) cell(j.name, "st").textContent = "no preview: " + e.message; }
  })).then(() => { if (previews.key === key) previews.busy = false; });
}
function enlarge(name) {
  const src = partSource(name);
  if (!src) return;
  $("#partDlg").showModal();
  partViewer ??= new Viewer($("#partView"));
  partViewer.resize();
  $("#partName").textContent = name;
  const s = partSize(src);
  $("#partInfo").textContent = `${s ? `${s.map((v) => v.toFixed(1)).join(" × ")} mm · ` : ""}${src.stl ? "the exported STL" : "preview (the vase-mode parts: their outer shape; slits, ribs and holes appear in the STL)"}`;
  if (src.stl) partViewer.setStls([{ name, buf: src.stl }]); else partViewer.setMeshes(src.meshes);
}
// the chosen parts as STLs (those that are not made yet), then the ZIP or project
// makes the chosen parts and downloads them: deliver = downloadZip or downloadProject (-> what to say about it)
async function exportStl(deliver) {
  if (exporting) return;
  const exact = $("#expExact").checked;
  if (state.stlExact !== exact) state.stls.clear();              // (the other way of making them)
  dropOldStls(); renderExportList();
  const chosen = chosenParts(), wanted = partJobs().filter((j) => chosen.has(j.name)), jobs = wanted.filter((j) => !state.stls.has(j.name));
  if (!wanted.length) return;
  if (!jobs.length) {
    exporting = true; exportButton();
    try { $("#expProg").textContent = await deliver(chosen); } catch (e) { $("#expProg").textContent = `FAILED: ${e.message}`; }
    exporting = false; exportButton(); return;
  }
  state.stlExact = exact;
  exporting = true;
  partPool?.cancel(); previews.busy = false;                     // the export draws the parts itself
  exportButton();
  const nStl = Math.max(1, Math.min(parseInt($("#expWorkers").value, 10) || 2, 8));
  if (!stlPool || stlPool.n !== nStl) { stlPool?.terminate(); stlPool = new Pool(STL_SRC, nStl); }
  const csgPool = optPool && optPool.n >= 2 ? optPool : (optPool = new Pool(ENGINE_SRC, Math.max(2, CORES - 1), initFiles));
  const text = designText(), key = partsKey();
  state.stlKey = key;
  const t0 = performance.now(), secs = () => ((performance.now() - t0) / 1000).toFixed(0);
  let done = 0, failed = 0;
  const current = () => partsKey() === key;                      // the design was not changed meanwhile
  const say = (j, t, title) => { const c = cell(j.name, "st"); if (c) { c.textContent = t; if (title !== undefined) c.title = title; } };
  const one = async (j) => {
    try {
      say(j, exact ? "OpenSCAD…" : "evaluating…", "");
      let r, csgMs = 0;
      if (exact) {
        // reference path: OpenSCAD evaluates the design file itself (slow: minutes per part)
        r = await stlPool.run({ name: j.name, files: { ...FILES, [WORK_PATH]: text }, main: WORK_PATH, defines: { part: j.part, side: j.side || "left" } });
      } else {
        const c = await csgPool.run({ type: "eval", path: WORK_PATH, text, part: j.part, side: j.side || "left", mode: "csg" });
        if (!current()) return say(j, "");
        csgMs = c.ms; say(j, "rendering…");
        r = await stlPool.run({ name: j.name, scad: c.csg });
      }
      if (!current()) return say(j, "");
      state.stls.set(j.name, r.stl);
      done++;
      say(j, `✓ ${kb(r.stl.byteLength)} · ${((csgMs + r.ms) / 1000).toFixed(1)} s`, (r.log || []).join("\n"));
      drawPart(j.name); previews.view.get(j.name)?.canvas.classList.remove("old");
      $("#expProg").textContent = `${done} / ${jobs.length} parts · ${secs()} s`;
    } catch (e) { failed++; say(j, "FAILED: " + e.message, (e.data?.log || []).join("\n")); }
  };
  $("#expProg").textContent = `0 / ${jobs.length} parts`;
  await Promise.all(jobs.map(one));
  const same = current();
  if (!same) dropOldStls();
  const took = secs(); let said = ""; if (same && !failed) try { said = await deliver(chosen); } catch (e) { said = `FAILED: ${e.message}`; }
  exporting = false; exportButton(); renderSteps();
  $("#expProg").textContent = !same ? "the design changed meanwhile: press the button again"
    : failed ? `${failed} of ${jobs.length} parts failed: press the button to try them again, or untick them` : `${said} · ${took} s`;
  showExport();                                                  // previews of the parts left out
}
async function downloadZip(chosen) {
  const files = [];
  const name = state.name;
  let note = "";
  for (const [n, buf] of state.stls) if (chosen.has(n)) files.push({ name: `${name}/stl/${n}.stl`, data: new Uint8Array(buf) });
  files.push({ name: `${name}/${name}.scad`, data: designText() });
  if (state.last) try {
    const r = await buildReport();
    files.push({ name: `${name}/report.txt`, data: r.text() }, { name: `${name}/report.html`, data: r.html }, { name: `${name}/report.pdf`, data: r.pdf() });
  } catch (e) { note = ` (without the report: ${e.message})`; }
  files.push({ name: `${name}/README.txt`, data:
    `Design "${name}" from the FlyingWing web designer (${BUILD_INFO}).\n\n` +
    `${name}.scad  the design: put it into designs/ of the repository (it includes ${state.base.replace("designs/", "")})\n` +
    `             and build it there:  make DESIGN=designs/${name}.scad\n` +
    `stl/         the printable parts (OpenSCAD ${"2025.07"} WebAssembly, Manifold backend)\n` +
    `report.html  the design report: key figures, weights, performance, stability, charts, parts, all parameters\n` +
    `             (also report.pdf, and report.txt as plain text)\n` });
  download(`${name}.zip`, zip(files));
  return `${chosen.size} part${chosen.size > 1 ? "s" : ""} in ${name}.zip${note}`;
}
// the slicers' projects: the printers' brand, where the model chosen is kept, what comes out
const SLICER_UI = {
  bambu: { brand: "Bambu Lab", store: "fw-printer", project: "Bambu Studio project", what: "You get a Bambu Studio project (.3mf): open it and slice. All parts are on print plates, with their print settings." },
  prusa: { brand: "Prusa", store: "fw-prusa", project: "PrusaSlicer project", what: "You get PrusaSlicer projects (.3mf, one per material, for version 2.9 or later): open them and slice. The parts are on beds, with their print settings." },
};
const downloadProject = ({ slicer, printer }) => async (chosen) => {
  $("#expProg").textContent = "arranging the print plates…";
  const parts = partJobs().filter((j) => chosen.has(j.name)).map((j) => ({ name: j.name, stl: state.stls.get(j.name) }));
  const pool = new Pool(PLATES_SRC, 1);                          // (a worker of its own, closed again: the meshes take much memory)
  try {
    const r = await pool.run({ slicer, name: state.name, parts, v: Object.fromEntries(SLICERS.values.map((n) => [n, state.last.values[n]])), printer });
    let files = r.files.map((f) => f.name);
    if (slicer === "prusa" && files.length > 1) {                  // (one project per material: together in a ZIP)
      const list = [];
      for (const f of r.files) list.push({ name: `${state.name}_prusa/${f.name}`, data: new Uint8Array(await f.blob.arrayBuffer()) });
      files = [`${state.name}_prusa.zip`]; download(files[0], zip(list));
    } else for (const f of r.files) download(f.name, f.blob);
    const what = slicer === "prusa" ? `${r.files.length} PrusaSlicer project${r.files.length > 1 ? "s" : ""} (${r.plates.length} beds)` : `${r.plates.length} print plates`;
    return `${what} for the ${printer} in ${files.join(" and ")}${r.notes.length ? ` - ⚠ ${r.notes.join("; ")}` : ""}`;
  } finally { pool.terminate(); }
};

// ---------------------------------------------------------------- tabs, toolbar, startup
let server = null;
// name: summary, optimise, export, help; report (within Design); opt, server: Optimise with Quick or Thorough chosen
function showTab(name) {
  if (name === "opt" || name === "server") { $(`#optHow input[value=${name}]`).checked = true; name = "optimise"; }
  if (name === "optimise") {
    const how = $("#optHow input:checked").value;
    $("#t-opt").hidden = how !== "opt"; $("#t-server").hidden = how !== "server";
    localStorage.setItem("fw-optimise", how);
  }
  $("#tip").hidden = true;
  const step = name === "report" ? "summary" : name;
  for (const b of document.querySelectorAll("#tabs button")) { b.classList.toggle("on", b.dataset.tab === step); if (b.dataset.tab === step) b.setAttribute("aria-current", "step"); else b.removeAttribute("aria-current"); }
  for (const t of document.querySelectorAll(".tab")) t.hidden = t.id !== `t-${name}`;
  document.querySelector("main").classList.toggle("wide", name === "report" || name === "export");      // these need the room of the 3D view
  $("#paneRight").textContent = { summary: "Analysis", report: "Report", optimise: "Optimise", export: "Print", help: "Help" }[name];
  if (name === "optimise" && !$("#t-server").hidden) server?.renderTarget();
  if (name === "report") showReport();
  if (name === "summary") showFigures();
  if (name === "export") showExport();
}
// the menus (File, …): one at a time, closed by a click elsewhere, by Esc or by one of their buttons
function initMenus() {
  const menus = [...document.querySelectorAll("details.menu")];
  document.addEventListener("click", (e) => { for (const m of menus) if (!m.contains(e.target) || e.target.closest(".pop button")) m.open = false; });
  document.addEventListener("keydown", (e) => { if (e.key === "Escape") for (const m of menus) if (m.open) { m.open = false; m.querySelector("summary").focus(); } });
}
function init() {
  // (a pane hidden on a phone has no size: its part previews are drawn when it is shown)
  initPanes(document.querySelector("main"), (pane) => { $("#tip").hidden = true; if (pane === "right") for (const pv of previews.view.values()) pv.draw(); });
  const toResults = () => { if ($("#status").className === "warn" || $("#status").className === "err") { showTab("summary"); showPane("right"); } };
  $("#status").onclick = toResults;
  $("#buildInfo").textContent = BUILD_INFO;
  // the wizard checks each configuration: the design report in the optimiser's worker pool, no geometry
  const wizardEval = async (base, overrides, front = false) => {
    enginePool();
    const params = designParams(FILES, base).params;
    const text = generateDesign({ name: "wizard", base, title: "", overrides, params, files: FILES, catalog });
    const r = await optPool.run({ type: "eval", path: WORK_PATH, text: `${text}\n${LAT_SNIPPET}`, part: "none", mode: "report", values: BALANCE_VALUES, lat: true }, [], front);
    return { np: r.lat.NP, cg0: r.lat.CG0, values: r.values, fails: cleanLines(r.echo.filter(isFail)) };
  };
  $("#wizardBtn").onclick = () => openWizard({ files: FILES, designs, el, evaluate: wizardEval, current: { name: state.name, span: parseFloat(state.overrides.span ?? state.params.find((p) => p.name === "span")?.expr) },
    onClose: () => { if (!optRun) optPool?.cancel(); },        // (its remaining checks: the optimiser would wait behind them)
    onCreate: (r) => {
      if (state.params.some(isChanged) && !confirm("Start the new design? It replaces the present one (to keep that: Cancel, then File, Save the design).")) return;
      state.base = r.base; state.overrides = r.overrides; state.name = r.name; state.title = r.title; state.blocks = "";
      $("#dname").value = state.name; $("#dtitle").value = state.title;
      state.stls.clear();
      startHere(); loadBase(); renderParams(); renderOpt(); state.keepView = false; scheduleEval(0); showTab("summary"); showPane(layout() === "one" ? "view" : "right");
    } });
  $("#dname").value = state.name;
  $("#dname").onchange = (e) => { state.name = e.target.value.replace(/[^\w-]/g, "_") || "my_wing"; e.target.value = state.name; persist(); $("#scadText").textContent = designText(); };
  $("#dtitle").value = state.title;
  $("#dtitle").onchange = (e) => { state.title = e.target.value; persist(); $("#scadText").textContent = designText(); };
  $("#resetBtn").onclick = () => { if (confirm("Undo all changes since the design was made or opened?")) { state.overrides = { ...state.start }; persist(); renderParams(); scheduleEval(0); } };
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
      startHere();
      renderParams(); renderOpt(); state.keepView = false; scheduleEval(0);
    } catch (err) { alert("Cannot open the design: " + err.message); }
    e.target.value = "";
  };
  $("#pfilter").oninput = () => renderParams();
  $("#pchanged").onchange = () => renderParams();
  for (const b of document.querySelectorAll("#tabs button")) b.onclick = () => { showTab(b.dataset.tab); showPane("right"); };
  for (const b of document.querySelectorAll("[data-cam]")) b.onclick = () => viewer.view(b.dataset.cam);
  for (const [v, t] of VIEWS) $("#view").append(el("option", { value: v }, t));
  $("#view").value = state.view;
  $("#view").onchange = (e) => { state.view = e.target.value; persist(); state.keepView = false; scheduleEval(0); };
  $("#ortho").onchange = (e) => viewer.setOrtho(e.target.checked);
  $("#wire").onchange = (e) => viewer.setWire(e.target.checked);
  $("#grid").onchange = (e) => viewer.setGrid(e.target.checked);
  $("#png").onclick = () => { const a = el("a", { href: viewer.screenshot(), download: `${state.name}_${state.view}.png` }); a.click(); };
  $("#copyScad").onclick = () => navigator.clipboard.writeText(designText());
  $("#viewReport").onclick = () => showTab("report");
  $("#reportBack").onclick = () => showTab("summary");
  $("#nextPrint").onclick = () => showTab("export");
  $("#optHow").onchange = () => showTab("optimise");
  if (localStorage.getItem("fw-optimise") === "server") $("#optHow input[value=server]").checked = true;
  initMenus();
  $("#dlReport").onclick = () => downloadReport("txt");
  $("#dlReportHtml").onclick = () => downloadReport("html");
  $("#dlReportPdf").onclick = () => downloadReport("pdf");
  $("#optRun").onclick = () => startOpt();
  $("#optStop").onclick = () => { if (optRun) optRun.stop = true; };
  $("#optApply").onclick = applyOpt;
  $("#expRun").onclick = () => { const t = printTarget(); exportStl(t.slicer ? downloadProject(t) : downloadZip); };
  $("#expFormat").value = localStorage.getItem("fw-format") === "stl" ? "stl" : "project";
  $("#expFormat").onchange = (e) => { localStorage.setItem("fw-format", e.target.value); showTarget(); };
  $("#expPrinter").onchange = () => { const t = printTarget(); if (t.slicer) localStorage.setItem(SLICER_UI[t.slicer].store, t.printer); showTarget(); };
  $("#expAll").onchange = (e) => { for (const c of document.querySelectorAll("#expList .pcard input")) c.checked = e.target.checked; exportButton(); };
  $("#partClose").onclick = () => $("#partDlg").close();
  for (const b of document.querySelectorAll("[data-pcam]")) b.onclick = () => partViewer?.view(b.dataset.pcam);
  $("#partDlg").addEventListener("close", () => partViewer?.clear());
  initTips();
  $("#expWorkers").value = Math.max(1, Math.min(matchMedia("(pointer: coarse)").matches ? 2 : 4, Math.floor(CORES / 2)));   // (a phone or tablet: little memory for a page)
  loadBase();
  renderParams();
  renderOpt();
  server = initServer({ $, el, state, designText, replaceFiles, openDesign, download, setup: SETUP, showTab });
  showTab("summary");
  scheduleEval(0);
  if (!saved) $("#wizardBtn").click();     // first visit: the wizard
}
init();
