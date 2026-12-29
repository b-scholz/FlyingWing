// =====================================================================
//  FlyingWing designer - the browser application
// =====================================================================
//  State: a base design (designs/*.scad) + overrides {parameter: OpenSCAD expression}. Every edit
//  regenerates the design file (model.js) and re-runs it in the engine worker (JS OpenSCAD engine):
//  report, key figures, checks and the 3D preview. The optimiser runs candidate designs in a pool of
//  engine workers. The STL export evaluates each part to CSG in the engine and renders it with
//  OpenSCAD compiled to WebAssembly (Manifold) in a pool of STL workers.
// =====================================================================
import { ENGINE_SRC, STL_SRC, FILES, BUILD_INFO, SETUP } from "virtual:bundle";
import { Viewer, PartPreview, partSize, snapshot } from "./viewer.js";
import { Pool } from "./pool.js";
import { designParams, designChain, airfoilCatalog, parseAirfoils, airfoilsExpr, generateDesign, importDesign, currentNames } from "./model.js";
import { optimizeStructure } from "./structure.js";
import { DEFAULTS as OPT_DEFAULTS, snippet, interpret, feasible, optimize, stateOverrides, startState } from "./optimizer.js";
import { zip } from "./zip.js";
import REPORT_SCAD from "../../tools/report_data.scad";
import { reportData, performance as flightPerformance, reportMarkdown } from "./report_data.js";
import { reportCharts, figSvg } from "./report_charts.js";
import { ASSUME, estimates } from "./flight.js";
import { circleFig, windFig, enduranceFig, weightFig, rangeFig, loadsFig, servoFig, changeFig } from "./flight_figs.js";
import { reportHtml, reportPdf, reportText } from "./report_doc.js";
import { tiles, handling, balanceFig, marginFig, speedFig, polarFig, glideFig, stallFig, massFig, printFitFig } from "./dashboard.js";
import { CHECK_GROUPS, cleanLines, isFail, isWarn, parseChecks, printFit } from "./checks.js";
import { BALANCE_VALUES, balance as balanceDesign, controlPartners, openWizard } from "./wizard.js";
import { initServer } from "./server.js";
import { initPanes } from "./panes.js";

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
  view: VIEWS.some(([v]) => v === saved?.view) ? saved.view : "assembly",
  opt: { ...OPT_DEFAULTS, ...(saved?.opt || {}) },
  optExtra: saved?.optExtra || {},
  params: [], chain: [],
  last: null,            // last engine result
  parts: [],
  stls: new Map(),       // name -> ArrayBuffer
};
function persist() {
  localStorage.setItem("fw-designer", JSON.stringify({ base: state.base, name: state.name, title: state.title, overrides: state.overrides, blocks: state.blocks,
    view: state.view, opt: state.opt, optExtra: state.optExtra }));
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
  repPool?.terminate(); repPool = null; repDoc = null; repNum = null;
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
  // settings that need each other change together (flaperons: fuselage servos; fuselage servos: a surface from the root)
  const base = (n) => state.params.find((q) => q.name === n)?.expr;
  const also = controlPartners(name, text, (n) => state.overrides[n] ?? base(n));
  for (const [n, x] of Object.entries(also)) if (base(n)?.trim() === x) delete state.overrides[n]; else state.overrides[n] = x;
  persist();
  renderParamRow(name);
  for (const n of Object.keys(also)) renderParamRow(n);
  const list = Object.entries(also).map(([n, x]) => `${n} = ${x}`).join(", ");
  $("#paramNote").textContent = list ? `${name} = ${text.trim()} also set ${list}` : "";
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
  waiting(true, "#viewWait", ...($("#dash").dataset.key === text ? [] : ["#sumWait"]), ...($("#reportFrame").dataset.key === text ? [] : ["#repWait"]));
  const t0 = performance.now();
  try {
    const r = await preview.run({ type: "eval", path: WORK_PATH, text, part: state.view, side: "left", mode: "capture", cuts: state.view === "exploded", values: [...SUMMARY_NAMES, "ALL_PARTS", "bed"] });
    if (seq !== evalSeq) return;
    state.last = r;
    state.parts = r.parts || [];
    viewer.setMeshes(r.meshes, { keepView: state.keepView });
    waiting(false, "#viewWait");
    state.keepView = true;
    renderSummary(r);
    renderReport(r);
    showExport();
    const st = viewer.stats();
    $("#vstat").textContent = `${(st.triangles / 1000).toFixed(0)}k triangles · engine ${(r.ms / 1000).toFixed(1)} s`;
    const fails = r.echo.filter(isFail).length;
    setStatus(fails ? `${fails} check${fails > 1 ? "s" : ""} failed` : `ok · ${((performance.now() - t0) / 1000).toFixed(1)} s`, fails ? "warn" : "ok");
  } catch (e) {
    if (e.message === "cancelled" || seq !== evalSeq) return;
    setStatus("error", "err"); waiting(false);
    $("#reportText").textContent = e.message;
    $("#checks").textContent = "";
    $("#checks").append(el("div", { class: "chk fail" }, "Design error: " + e.message));
    showTab("summary");
  }
}
// the turning symbols over the 3D view, the Summary's pictures and the report (index.html shows them from the start)
function waiting(on, ...ids) { for (const id of ids.length ? ids : ["#viewWait", "#sumWait", "#repWait"]) $(id).hidden = !on; }
function setStatus(t, cls) { const s = $("#status"); s.textContent = t; s.className = cls || ""; }

// the Summary tab: the verdict of the design checks, the key figures as pictures (dashboard.js), every number and check below
function renderSummary(r) {
  const lines = cleanLines(r.echo), checks = parseChecks(lines), by = (s) => checks.filter((c) => c.status === s), bad = by("failed"), warn = by("warning"), good = by("ok");
  const card = (c, cls, icon) => el("div", { class: `chk ${cls}` }, el("b", {}, `${icon} ${c.title}`), el("ul", {}, c.details.map((d) => el("li", { class: isFail(d) || isWarn(d) ? "hot" : null }, d))));
  const ch = $("#checks");
  ch.textContent = "";
  ch.append(el("div", { class: `verdict ${bad.length ? "bad" : "good"}` }, el("b", {}, bad.length ? `✕ ${bad.length} design check${bad.length > 1 ? "s" : ""} failed` : "✓ All design checks pass"),
    el("span", {}, `${good.length} passed${warn.length ? `, ${warn.length} warning${warn.length > 1 ? "s" : ""}` : ""}`)));
  for (const c of bad) ch.append(card(c, "fail", "✕"));
  for (const c of warn) ch.append(card(c, "warnl", "!"));
  const V = r.values, box = $("#figures"), open = new Set([...box.querySelectorAll("details[open]")].map((d) => d.dataset.k));
  box.textContent = "";
  const values = el("details", { "data-k": "values", open: open.has("values") }, el("summary", {}, "All key figures as a table"));
  for (const [g, rows] of SUMMARY) {
    const t = el("table", { class: "fig" }, el("tr", {}, el("th", { colspan: 3 }, g)));
    for (const [n, label, unit, f] of rows) {
      let v = n === "@load" ? V.AUW / (V.AREA / 1e4) : V[n];
      if (f && typeof v === "number") v = f(v);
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
// the carbon rods' strength, with what it leaves out
const rodNote = (E) => { const L = E.loads, weak = L.worst.factor < ASSUME.sf; return el("p", { class: "hint" }, el("b", {}, `${weak ? "! " : ""}The carbon rods hold the hardest case with a factor of ${L.worst.factor.toFixed(1)}`), ` (${ASSUME.sf} is needed; ${L.worst.name}, simple beam theory). Joints and the printed shell usually fail earlier: check them with the FEM (Local server tab).`); };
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
      group("loads", "Loads and servos", fig(loadsFig(E, W), "load factor over airspeed"), rodNote(E), fig(servoFig(E, W), "servo torque over airspeed")),
      group("mass", "Weight and printing", fig(massFig(D, W), "masses"), fig(weightFig(D, P, W), "airspeeds over the all-up weight"), printFit(lines).length ? fig(printFitFig(D, lines, W), "print heights") : null));
    box.dataset.key = text; box.classList.remove("old"); waiting(false, "#sumWait");
  } catch (e) { if (e.message !== "cancelled" && designText() === text) { waiting(false, "#sumWait"); box.classList.remove("old"); box.textContent = ""; box.append(el("p", { class: "hint" }, `no figures: ${e.message}`)); } }
}
// hover texts of the figures (figSvg: data-tip)
function initTips() {
  const tip = $("#tip");
  document.addEventListener("pointermove", (e) => {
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
    const [{ D, P, E }, ...pics] = await Promise.all([numbers,
      ...REPORT_VIEWS.map(([part]) => repPool.run({ type: "eval", path: WORK_PATH, text, part, side: "left", mode: "capture", values: [] }))]);
    const lines = cleanLines(last.echo), d = new Date(), two = (n) => String(n).padStart(2, "0");
    const md = reportMarkdown(D, { design, text, bases, parts, lines, est: E,
      stamp: `Generated ${d.getFullYear()}-${two(d.getMonth() + 1)}-${two(d.getDate())} from \`${design}\`${state.title ? ` (${state.title})` : ""} by the web designer (${BUILD_INFO}).`,
      fails: lines.filter(isFail), warns: lines.filter(isWarn) });
    const figs = reportCharts(D, P, lines, E);
    REPORT_VIEWS.forEach(([part, cam], i) => { const p = snapshot(pics[i].meshes, cam); if (p) figs[`${part}.png`] = p; });
    return { html: reportHtml(md, figs, { title: `${name}: design report` }), pdf: () => reportPdf(md, figs, { name }), text: () => reportText(md) };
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
const optStructure = (ov, o, ctl) => optimizeStructure({ ov, want: { rods: o.rods !== false, hinges: o.hinges !== false }, log: optLog, stopped: () => ctl.stop, designOf: designText, batch: optPool.n,
  evalText: (text, name = "STR_TXT") => optPool.run({ type: "opt", path: WORK_PATH, text, snippet: "", values: [name] }).then((r) => r.values[name]),
  numbers: (v) => optPool.run({ type: "opt", path: WORK_PATH, text: designText(v), snippet: `${REPORT_SCAD}\nRD_TXT = str(RD);`, values: ["RD_TXT"] }).then((r) => reportData(r.values.RD_TXT, state.name)),
  failures: (v) => optPool.run({ type: "eval", path: WORK_PATH, text: designText(v), part: "none", mode: "report" }).then((r) => cleanLines(r.echo).filter(isFail)) });
// ... and the battery into the fuselage: with the result's shape and rods, the nose as long as the balance needs it (src/wizard.js: balance)
async function optBalance(ov) {
  $("#optMove").textContent = "balance: battery and nose";
  const value = (n) => ov[n] ?? state.overrides[n] ?? state.params.find((p) => p.name === n)?.expr;
  const b = await balanceDesign({ base: state.base, overrides: {}, notes: [], fuselageServos: /fuselage/.test(value("servo_place")) }, value("motor") === "true",
    (_, v) => optPool.run({ type: "eval", path: WORK_PATH, text: designText({ ...ov, ...v }), part: "none", mode: "report", values: BALANCE_VALUES }).then((r) => ({ values: r.values, fails: cleanLines(r.echo).filter(isFail) })), false, 1.5);
  for (const n of b.notes) optLog(n);
  return b.overrides;
}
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
  for (const [k, v] of Object.entries(ov)) {
    const p = state.params.find((q) => q.name === k);
    if (p && p.expr.trim() === v.trim()) delete state.overrides[k]; else state.overrides[k] = v;
  }
  persist(); renderParams(); scheduleEval(0);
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
  $("#expZip").disabled = true; $("#expProg").textContent = "the design changed: export again";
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
      const cb = el("input", { type: "checkbox", value: j.name }); cb.checked = !off.has(j.name);
      return el("div", { class: "pcard", id: `x-${j.name}` }, el("label", {}, cb, el("b", {}, j.name.replace(/_/g, " "))), canvas,
        el("div", { class: "dims" }, "\u00a0"), el("div", { class: "pfoot" }, el("span", { class: "st" }), el("button", { class: "dl", hidden: true, title: "download this STL", onclick: () => state.stls.has(j.name) && download(`${j.name}.stl`, new Blob([state.stls.get(j.name)], { type: "model/stl" })) }, "STL")));
    })));
  }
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
// the Export tab: the list, and the previews that are missing (left parts first; the engine needs 2-3 s per part and worker)
function showExport() {
  dropOldStls();
  if (!state.last || $("#t-export").hidden) return;
  renderExportList();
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
  $("#partInfo").textContent = `${s ? `${s.map((v) => v.toFixed(1)).join(" × ")} mm · ` : ""}${src.stl ? "the exported STL" : "outer shape (slits, ribs and holes appear after the export)"}`;
  if (src.stl) partViewer.setStls([{ name, buf: src.stl }]); else partViewer.setMeshes(src.meshes);
}
async function exportStl() {
  if (exporting) return;
  dropOldStls(); renderExportList();
  const chosen = new Set([...document.querySelectorAll("#expList .pcard input:checked")].map((c) => c.value));
  const jobs = partJobs().filter((j) => chosen.has(j.name));
  if (!jobs.length) return;
  exporting = true;
  partPool?.cancel(); previews.busy = false;                     // the export draws the parts itself
  $("#expRun").disabled = true;
  const exact = $("#expExact").checked;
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
  exporting = false;
  $("#expRun").disabled = false;
  const same = current();
  if (!same) dropOldStls();
  $("#expZip").disabled = state.stls.size === 0;
  $("#expProg").textContent = same ? `${done} / ${jobs.length} parts in ${secs()} s${failed ? `, ${failed} failed` : ""}` : "the design changed: export again";
  showExport();                                                  // previews of the parts left out
}
async function downloadZip() {
  const files = [];
  const name = state.name;
  for (const [n, buf] of state.stls) files.push({ name: `${name}/stl/${n}.stl`, data: new Uint8Array(buf) });
  files.push({ name: `${name}/${name}.scad`, data: designText() });
  if (state.last) try {
    const r = await buildReport();
    files.push({ name: `${name}/report.txt`, data: r.text() }, { name: `${name}/report.html`, data: r.html }, { name: `${name}/report.pdf`, data: r.pdf() });
  } catch (e) { $("#expProg").textContent = `ZIP without the report: ${e.message}`; }
  files.push({ name: `${name}/README.txt`, data:
    `Design "${name}" from the FlyingWing web designer (${BUILD_INFO}).\n\n` +
    `${name}.scad  the design: put it into designs/ of the repository (it includes ${state.base.replace("designs/", "")})\n` +
    `             and build it there:  make DESIGN=designs/${name}.scad\n` +
    `stl/         the printable parts (OpenSCAD ${"2025.07"} WebAssembly, Manifold backend)\n` +
    `report.html  the design report: key figures, weights, performance, stability, charts, parts, all parameters\n` +
    `             (also report.pdf, and report.txt as plain text)\n` });
  download(`${name}.zip`, zip(files));
}

// ---------------------------------------------------------------- tabs, toolbar, startup
let server = null;
function showTab(name) {
  if (name === "server") server?.renderTarget();
  $("#tip").hidden = true;
  for (const b of document.querySelectorAll("#tabs button")) b.classList.toggle("on", b.dataset.tab === name);
  for (const t of document.querySelectorAll(".tab")) t.hidden = t.id !== `t-${name}`;
  document.querySelector("main").classList.toggle("wide", name === "report" || name === "export");      // these need the room of the 3D view
  if (name === "report") showReport();
  if (name === "summary") showFigures();
  if (name === "export") showExport();
}
function init() {
  initPanes(document.querySelector("main"));
  $("#buildInfo").textContent = BUILD_INFO;
  // the wizard checks each configuration: the design report in the optimiser's worker pool, no geometry
  const wizardEval = async (base, overrides, front = false) => {
    const nw = Math.max(1, CORES - 1);
    if (!optPool || optPool.n < 2) { optPool?.terminate(); optPool = new Pool(ENGINE_SRC, nw, initFiles); }
    const params = designParams(FILES, base).params;
    const text = generateDesign({ name: "wizard", base, title: "", overrides, params, files: FILES, catalog });
    const r = await optPool.run({ type: "eval", path: WORK_PATH, text, part: "none", mode: "report", values: BALANCE_VALUES }, [], front);
    return { values: r.values, fails: cleanLines(r.echo.filter(isFail)) };
  };
  $("#wizardBtn").onclick = () => openWizard({ files: FILES, designs, el, evaluate: wizardEval, current: { name: state.name, span: parseFloat(state.overrides.span ?? state.params.find((p) => p.name === "span")?.expr) },
    onClose: () => { if (!optRun) optPool?.cancel(); },        // (its remaining checks: the optimiser would wait behind them)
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
  for (const [v, t] of VIEWS) $("#view").append(el("option", { value: v }, t));
  $("#view").value = state.view;
  $("#view").onchange = (e) => { state.view = e.target.value; persist(); state.keepView = false; scheduleEval(0); };
  $("#ortho").onchange = (e) => viewer.setOrtho(e.target.checked);
  $("#wire").onchange = (e) => viewer.setWire(e.target.checked);
  $("#grid").onchange = (e) => viewer.setGrid(e.target.checked);
  $("#png").onclick = () => { const a = el("a", { href: viewer.screenshot(), download: `${state.name}_${state.view}.png` }); a.click(); };
  $("#copyScad").onclick = () => navigator.clipboard.writeText(designText());
  $("#dlScad").onclick = () => download(`${state.name}.scad`, designText());
  $("#dlReport").onclick = () => downloadReport("txt");
  $("#dlReportHtml").onclick = () => downloadReport("html");
  $("#dlReportPdf").onclick = () => downloadReport("pdf");
  $("#optRun").onclick = () => startOpt();
  $("#optStop").onclick = () => { if (optRun) optRun.stop = true; };
  $("#optApply").onclick = applyOpt;
  $("#expRun").onclick = exportStl;
  $("#expZip").onclick = downloadZip;
  $("#expAll").onchange = (e) => { for (const c of document.querySelectorAll("#expList .pcard input")) c.checked = e.target.checked; };
  $("#partClose").onclick = () => $("#partDlg").close();
  for (const b of document.querySelectorAll("[data-pcam]")) b.onclick = () => partViewer?.view(b.dataset.pcam);
  $("#partDlg").addEventListener("close", () => partViewer?.clear());
  initTips();
  $("#expWorkers").value = Math.max(1, Math.min(4, Math.floor(CORES / 2)));
  loadBase();
  renderParams();
  renderOpt();
  server = initServer({ $, el, state, designText, replaceFiles, openDesign, download, setup: SETUP, showTab });
  showTab("summary");
  scheduleEval(0);
  if (!saved) $("#wizardBtn").click();     // first visit: the wizard
}
init();
