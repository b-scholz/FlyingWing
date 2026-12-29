// =====================================================================
//  The repair wizard, 2: its dialog (what is wrong - the repair - the result; the work is done by repair.js)
// =====================================================================
//  openRepair({ el, analysis, repair, onApply, onClose })
//    analysis   Promise of the measured design (repair.js: measure)
//    repair(choice, m, log, stopped) -> repairDesign's result
//    onApply(result)   "Use these changes"; nothing in the design changes before that
// =====================================================================
import { findings, figures } from "./repair.js";

const MARK = { fail: "✕", warn: "!" }, CLS = { fail: "fail", warn: "warnl" };
const DONE = { repaired: ["✓", "okl", "repaired"], better: ["~", "warnl", "better, but not all the way"], open: ["✕", "fail", "no repair found"] };
const pct = (x) => `${x >= 0 ? "+" : "−"}${Math.abs(100 * x).toFixed(1)} %`, grams = (x) => `${x >= 0 ? "+" : "−"}${Math.abs(x).toFixed(0)} g`;

export function openRepair({ el, analysis, repair, onApply, onClose }) {
  const dlg = el("dialog", { class: "wizard", id: "repairDlg", "aria-label": "Repair wizard" }), choice = {};
  let step = 0, m = null, list = [], error = "", log = [], result = null, stop = false;
  document.body.append(dlg);
  const close = () => dlg.close();
  const names = ["What is wrong", "Repair", "Result"];

  const found = () => {
    if (error) return [el("div", { class: "chk fail" }, el("b", {}, "The analysis failed"), el("p", {}, error))];
    if (!m) return [el("p", { role: "status" }, el("span", { class: "rpspin" }), "Analysing stability, balance, strength and fits…")];
    if (!list.length) return [el("div", { class: "chk okl" }, el("b", {}, "✓ Nothing to repair"), el("p", {}, "Stability, balance, rods, hinges, servos and the design checks are within their limits.")), limits()];
    return [el("p", {}, `${list.length} finding${list.length > 1 ? "s" : ""}. For each one the wizard picks the repair that costs the least glide and weight, or the one you choose. Your design changes only when you accept the result.`),
      ...list.map((f) => el("div", { class: `chk ${CLS[f.level]} rpf`, "data-f": f.id }, el("b", {}, `${MARK[f.level]} ${f.title}`), el("p", {}, f.why), el("p", {}, el("b", {}, f.value), ` (needed: ${f.need})`),
        f.lines.length ? el("details", {}, el("summary", {}, "The failed checks"), f.lines.map((l) => el("div", { class: "hint" }, l))) : null,
        f.procedures.length ? el("label", {}, "Repair ", el("select", { onchange: (e) => { choice[f.id] = e.target.value; foot(); } }, el("option", { value: "auto" }, f.procedures.length > 1 ? "the best of these" : f.procedures[0].name),
          f.procedures.length > 1 ? f.procedures.map((p) => el("option", { value: p.id }, `${p.name}: ${p.what}`)) : null, el("option", { value: "skip" }, "leave it as it is"))) : el("p", {}, f.advice)))
      , limits()];
  };
  const limits = () => el("p", { class: "hint" }, "These are quick estimates. Optimise › Thorough checks the same design with a vortex lattice and FEM.");
  const line = (s) => {
    if (s.state === "busy") return el("div", { class: "chk" }, el("span", { class: "rpspin" }), `${s.title}…`);
    const [mark, cls, t] = DONE[s.done];
    return el("div", { class: `chk ${cls}`, "data-done": s.done }, el("b", {}, `${mark} ${s.title}: ${t}`),
      s.procedure ? el("p", {}, `${s.procedure}: ${s.from} → ${s.to}`, el("br"), `glide ${pct(s.glide)}, weight ${grams(s.mass)}`) : null,
      s.procedure ? el("details", {}, el("summary", {}, "Changed values"), el("pre", { class: "wzov" }, Object.entries(s.set).map(([k, v]) => `${k} = ${v}`).join("\n"))) : null,
      s.tried.length ? el("details", { open: s.done === "open" }, el("summary", {}, s.done === "open" ? "What was tried" : "What was tried and not used"), s.tried.map((q) => el("div", { class: "hint" }, q))) : null);
  };
  const outcome = () => {
    const r = result, any = Object.keys(r.ov).length > 0;
    return [any ? el("table", { class: "fig rpt" }, el("tr", {}, ["", "before", "after", ""].map((h) => el("th", {}, h))), figures(r.before, r.after).map(([n, u, d, a, b]) => el("tr", { class: a.toFixed(d) !== b.toFixed(d) ? "changed" : null }, el("td", {}, n), el("td", { class: "num" }, a.toFixed(d)), el("td", { class: "num" }, b.toFixed(d)), el("td", { class: "unit" }, u)))) : el("p", {}, "Nothing was changed."),
      ...r.steps.map((s) => line({ ...s, state: "done" })),
      r.left.length ? el("div", {}, el("h4", {}, "Still open"), r.left.map((f) => el("div", { class: `chk ${CLS[f.level]}` }, el("b", {}, `${MARK[f.level]} ${f.title}`), el("p", {}, `${f.value} (needed: ${f.need})`), f.advice || f.hand ? el("p", {}, f.advice || f.hand) : null))) : null, limits()];
  };
  const picked = () => list.filter((f) => f.procedures.length && choice[f.id] !== "skip");
  function foot() {
    const n = picked().length, any = result && Object.keys(result.ov).length > 0, bar = dlg.querySelector(".wzfoot");
    bar.textContent = "";
    bar.append(el("button", { onclick: close }, step === 0 && (list.length || !m) ? "Cancel" : step === 2 && any ? "Discard" : "Close"), el("span", { style: "flex:1" }),
      ...(step === 0 && list.length ? [el("button", { class: "primary", id: "rpRun", disabled: !n, onclick: start }, n ? `Repair ${n} finding${n > 1 ? "s" : ""}` : "Nothing to repair automatically")] : []),
      ...(step === 1 ? [el("button", { id: "rpStop", disabled: stop, onclick: () => { stop = true; foot(); } }, stop ? "Stopping…" : "Stop here")] : []),
      ...(step === 2 && any ? [el("button", { class: "primary", id: "rpApply", onclick: () => { const r = result; close(); onApply(r); } }, "Use these changes")] : []));
  }
  function render() {
    dlg.textContent = "";
    dlg.append(el("div", { class: "wzhead" }, el("b", {}, "Repair wizard"), el("ol", { class: "wzsteps" }, names.map((t, i) => el("li", { class: i === step ? "on" : i < step ? "past" : "" }, t)))),
      el("div", { class: "wzbody", "aria-live": "polite" }, step === 0 ? found() : step === 1 ? log.map(line) : outcome()), el("div", { class: "bar wzfoot" }));
    foot();
  }
  async function start() {
    step = 1; log = []; stop = false; render();
    try {
      result = await repair({ ...choice }, m, (s) => { const i = log.findIndex((q) => q.id === s.id && q.state === "busy"); if (i < 0) log.push(s); else log[i] = s; if (dlg.open) { render(); dlg.querySelector(".wzbody").scrollTop = 1e6; } }, () => stop || !dlg.open);
      step = 2;
    } catch (e) { error = e.message; step = 0; }
    if (dlg.open) render();
  }
  dlg.addEventListener("close", () => { dlg.remove(); onClose?.(); });
  render(); dlg.showModal();
  analysis.then((x) => { m = x; list = findings(m); }, (e) => { error = e.message; }).then(() => { if (dlg.open) render(); });
}
