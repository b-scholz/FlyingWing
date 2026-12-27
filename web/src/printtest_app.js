// =====================================================================
//  The print-test page's script: STL / zip downloads from the embedded files, the bending-shear calculator
// =====================================================================
import { zip } from "./zip.js";
import { evaluate } from "./beam_eval.js";
import { FILES, GEO, CSVS } from "virtual:printtest";

const $ = (s, r = document) => r.querySelector(s);
const bytes = (b64) => Uint8Array.from(atob(b64), (c) => c.charCodeAt(0));
function save(name, data, type = "application/octet-stream") {
  const a = document.createElement("a");
  a.href = URL.createObjectURL(data instanceof Blob ? data : new Blob([data], { type }));
  a.download = name; a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 10000);
}
document.addEventListener("click", (ev) => {
  const b = ev.target.closest("button[data-file], button[data-zip], button[data-csv]");
  if (!b) return;
  if (b.dataset.file) save(`${b.dataset.file}.stl`, bytes(FILES[b.dataset.file]), "model/stl");
  else if (b.dataset.csv) save(b.dataset.csv, CSVS[b.dataset.csv], "text/csv");
  else {
    const pre = b.dataset.zip.split(" "), names = Object.keys(FILES).filter((n) => pre.some((p) => n.startsWith(p)));
    const extra = pre.includes("test_") ? Object.entries(CSVS).map(([name, data]) => ({ name, data })) : [];
    save(b.dataset.name, zip([...names.map((n) => ({ name: `${n}.stl`, data: bytes(FILES[n]) })), ...extra]));
  }
});

// ---- the calculator
const COLS = [["L", "Free length L (mm)"], ["t", "Line width (mm)"], ["bar_g", "Crossbar (g)"], ["F_g", "Weight F (g)"], ["drop_l0", "A: drop left (mm)"],
  ["drop_r0", "A: drop right (mm)"], ["drop_l", "B: drop left (mm)"], ["drop_r", "B: drop right (mm)"], ["break_g", "Broke at (g)"]];
const INFO = [["E", "Stiffness across the layers", 1100], ["G", "Shear stiffness", 400], ["st_z", "Tensile strength across the layers", 7], ["tau", "Shear strength", 6]];
const KEY = "flyingwing-beam-test";
const start = () => GEO.beam_l.flatMap((L) => [0, 1].map(() => ({ L, t: GEO.lw, F_g: L < 100 ? 300 : 150, break_at: L < 100 ? "arm" : "centre" })));
const blank = (r) => !["drop_l0", "drop_r0", "drop_l", "drop_r", "break_g"].some((k) => Number.isFinite(r[k]));
let rows = start(), result = {};
try { const s = JSON.parse(localStorage.getItem(KEY)); if (Array.isArray(s) && s.length) rows = s; } catch { /* no storage */ }

function draw() {
  const body = $("#beam tbody");
  body.replaceChildren(...rows.map((r, i) => {
    const tr = document.createElement("tr");
    const cell = (el) => { const td = document.createElement("td"); td.append(el); tr.append(td); };
    for (const [k, label] of COLS) {
      const inp = Object.assign(document.createElement("input"), { type: "number", step: "any", value: r[k] ?? "" });
      inp.setAttribute("aria-label", `Tube ${i + 1}: ${label}`);
      inp.oninput = () => { r[k] = inp.value === "" ? null : +inp.value; calc(); };
      cell(inp);
    }
    const sel = document.createElement("select"); sel.setAttribute("aria-label", `Tube ${i + 1}: weight at the break`);
    for (const [v, t] of [["centre", "centre"], ["arm", "arm"]]) sel.append(new Option(t, v, false, r.break_at === v));
    sel.onchange = () => { r.break_at = sel.value; calc(); };
    cell(sel);
    const x = Object.assign(document.createElement("button"), { type: "button", textContent: "Remove" });
    x.setAttribute("aria-label", `Remove tube ${i + 1}`);
    x.onclick = () => { rows.splice(i, 1); draw(); };
    cell(x);
    return tr;
  }));
  calc();
}
function calc() {
  try { localStorage.setItem(KEY, JSON.stringify(rows)); } catch { /* no storage */ }
  const use = rows.filter((r) => r.L > 0 && r.t > 0 && !blank(r));
  result = use.length ? evaluate(use, GEO) : { notes: [] };
  $("#constants").replaceChildren(...INFO.map(([k, name, book]) => {
    const tr = document.createElement("tr"), v = result[k];
    for (const [t, c] of [[`${name} (${k})`, ""], [v === undefined ? "not measured" : `${v < 100 ? v.toFixed(1) : v.toFixed(0)} MPa`, v === undefined ? "none" : "val"], [`${book} MPa`, ""]])
      tr.append(Object.assign(document.createElement("td"), { textContent: t, className: c }));
    return tr;
  }));
  $("#notes").replaceChildren(...result.notes.map((n) => Object.assign(document.createElement("li"), { textContent: n })));
  $("#dlMat").disabled = !INFO.some(([k]) => result[k] !== undefined);
}
$("#addRow").onclick = () => { rows.push({ ...start()[0] }); draw(); };
$("#clearRows").onclick = () => { if (rows.every(blank) || confirm("Clear all readings?")) { rows = start(); draw(); } };
$("#dlMat").onclick = () => save("material.json", JSON.stringify({
  lwpla: Object.fromEntries(INFO.filter(([k]) => result[k] !== undefined).map(([k]) => [k, +result[k].toFixed(2)])),
  source: "bending-shear test (docs/print-test.md, step 5), web calculator", tubes: rows.filter((r) => !blank(r)).length }, null, 1), "application/json");
$("#dlBeam").onclick = () => {
  const cols = ["id", "L", "t", "tube_g", "bar_g", "F_g", "drop_l0", "drop_r0", "drop_l", "drop_r", "break_g", "break_at", "notes"];
  save("beam.csv", [cols.join(","), ...rows.map((r, i) => cols.map((c) => c === "id" ? `B${r.L ?? ""}_${i + 1}` : r[c] ?? "").join(","))].join("\n") + "\n", "text/csv");
};
draw();
