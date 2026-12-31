// =====================================================================
//  Slicer project worker: the STLs of the parts -> project files for Bambu Studio (bambu.js) or PrusaSlicer (prusa.js), compressed
// =====================================================================
//  message in: {id, slicer: "bambu" | "prusa", name, parts: [{name, stl}], v: PLATE_VALUES of the design, printer}
//  message out: {id, ok: true, files: [{name, blob}], plates: [names], notes} | {id, ok: false, error}
// =====================================================================
import { bambuProjects } from "./bambu.js";
import { prusaProjects } from "./prusa.js";
import { zipSmall } from "./zip.js";

self.onmessage = async (ev) => {
  const m = ev.data;
  try {
    const r = (m.slicer === "prusa" ? prusaProjects : bambuProjects)(m), files = [];
    for (const p of r.projects) { files.push({ name: p.name, blob: await zipSmall(p.files) }); p.files = null; }
    self.postMessage({ id: m.id, ok: true, files, plates: r.plates.map((p) => p.name), notes: r.notes });
  } catch (e) { self.postMessage({ id: m.id, ok: false, error: String(e && e.message || e) }); }
};
