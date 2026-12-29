// =====================================================================
//  Engine worker: compiles and runs a design with the JS OpenSCAD engine
// =====================================================================
//  messages in:  {type: "init", files}
//                {type: "eval", id, path, text, part, side, mode: "report" | "capture" | "csg", cuts, values: [names], lat}   (lat: + lateral(LAT_TXT))
//                {type: "opt",  id, path, text, snippet, values: [names]}   (snippet: OpenSCAD appended to the design)
//  messages out: {id, ok: true, echo, warnings, values, parts, meshes?, csg?, ms} | {id, ok: false, error}
// =====================================================================
import { loadDesign, NullBuilder } from "./scad/engine.js";
import { CaptureBuilder } from "./scad/capture.js";
import { CsgBuilder } from "./scad/csg.js";
import { lateral } from "./lateral.js";

let files = {};
const astCache = new Map();          // parsed repository files (the design under edit is parsed fresh)
const cached = (p) => p.startsWith("lib/") || p.startsWith("airfoils/") || (p.startsWith("designs/") && !p.startsWith("designs/_"));

function compile(path, text, overrides) {
  const f = { ...files, [path]: text };
  const pc = new Map([...astCache].filter(([p]) => p !== path));
  const prog = loadDesign(f, path, overrides, { parsedCache: pc });
  for (const [p, a] of pc) if (cached(p) && p !== path) astCache.set(p, a);
  return prog;
}
function pick(G, names) {
  const v = {};
  for (const n of names || []) v[n] = G[n];
  return v;
}

self.onmessage = (ev) => {
  const m = ev.data;
  if (m.type === "init") { files = m.files; astCache.clear(); return; }
  const t0 = performance.now();
  try {
    if (m.type === "eval") {
      const prog = compile(m.path, m.text, { part: JSON.stringify(m.part || "none"), side: JSON.stringify(m.side || "left") });
      const gb = m.mode === "capture" ? new CaptureBuilder({ cuts: m.cuts }) : m.mode === "csg" ? new CsgBuilder() : new NullBuilder();
      const out = prog.run({}, gb);
      const res = { id: m.id, ok: true, echo: out.echo, warnings: out.warnings, values: pick(out.G, m.values), parts: out.G.ALL_PARTS, ms: 0 };
      if (m.lat) res.lat = lateral(out.G.LAT_TXT);
      const transfer = [];
      if (m.mode === "capture") {
        res.meshes = gb.result();
        for (const x of res.meshes) transfer.push(x.pos.buffer, x.idx.buffer);
      }
      if (m.mode === "csg") res.csg = gb.text();
      res.ms = performance.now() - t0;
      self.postMessage(res, transfer);
    } else if (m.type === "opt") {
      const prog = compile(m.path, m.text + "\n" + m.snippet, { part: '"none"' });
      // the report echo is not needed: a builder that skips the report module saves its time
      const out = prog.run({}, new SkipReport());
      self.postMessage({ id: m.id, ok: true, values: pick(out.G, m.values), warnings: out.warnings, ms: performance.now() - t0 });
    }
  } catch (e) {
    self.postMessage({ id: m.id, ok: false, error: String(e && e.message || e), ms: performance.now() - t0 });
  }
};

class SkipReport extends NullBuilder {
  user(name, bg, fn) { if (name !== "report") fn(); }
}
