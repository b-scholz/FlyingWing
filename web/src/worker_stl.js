// =====================================================================
//  STL worker: OpenSCAD (WebAssembly, Manifold backend) renders one CSG file to a binary STL
// =====================================================================
//  messages in:  {id, name, scad}       (scad: the CSG text from the engine, or any self-contained .scad)
//                {id, name, files, main, defines}   (reference path: OpenSCAD evaluates the design file itself)
//  messages out: {id, ok, stl: ArrayBuffer, log, ms} | {id, ok: false, error, log}
//  A fresh OpenSCAD instance per job (the WASM main() is not re-entrant).
// =====================================================================
import { createOpenSCAD } from "openscad-wasm";
import { rounded } from "./scad/csg.js";

self.onmessage = async (ev) => {
  const { id, name, scad, files, main, defines } = ev.data;
  const log = [];
  const t0 = performance.now();
  try {
    let stl = null, rc;
    for (const text of scad ? [scad, rounded(scad)] : [null]) {
      const inst = await createOpenSCAD({ print: (s) => log.push(s), printErr: (s) => log.push(s) });
      const o = inst.getInstance();
      let input = "/in.scad";
      const args = [];
      if (files) {
        for (const [p, t] of Object.entries(files)) {
          const parts = p.split("/");
          for (let i = 1; i < parts.length; i++) { const d = "/" + parts.slice(0, i).join("/"); try { o.FS.mkdir(d); } catch (e) { /* exists */ } }
          o.FS.writeFile("/" + p, t);
        }
        input = "/" + main;
        for (const [k, v] of Object.entries(defines || {})) args.push("-D", `${k}=${JSON.stringify(v)}`);
      } else o.FS.writeFile(input, text);
      rc = undefined;
      try { rc = o.callMain([input, ...args, "--backend=Manifold", "--export-format=binstl", "-o", "/out.stl"]); }
      catch (e) { log.push(String(e)); }
      try { stl = o.FS.readFile("/out.stl"); } catch (e) { stl = null; }
      if (stl && !rc) break;                       // (else once more with rounded coordinates: scad/csg.js)
    }
    if (!stl || rc) throw new Error(`OpenSCAD failed (rc ${rc}) for ${name}`);
    const buf = stl.buffer.slice(stl.byteOffset, stl.byteOffset + stl.byteLength);
    self.postMessage({ id, ok: true, stl: buf, log: log.filter((l) => /WARNING|ERROR/.test(l)).slice(0, 20), ms: performance.now() - t0 }, [buf]);
  } catch (e) {
    self.postMessage({ id, ok: false, error: String(e && e.message || e), log: log.slice(-30), ms: performance.now() - t0 });
  }
};
