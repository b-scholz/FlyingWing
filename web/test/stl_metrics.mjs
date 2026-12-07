import fs from "fs";
export function metrics(path) {
  const b = fs.readFileSync(path);
  let tris = [];
  if (b.slice(0, 5).toString() === "solid" && b.includes("facet")) {
    const v = [...b.toString().matchAll(/vertex\s+(\S+)\s+(\S+)\s+(\S+)/g)].map((m) => [+m[1], +m[2], +m[3]]);
    for (let i = 0; i < v.length; i += 3) tris.push([v[i], v[i + 1], v[i + 2]]);
  } else {
    const n = b.readUInt32LE(80);
    for (let i = 0; i < n; i++) { const o = 84 + i * 50 + 12; tris.push([0, 1, 2].map((k) => [b.readFloatLE(o + k * 12), b.readFloatLE(o + k * 12 + 4), b.readFloatLE(o + k * 12 + 8)])); }
  }
  let vol = 0, area = 0; const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
  for (const [a, c, d] of tris) {
    vol += (a[0] * (c[1] * d[2] - c[2] * d[1]) - a[1] * (c[0] * d[2] - c[2] * d[0]) + a[2] * (c[0] * d[1] - c[1] * d[0])) / 6;
    const u = [c[0] - a[0], c[1] - a[1], c[2] - a[2]], w = [d[0] - a[0], d[1] - a[1], d[2] - a[2]];
    area += Math.hypot(u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]) / 2;
    for (const p of [a, c, d]) for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], p[k]); hi[k] = Math.max(hi[k], p[k]); }
  }
  return { n: tris.length, vol: +vol.toFixed(3), area: +area.toFixed(3), lo: lo.map((x) => +x.toFixed(3)), hi: hi.map((x) => +x.toFixed(3)) };
}
if (import.meta.url === `file://${process.argv[1]}`) for (const p of process.argv.slice(2)) console.log(p, JSON.stringify(metrics(p)));
