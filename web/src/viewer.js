// =====================================================================
//  3D viewer (three.js): the preview meshes of the engine and exported STLs
// =====================================================================
//  OpenSCAD frame: X aft (nose at -X), Y span, Z up. Orbit / pan / zoom with the mouse; view presets;
//  perspective or orthographic; wireframe; grid; screenshot.
// =====================================================================
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";

export class Viewer {
  constructor(el) {
    this.el = el;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(window.devicePixelRatio);
    this.renderer.setClearColor(0xf4f6f8);
    el.appendChild(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.persp = new THREE.PerspectiveCamera(35, 1, 1, 50000);
    this.ortho = new THREE.OrthographicCamera(-1, 1, 1, -1, -50000, 50000);
    for (const c of [this.persp, this.ortho]) c.up.set(0, 0, 1);
    this.camera = this.persp;
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.15;
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x8899aa, 1.2));
    this.sun = new THREE.DirectionalLight(0xffffff, 1.6);
    this.sun.position.set(-1, -0.6, 1.4);
    this.scene.add(this.sun);
    const back = new THREE.DirectionalLight(0xffffff, 0.5);
    back.position.set(1, 0.8, -0.6);
    this.scene.add(back);
    this.group = new THREE.Group();
    this.scene.add(this.group);
    this.grid = null;
    this.axes = new THREE.AxesHelper(50);
    this.scene.add(this.axes);
    this.wire = false;
    this.radius = 500;
    this.center = new THREE.Vector3();
    new ResizeObserver(() => this.resize()).observe(el);
    this.resize();
    const loop = () => { this.controls.update(); this.renderer.render(this.scene, this.camera); requestAnimationFrame(loop); };
    loop();
  }
  resize() {
    const w = this.el.clientWidth || 1, h = this.el.clientHeight || 1;
    this.renderer.setSize(w, h);
    this.persp.aspect = w / h;
    this.persp.updateProjectionMatrix();
    this.updateOrtho();
  }
  updateOrtho() {
    const w = this.el.clientWidth || 1, h = this.el.clientHeight || 1;
    const r = this.radius * 1.15;
    const a = w / h;
    Object.assign(this.ortho, a >= 1 ? { left: -r * a, right: r * a, top: r, bottom: -r } : { left: -r, right: r, top: r / a, bottom: -r / a });
    this.ortho.updateProjectionMatrix();
  }
  clear() {
    for (const c of [...this.group.children]) { c.geometry?.dispose(); c.material?.dispose(); this.group.remove(c); }
  }
  material(color, alpha) {
    const c = new THREE.Color();
    if (typeof color === "string") { try { c.setStyle(color.toLowerCase()); } catch { c.set(0xcccccc); } }
    else if (Array.isArray(color)) c.setRGB(color[0], color[1], color[2]);
    else c.set(0xd8dde3);
    return new THREE.MeshStandardMaterial({ color: c, roughness: 0.55, metalness: 0.05, side: THREE.DoubleSide,
      transparent: alpha < 1, opacity: alpha, depthWrite: alpha >= 1, wireframe: this.wire, flatShading: false,
      // translucent parts (the hatch) sit on other surfaces: pull them forward instead of z-fighting
      polygonOffset: alpha < 1, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
  }
  // meshes: [{color, alpha, pos: Float32Array, idx: Uint32Array}]
  setMeshes(meshes, { keepView = false } = {}) {
    this.clear();
    for (const m of meshes) {
      if (!m.idx.length) continue;
      const g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.BufferAttribute(m.pos, 3));
      g.setIndex(new THREE.BufferAttribute(m.idx, 1));
      g.computeVertexNormals();
      this.group.add(new THREE.Mesh(g, this.material(m.color, m.alpha ?? 1)));
    }
    this.frame(keepView);
  }
  // binary STL buffers [{name, buf, color}] laid out side by side (the exported parts)
  setStls(list) {
    this.clear();
    let x = 0;
    for (const it of list) {
      const g = parseStl(it.buf);
      g.computeBoundingBox();
      const bb = g.boundingBox;
      g.translate(x - bb.min.x, -(bb.min.y + bb.max.y) / 2, -bb.min.z);
      x += bb.max.x - bb.min.x + 15;
      const mesh = new THREE.Mesh(g, this.material(it.color || "#c9d3dd", 1));
      mesh.userData.name = it.name;
      this.group.add(mesh);
    }
    this.frame(false);
  }
  frame(keepView) {
    const box = new THREE.Box3().setFromObject(this.group);
    if (box.isEmpty()) return;
    const c = box.getCenter(new THREE.Vector3());
    const r = Math.max(10, box.getSize(new THREE.Vector3()).length() / 2);
    this.center.copy(c);
    this.radius = r;
    // grid under the model
    if (this.grid) { this.scene.remove(this.grid); this.grid.geometry.dispose(); }
    const step = Math.pow(10, Math.floor(Math.log10(r / 2)));
    const size = Math.ceil((r * 3) / step) * step;
    this.grid = new THREE.GridHelper(size, Math.round(size / step), 0xb8c2cc, 0xdde3e8);
    this.grid.rotation.x = Math.PI / 2;
    this.grid.position.set(c.x, c.y, box.min.z - 0.5);
    this.scene.add(this.grid);
    this.axes.scale.setScalar(r / 200);
    this.updateOrtho();
    if (!keepView) this.view("iso");
  }
  view(name) {
    const d = {
      iso: [-1, -1.1, 0.9], top: [0, 0, 1], bottom: [0, 0, -1], front: [-1, 0, 0.0001], back: [1, 0, 0.0001],
      left: [0, -1, 0.0001], right: [0, 1, 0.0001], rear34: [1, -0.9, 0.7],
    }[name] || [-1, -1, 1];
    const v = new THREE.Vector3(...d).normalize();
    const dist = this.radius / Math.tan((this.persp.fov * Math.PI) / 360) * 1.05;
    for (const cam of [this.persp, this.ortho]) {
      cam.position.copy(this.center).addScaledVector(v, dist);
      cam.up.set(0, 0, 1);
      if (name === "top" || name === "bottom") cam.up.set(-1, 0, 0);   // nose (-X) up on screen in plan view
      cam.lookAt(this.center);
    }
    this.persp.near = dist / 100; this.persp.far = dist * 20; this.persp.updateProjectionMatrix();
    this.ortho.zoom = 1; this.ortho.updateProjectionMatrix();
    this.controls.target.copy(this.center);
    this.controls.update();
  }
  setOrtho(on) {
    const from = this.camera;
    this.camera = on ? this.ortho : this.persp;
    this.camera.position.copy(from.position);
    this.camera.up.copy(from.up);
    this.camera.lookAt(this.controls.target);
    this.controls.object = this.camera;
    this.controls.update();
  }
  setWire(on) { this.wire = on; for (const m of this.group.children) m.material.wireframe = on; }
  setGrid(on) { if (this.grid) this.grid.visible = on; this.axes.visible = on; }
  screenshot() { return this.renderer.domElement.toDataURL("image/png"); }
  stats() {
    let t = 0;
    for (const m of this.group.children) t += (m.geometry.index ? m.geometry.index.count : m.geometry.attributes.position.count) / 3;
    return { triangles: t };
  }
}

// a picture of meshes for the report: orthographic, fitted to the parts, seen as OpenSCAD's camera [rot x, rot z] (deg)
// -> { dataUrl (PNG), jpeg (Uint8Array), w, h }
let snap = null;
export function snapshot(meshes, [rx, rz], width = 1800) {
  snap ??= new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
  const scene = new THREE.Scene(), group = new THREE.Group(), a = rx * Math.PI / 180, b = rz * Math.PI / 180;
  const dir = new THREE.Vector3(Math.sin(b) * Math.sin(a), -Math.cos(b) * Math.sin(a), Math.cos(a)), up = new THREE.Vector3(-Math.sin(b) * Math.cos(a), Math.cos(b) * Math.cos(a), Math.sin(a));
  const right = new THREE.Vector3().crossVectors(up, dir), lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity], v = new THREE.Vector3();
  for (const m of meshes) {
    if (!m.idx.length) continue;
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(m.pos, 3)); g.setIndex(new THREE.BufferAttribute(m.idx, 1)); g.computeVertexNormals();
    group.add(new THREE.Mesh(g, Viewer.prototype.material.call({ wire: false }, m.color, m.alpha ?? 1)));
    for (let i = 0; i < m.pos.length; i += 3) { v.set(m.pos[i], m.pos[i + 1], m.pos[i + 2]); [right, up, dir].forEach((e, k) => { const q = v.dot(e); if (q < lo[k]) lo[k] = q; if (q > hi[k]) hi[k] = q; }); }
  }
  if (!(hi[0] > lo[0])) return null;
  const mg = 0.03 * Math.max(hi[0] - lo[0], hi[1] - lo[1]), W = hi[0] - lo[0] + 2 * mg, H = hi[1] - lo[1] + 2 * mg, s = Math.min(width / W, width * 0.7 / H);
  const mid = [0, 1, 2].map((k) => (lo[k] + hi[k]) / 2), depth = hi[2] - lo[2] + 100;
  const cam = new THREE.OrthographicCamera(-W / 2, W / 2, H / 2, -H / 2, 1, 2 * depth), at = new THREE.Vector3().addScaledVector(right, mid[0]).addScaledVector(up, mid[1]).addScaledVector(dir, mid[2]);
  cam.position.copy(at).addScaledVector(dir, depth); cam.up.copy(up); cam.lookAt(at);
  scene.add(group, new THREE.HemisphereLight(0xffffff, 0x8899aa, 1.2));
  const sun = new THREE.DirectionalLight(0xffffff, 1.7); sun.position.copy(dir).addScaledVector(up, 0.7).addScaledVector(right, -0.5); scene.add(sun);
  snap.setPixelRatio(1); snap.setSize(Math.round(W * s), Math.round(H * s), false); snap.setClearColor(0xf8f8f8); snap.render(scene, cam);
  const c = snap.domElement, bytes = atob(c.toDataURL("image/jpeg", 0.88).split(",")[1]);
  const out = { dataUrl: c.toDataURL("image/png"), jpeg: Uint8Array.from(bytes, (ch) => ch.charCodeAt(0)), w: c.width, h: c.height };
  for (const m of group.children) { m.geometry.dispose(); m.material.dispose(); }
  return out;
}

export function parseStl(buf) {
  const dv = new DataView(buf);
  const n = dv.getUint32(80, true);
  const g = new THREE.BufferGeometry();
  if (84 + n * 50 === buf.byteLength) {
    const pos = new Float32Array(n * 9);
    for (let i = 0; i < n; i++) for (let k = 0; k < 9; k++) pos[i * 9 + k] = dv.getFloat32(84 + i * 50 + 12 + k * 4, true);
    g.setAttribute("position", new THREE.BufferAttribute(pos, 3));
  } else {   // ASCII
    const txt = new TextDecoder().decode(buf);
    const v = [...txt.matchAll(/vertex\s+(\S+)\s+(\S+)\s+(\S+)/g)].flatMap((m) => [+m[1], +m[2], +m[3]]);
    g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(v), 3));
  }
  g.computeVertexNormals();
  return g;
}
