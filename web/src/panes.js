// =====================================================================
//  The page's three panes: side by side on a wide screen, one or two at a time on a phone or tablet
// =====================================================================
//  main is a grid  params | splitter | 3D view | splitter | tabs ; the outer panes' widths are the CSS variables --pl and
//  --pr, the view takes the rest. Arrow keys move a focused splitter, a double click brings the default width back.

const KEY = "fw-panes";
const MIN = { pl: 220, pr: 300 }, VIEW = 260;          // px: smallest panes, room left for the view

// The layout by the size of the window (html[data-layout], style.css):
//   three  all panes, with splitters
//   two    tablets, a phone held sideways: the 3D view and one of the others - beside it (a rail of buttons at the left), or
//          under it on an upright screen (html[data-stack], the buttons at the bottom)
//   one    an upright phone: one pane, the buttons at the bottom
// main[data-pane]: the pane chosen by the buttons: params, view (alone) or right
const layoutOf = (w, h) => (w <= 640 ? "one" : w <= 1050 ? "two" : "three");
let host = null, shown = () => {};
export const layout = () => document.documentElement.dataset.layout;
export function showPane(name) {
  host.dataset.pane = name;
  for (const b of host.querySelectorAll("#paneBar button")) { b.classList.toggle("on", b.dataset.show === name); b.setAttribute("aria-pressed", b.dataset.show === name); }
  shown(name);
}
function initLayout(main, onShow) {
  host = main;
  const root = document.documentElement;
  const lay = () => {
    const old = root.dataset.layout, now = layoutOf(innerWidth, innerHeight), stack = now === "two" && innerHeight > innerWidth;
    root.dataset.layout = now; root.toggleAttribute("data-stack", stack);
    if (old !== now) shown(main.dataset.pane);
  };
  lay(); shown = onShow; addEventListener("resize", lay);
  for (const b of main.querySelectorAll("#paneBar button")) b.addEventListener("click", () => showPane(b.dataset.show));
  showPane(layout() === "one" ? "view" : "right");
}

// onShow(pane): after a pane was chosen, or the layout has changed
export function initPanes(main, onShow = () => {}) {
  initLayout(main, onShow);
  let w = {};
  try { w = JSON.parse(localStorage.getItem(KEY)) || {}; } catch { /* the default widths */ }
  const pane = { pl: main.querySelector("#params"), pr: main.querySelector("#right") };
  const wide = () => main.classList.contains("wide");
  const width = (k) => pane[k].getBoundingClientRect().width;
  // the widest a pane may get: the other pane and the view keep their room
  const max = (k) => Math.max(MIN[k], main.clientWidth - (wide() ? MIN.pr : width(k === "pl" ? "pr" : "pl") + VIEW) - 12);
  function apply() {
    for (const k of ["pl", "pr"]) {
      if (Number.isFinite(w[k])) main.style.setProperty(`--${k}`, `${Math.round(w[k])}px`); else main.style.removeProperty(`--${k}`);
      const s = main.querySelector(`.split[data-pane=${k}]`);
      s.setAttribute("aria-valuenow", Math.round(width(k)));
    }
  }
  const set = (k, v) => { w[k] = Math.min(max(k), Math.max(MIN[k], v)); apply(); };
  const save = () => { try { localStorage.setItem(KEY, JSON.stringify(w)); } catch { /* not kept */ } };
  // (a smaller window: the kept widths must still leave room for the view)
  function fit() {
    if (wide() || layout() !== "three") return;
    const over = (w.pl ?? width("pl")) + (w.pr ?? width("pr")) + VIEW + 12 - main.clientWidth;
    if (over > 0) {
      const pr = w.pr ?? width("pr"), a = Math.min(over, Math.max(0, pr - MIN.pr));
      main.style.setProperty("--pr", `${Math.round(pr - a)}px`);
      main.style.setProperty("--pl", `${Math.round(Math.max(MIN.pl, (w.pl ?? width("pl")) - (over - a)))}px`);
    } else apply();
  }
  for (const s of main.querySelectorAll(".split")) {
    const k = s.dataset.pane, dir = k === "pl" ? 1 : -1;
    s.addEventListener("pointerdown", (e) => {
      if (e.button) return;
      e.preventDefault(); s.setPointerCapture(e.pointerId); s.focus({ preventScroll: true });
      const x0 = e.clientX, w0 = width(k);
      document.body.classList.add("splitting");            // (no pointer events in the report's frame while dragging)
      const move = (ev) => set(k, w0 + dir * (ev.clientX - x0));
      const up = () => { s.removeEventListener("pointermove", move); document.body.classList.remove("splitting"); save(); };
      s.addEventListener("pointermove", move);
      s.addEventListener("lostpointercapture", up, { once: true });
    });
    s.addEventListener("dblclick", () => { delete w[k]; apply(); save(); });
    s.addEventListener("keydown", (e) => {
      const d = { ArrowLeft: -20, ArrowRight: 20 }[e.key];
      if (!d) return;
      e.preventDefault(); set(k, width(k) + dir * d); save();
    });
  }
  apply(); fit();
  addEventListener("resize", fit);
}
