# PlankCraft: the browser designer

One self-contained HTML file (`dist/flyingwing.html`, ~15 MB) that designs an aircraft with the FlyingWing
library without installing anything: open it from disk (double-click), no server, nothing uploaded.

The page has three steps, always visible at the top: **1 Design › 2 Optimise › 3 Print**. A step gets a tick when it is done: the design checks pass, an
optimiser's result is in the design, all its parts are exported.

* **New design** (wizard, opens on the first visit) has two pages. First the wingspan (any from 50 cm to 3 m: the wing is cut into as few sections as the printer's height allows, down to one part per wing) and the printer. Then, as cards with pictures, mission (sport / soaring, FPV, payload drop, free flying: no remote control, so no question about control surfaces; the wizard sets the twist and the balance point it flies at by itself), motor or glider, fin / winglets / both, control
  surfaces (wing servos, full-span elevons with wing or fuselage servos, elevons + flaperons), and the name. Every
  option is offered at every size. It starts from the closest repository design (never from one made with the designer) and overrides the flags that differ,
  with the values that go with them from a same-size design that has the feature; where no design of that size has it,
  they are adapted from the nearest one (`src/wizard.js`, `ADAPT`): the FPV camera at the same place on the hatch, the
  drop bay, its payload and the belly pod scaled with the root chord (the top hatch shortened to end ahead of the
  slot), flaperons on a 1- or 2-section wing by switching it to 3 sections. The design is then balanced: the neutral
  point of the wing with or without winglets (`NP_SHIFT`), a longer nose (`nose_ext`; beyond the printer's height
  with a third fuselage section, `body_mid_len`) where the battery must sit further forward for the target static margin, a lighter battery where a glider is nose-heavy, up to 15 % static margin where the battery cannot go further aft; what
  still misses is listed below the choices. The chosen combination is balanced and checked first, then what every other choice would give: those that fail a design check are marked.
  `node test/wizard_combos.mjs` checks all combinations from the command line, also that the optimiser has a feasible start.
* **Design**: the settings on the left in plain words and units (`src/settings.js`): wingspan, printer, propulsion, tail, control surfaces, sweep, stability, motor and battery, the alignment pins of the fuselage joints (diameter, hole depth, clearance). One
  choice can stand for several parameters; the tooltip names them. Changed settings are marked, ↺ takes one back, *Undo all changes* all of them, to the design as it was made or opened.
  **Expert settings** has every parameter in its Customizer group (as in `designs/wing1860_fin_motor.scad`, with their documentation), with a search. Values there are OpenSCAD
  expressions; an airfoil-station editor for `airfoils`; settings that need each other change together (`flaperon`, `elevon_root`, `servo_place`: `controlPartners`), with a note above the list.
  The work is kept in the browser's local storage; **File** saves it as a `.scad` file and opens one.
* **Repair wizard…** (`src/repair.js`, `src/repair_ui.js`) lists what the analysis finds wrong with the design: tip stall, adverse yaw, too little roll, yaw or pitch stability, a wing that does
  not trim, a poorly damped Dutch roll, a quick spiral, roll control that reverses at speed, weak or soft carbon rods and flutter, a tip landing the wing does not survive, overloaded hinges, parts that do not fit or print, servos and climb. Each finding has one or more
  procedures (larger or additional fin, larger V-tail, winglets, sweep, twist, battery and nose, rods, a deeper wing with stiffer rods, hinges ...); take the best one, choose one, or leave the finding as it is. Every candidate is a full analysis of the
  design; a repair that causes another weak point or a failed check is not used. The result shows the figures before and after, what was tried, and what is left to do by hand. The design
  changes only with *Use these changes*, and *Undo* takes it back. The findings also appear below the verdict on their own.
  Large wings flutter and lose their roll control first: where no rod that fits is stiff enough, *Deeper wing, stiffer rods* thickens the airfoils (`root_thickness_scale`, `tip_thickness_scale`) in
  steps and sizes the rods again at each. The polars stay those of the unscaled airfoils with a drag factor for the thickness: *Optimise* afterwards designs airfoils for the new depth.
  Dutch roll and spiral come from a vortex lattice (`src/lateral.js`, a port of `tools/vlm_lat.py`), the rest from the estimates of the report: *Thorough* checks them with VLM and FEM.
* **See**: the aircraft, the exploded view or the exploded flap section in 3D (3D, top and side; more views,
  orthographic, wireframe and PNG in the … menu). The figures on the right update about 2–4 s after each change: the verdict of the
  design checks (TOO TALL, DOES NOT FIT, UNSTABLE, ...) with the failed ones spelled out, and the key figures as pictures
  (`src/dashboard.js`) - balance with battery, CG and neutral point, static margin, handling, airspeeds, speed polar with minimum sink and maximum L/D, glide ratio, lift
  along the wing, masses, print heights; hover for the numbers. With them the flight and load estimates (`src/flight.js`,
  no VLM or FEM needed): what your changes did against the starting design, circling, wind and speed to fly, flight time
  and distance, take-off weight, battery position with the CG limits, load limits with gusts and the carbon rods'
  strength, servo torque. Their assumptions are those of the desktop tools and stand in the report. Below them all figures as a table and every check and
  dimension by topic (`src/checks.js`). A turning symbol shows where something is still being computed.
* **Design report** (*View*, *PDF*, *HTML*, *Text* below the figures): the same document as `make report` writes (sections, tables, explanations, charts, pictures, bill of
  materials, all parameters), opened by a sheet of the key figures, as a standalone HTML page, a PDF (A4) or formatted
  plain text. Dynamic modes, structure, aeroelastics, propulsion, flight checks and service loads need the desktop tools
  and are named there with their make target.
* **Optimise, Quick**: the lifting-line optimiser of `tools/optimize_wing.py` (airfoil per station, sweep, washout,
  twist shape, plus any numeric parameter you add) on complete candidate designs, in parallel workers. The
  battery must balance each candidate from inside its bay: where it cannot, the nose grows (`nose_ext`). Limits the start
  design itself misses (yaw, stall, hinge depth, ...) are loosened to its values and named in the log, unless you choose
  "strict". Its last step sizes the carbon rods and places the hinges of the result (`src/structure.js`: strength, a flutter estimate
  fitted to the desktop tool, hinge loads from the lifting line); **Rods and hinges only** does just that for the design as it is.
  Then the balance is checked again with the new shape and rods (`balance` in `src/wizard.js`, as in a server run): the nose grows until the battery sits
  inside the fuselage, or gets shorter again. "Use the result" writes the result into the design, with its static margin as `target_sm`.
* **Print**: one button makes every printable part as STL, rendered by OpenSCAD compiled to WebAssembly, and downloads them as a ZIP with the design's `.scad` file (`include <base.scad>` + the changed
  values, the Makefile flags repeated) and the report (text, HTML and PDF). The design's *Printer* (its build volume, `bed`) decides the format (`src/printers.js`): for a Bambu Lab or Prusa printer the Print step offers a project for its slicer (with a list of the brand's models that hold the design) or the ZIP with STL files; a printer of another brand gets this ZIP. A Bambu Lab printer gets a Bambu Studio project: it puts the same parts on print plates with their print settings for that printer (`.3mf`, to open and slice; `src/bambu.js`), a Prusa printer gets PrusaSlicer projects, one `.3mf` per material in a ZIP (`src/prusa.js`; both: `src/plates.js`, `src/worker_plates.js`). Untick parts to leave them out; each finished part also has its own STL button. Each part has a preview window with its size as it stands on the bed (drag to turn, click to enlarge):
  its outer shape with the fin's groove and the hatch openings first (servo mounts and other small parts: with every recess and screw hole), then the STL itself. A change of the design drops the STLs made before it.
* **Optimise, Thorough** (with the local server, `tools/server.py`, http://localhost:8765): one button saves the design into `designs/` and runs
  `tools/pipeline.py`: analyse the configuration, optimise it into a new design (`<name>_opt`), analyse that, check every part for
  vase mode, write the full report and the build instructions. A progress bar, then the figures before and after, the documents (HTML, PDF, one ZIP)
  and *Open the new design*. Without a server the page says how to install and start it and offers the scripts of `setup/`.
  *Advanced* has the single tools with their logs, opens any design file and reloads `lib/`, `designs/` and
  `airfoils/`. Open the page from the server or from disk (it finds the server there); the server refuses the page on github.io.
* **Panes**: drag the bars beside the 3D view to change the widths of the settings and the figures (double click: default; kept in the browser; `src/panes.js`).
* **Phones and tablets**: up to 1050 px of width a bar with three buttons (*Settings*, *3D view*, *Analysis*; the last one is named after the step) replaces the splitters. An upright phone
  shows one pane at a time; a phone held sideways or a small tablet shows the 3D view beside the settings or the analysis, an upright tablet above them. One finger turns the aircraft, two move and zoom;
  a tap on a figure shows its value; a tap on "checks failed" goes to the checks. The optimiser and the STL export run on the device itself, so a computer is faster for them.

Without the server, the downloaded `.scad` goes into `designs/` of the repository: `make DESIGN=designs/<name>.scad
report` then adds what needs Python (VLM, FEM, print checks, renders, the report documents).

## Build

```sh
make web          # = cd web && npm install && node build.mjs  ->  web/dist/flyingwing.html
make web-test     # engine vs desktop OpenSCAD (needs `make reports` output to compare with)
make engines      # engine vs a fresh desktop OpenSCAD run of every design (CI)
make server-e2e   # the designer in headless Chrome driving the local server (a short full run with progress, documents and the new design; a single optimiser task)
make report-e2e   # the design report and its downloads (HTML, PDF, ZIP) in headless Chrome; checks their content and the PDF's structure
make flight-check # the flight, load, carbon rod and hinge estimates against closed forms and the desktop tools' results; the openings (fin groove, hatch) in the part previews (CI)
make bambu-check  # the Bambu Studio project: plates, settings, file structure, for every design's parts and every printer (CI); bambu-slice: also sliced by Bambu Studio, if installed
make prusa-check  # the PrusaSlicer projects likewise (CI); prusa-slice: also sliced by PrusaSlicer (PRUSA_SLICER=/path/to/PrusaSlicer)
make parts-e2e    # the view menu and the part previews of the Print step (turn, enlarge, export as a ZIP, design change) in headless Chrome
make ui-e2e       # the wizard's pages, the settings, menus and steps, the repair wizard and its Undo, in headless Chrome
make mobile-e2e   # the page on emulated phones and tablets: which panes are there, nothing wider than the screen, taps, turning the device, in headless Chrome
make wizard-e2e   # the wizard's balance (longer nose), the optimiser and Apply on its design, loading the file again, and "Rods and hinges only", in headless Chrome
make report-parity # the report's text against tools/make_report.py on the same data, every design (CI)
```

Node.js 18+ is needed to build, not to use the page. `npm install` fetches esbuild, three.js and
`openscad-wasm` (OpenSCAD 2025.07.18 with the Manifold backend; its WebAssembly binary is embedded in its JS).

## How it works

```
 lib/ designs/ airfoils/  (embedded)
            │
   src/scad/parse.js      OpenSCAD lexer + parser -> AST
   src/scad/compile.js    AST -> JavaScript (one function per OpenSCAD function / module)
   src/scad/runtime.js    OpenSCAD value semantics: vector arithmetic, ranges, degree trigonometry
                          (OpenSCAD's exact angles), str() number format, lookup(), the built-ins
   src/scad/engine.js     compile + run a design; the geometry calls go to a builder:
       ├─ NullBuilder     report / figures only
       ├─ capture.js      preview meshes (no CSG: the first child of a difference = the outer shapes, less the fin's groove and the hatch slots; small parts exactly)
       ├─ bsp.js          exact difference and intersection of small meshes, for those parts
       └─ csg.js          the evaluated tree as an OpenSCAD CSG file (like `openscad -o part.csg`)
            │
   worker_stl.js          OpenSCAD (WebAssembly, Manifold) renders the CSG file -> binary STL
```

Why a JavaScript engine: desktop OpenSCAD takes ~18 s to evaluate a design of this library and its
WebAssembly build ~140 s (an interpreter in an interpreter). Compiled to JavaScript the same code runs in
~0.8–1.5 s - fast enough for an interactive preview and an optimiser. For the STL the engine does the
evaluation and OpenSCAD only the geometry: ~2–4 s per part in the browser instead of minutes.

OpenSCAD rules the compiler reproduces: textual `include`, `use` (functions and modules only); an assignment
repeated in one scope keeps the position of the first and the value of the last (how a design overrides its
base; `-D` overrides work the same way); in a block all assignments run before the instantiations; function
lookup innermost scope first (function definitions, then variables holding function literals); dynamic `$`
variables; `[b : e]` with `b > e` is empty.

Pages: `src/index.html`, `src/style.css`, `src/app.js` (UI), `src/settings.js` (the settings in plain words), `src/viewer.js` (three.js), `src/model.js`
(parameters from the design files, the generated `.scad`), `src/optimizer.js`, `src/pool.js` (workers from Blob
URLs: they work from `file://`), `src/zip.js`, `src/server.js` (full run), `src/panes.js`. The report: `src/report_data.js` (numbers of `tools/report_data.scad`, text as in
`tools/make_report.py`), `src/report_charts.js` (charts), `src/flight.js`, `flight_figs.js`, `flight_text.js` (flight and load estimates: numbers,
pictures, text), `src/report_doc.js` (HTML with `tools/report.css`, PDF). `build.mjs` bundles it all with esbuild into one HTML file.

## Command line

`node web/cli.mjs design.scad -o out.echo [-D name=value ...]` evaluates a design like `openscad -o out.echo`
(echo, warnings; no geometry) on the same engine, without npm packages. `tools/optimize_wing.py` uses it to
evaluate its candidates ~20x faster than desktop OpenSCAD.

`node web/stl.mjs designs/x.scad outdir [--parts a,b] [--one-side] [--jobs N]` writes the STLs of a design with the page's own engine and
WebAssembly OpenSCAD: no desktop OpenSCAD needed. `node web/fix.mjs designs/x.scad` prints the wizard's balance and fits for a design file,
`node web/repair.mjs designs/x.scad` lists what the analysis finds wrong with it (`--fix` repairs it, `--out designs/y.scad` writes the result as a new design),
`node web/md2html.mjs` converts the reports to HTML.

## Verification (`make web-test`)

* `test/engine_vs_native.mjs`: the report of every design (`part="none"`, all ~70–90 lines) from the engine
  against `output/<design>/stl/report.txt` from desktop OpenSCAD: identical text, numbers to 2e-4 relative
  (all designs pass; the numbers are in fact identical at the 6 printed digits).
* `test/csg_vs_native.mjs`: every part of every design: engine CSG rendered by desktop OpenSCAD
  vs the STL `make` built from the design file: volume to 1e-4, bounding box to 0.01 mm (all pass; surface
  areas are listed: Manifold's sliver faces make them scatter by up to ~1 % on the servo boxes, as much as
  desktop OpenSCAD rendering its own CSG export does).
* The Print step's **reference mode** lets OpenSCAD (WebAssembly) evaluate the design file itself, for a
  spot check of the engine inside the browser (slow: 2–3 minutes per part).

## Limits

* The preview leaves out what CSG removes or trims (slits, ribs, holes; not the fin's groove and the hatch slots; intersections are shown clipped to
  the convex hull of the cutting shapes). The exported STLs are exact.
* `text()` (labels of the exploded views) is not drawn in the preview; the parts have no text.
* The VLM (`tools/vlm_wing.py`, AeroSandbox), the FEM study, the vase-mode and geometry checks of the STLs
  and the report sections built on them stay in the Python tool chain of the repository.
* The engine implements the OpenSCAD language the library uses. Unknown functions give a warning and `undef`
  like OpenSCAD; built-in modules it does not know (`import()`, `surface()`, ...) are passed on to OpenSCAD in
  the CSG export but are not drawn in the preview.
