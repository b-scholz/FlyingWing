## Design-to-manufacturing workflow

FlyingWing takes an aircraft from an interactive browser design to an analysed, validated and 3D-printed aircraft. The workflow uses a single parametric OpenSCAD design throughout: the browser makes exploration accessible, while the desktop toolchain provides the detailed engineering analysis and manufacturing checks.

```mermaid
flowchart TD
    A["1. WEB BROWSER<br/>Configure aircraft<br/>Edit parameters and view in 3D"]
    B["2. DESIGN OPTIMISATION<br/>Lifting-line optimiser<br/>Sweep, washout, airfoils and twist"]
    C["3. OPENSCAD DESIGN FILE<br/>Export .scad<br/>Portable parametric design"]
    D["4. ENGINEERING ANALYSIS<br/>Aerodynamics, VLM, FEM<br/>Aeroelasticity, propulsion and flight"]
    E["5. DESIGN VALIDATION<br/>Geometry and vase-mode checks<br/>Mass, balance and printability"]
    F["6. MANUFACTURING<br/>Export STL parts<br/>Slice and 3D print"]
    G["7. AIRCRAFT ASSEMBLY<br/>Spars, servos, electronics<br/>Build and prepare for flight"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    F --> G

    D -. "Refine design if needed" .-> C
    E -. "Correct and regenerate" .-> C
```

### 1. Design in the web browser

Start with the browser-based FlyingWing designer. No OpenSCAD or Python installation is needed to use the application.

- Select the aircraft configuration, wingspan, mission, propulsion and control surfaces.
- Adjust aerodynamic, geometric, structural and weight-and-balance parameters.
- Inspect the aircraft, individual components and exploded views in the interactive 3D viewer.
- Monitor aerodynamic figures and design checks as parameters change.
- Save your work locally in the browser.

The browser application is built with:

```bash
make web
```

Open `web/dist/flyingwing.html` in a browser.

### 2. Optimise the aerodynamic design

Use the integrated lifting-line optimiser to explore complete candidate designs.

The optimiser can vary:
- Airfoil selection at individual spanwise stations.
- Wing sweep and washout.
- Twist distribution.
- Additional numeric design parameters.

Compare candidate designs and apply the best result to the current configuration.

The optimisation is not a substitute for the subsequent engineering analysis. It provides a starting design for further verification.

### 3. Export the parametric OpenSCAD design

Download the optimised aircraft as a `.scad` file.

The exported file contains the selected design parameters and references the common FlyingWing OpenSCAD library. This keeps the design compact, editable and reproducible.

Place the downloaded file in `designs/`:

```text
designs/
    wing1860_fin_motor.scad
    wing1860_fin_motor_opt.scad
```

The `.scad` file becomes the input to the desktop engineering and manufacturing workflow.

### 4. Run engineering analysis and generate reports

With the [local server](README.md#local-server), the **Run** button of the *Heavyweight optimisation* tab does steps 2, 4 and 5 at once: it analyses the design, optimises it into a new one, analyses that, checks every part and writes the documents (`python tools/pipeline.py designs/<name>.scad` does the same).

For a single design without optimisation, use the repository's Makefile.

For example:

```bash
make DESIGN=designs/wing1860_fin_motor_opt.scad report
```

The analysis toolchain includes:

| Analysis | Purpose |
|---|---|
| Lifting-line analysis | Spanwise loading, polars, performance and stability |
| Vortex-lattice method (VLM) | Aerodynamic loads, elevon characteristics, flight envelope and dynamic modes |
| Finite-element analysis (FEM) | Wing structure, spars, hinges, joiners and load limits |
| Aeroelastic analysis | Flutter, divergence, control effectiveness and reversal |
| Propulsion analysis | Motor, propeller, battery and ESC selection |
| Flight analysis | Trim, CG envelope, stall progression, servo torque and flight behaviour |
| Service-load analysis | Launch, landing, motor and thermal loading |

Additional optimisation tools can determine spar dimensions and hinge positions.

The generated report includes:
- Aircraft configuration and design parameters.
- Weight and balance.
- Aerodynamic performance and stability.
- Structural and aeroelastic results.
- Manufacturing dimensions and component checks.
- Bills of materials and assembly illustrations.

Results are stored in:

```text
output/wing1860_fin_motor_opt/
    stl/
    report/
        README.md
        report.html
        report.pdf
```

### 5. Validate the design for manufacturing

Before printing, the toolchain checks the exported parts.

```bash
make DESIGN=designs/wing1860_fin_motor_opt.scad check
```

The checks include:

- Closed and consistently oriented STL meshes.
- Correct positioning on the build plate.
- Printer build-volume and component-fit checks.
- Vase-mode printability, including one connected island per layer.

The generic print-test workflow helps establish suitable temperature, extrusion flow, line width, layer height, spar clearance and slit dimensions for the printer and material.

```bash
make printtest
```

Follow the procedure in `docs/print-test.md`, enter the measurements and evaluate them:

```bash
make printtest-eval
```

### 6. Manufacture the aircraft

The generated STL files are ready to import into a slicer.

The aircraft is designed around vase-mode (spiralised outer contour) printing for its wing and fuselage sections. Structural features, including ribs, spar tubes and reinforcement, are integrated into the geometry.

Typical manufacturing steps:

1. Import the generated STL parts into the slicer.
2. Apply the validated material, nozzle, layer-height and line-width settings.
3. Print the wing sections and fuselage components in their specified orientations.
4. Print the separate structural and control components using their specified materials and settings.
5. Install carbon spars, joiners, hinges, servos and electronics.
6. Assemble the wings and fuselage according to the assembly instructions.

Refer to [Parts](#parts), [Print test](#print-test-temperature-flow-line-width-layer-height), [Slicer settings](#slicer-settings-vase--spiral-mode) and [Assembly](#assembly) for detailed manufacturing instructions.

### 7. Iterate

The process is intentionally iterative. Engineering analysis and manufacturing checks can identify opportunities to improve the aircraft.

Change the parametric design, re-run the optimiser or adjust individual parameters, and regenerate the reports and printable parts.

The same design definition is carried through the complete process, maintaining consistency between the browser preview, engineering calculations and manufactured components.


