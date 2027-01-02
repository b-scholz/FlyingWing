# FlyingWing: STL export, analysis, checks and a report folder per design.
#
#   make                 STLs + report + checks of DESIGN (default: designs/wing1860_fin_motor.scad)
#   make reports         the report folder of EVERY design in designs/ (output/<name>/report/README.md, html, pdf)
#   make report          the report folder of DESIGN: output/<name>/report/README.md (configuration, weights,
#                        performance, stability, parts and print checks, bill of materials, renders, diagrams,
#                        VLM and FEM results) + report.html / report.pdf
#   make html            only the HTML report: report.html (+ fem.html, aeroelastic.html, ... per analysis), styled, images beside it
#   make pdf             only the PDF report: report.pdf (design report + FEM, A4; needs Google Chrome or Chromium,
#                        CHROME=/path/to/chrome to choose one) and Node.js
#   make printtest       generic test prints for the slicer settings of every design (temperature tower, line-width
#                        coupons, rod-fit combs, slits, overhang): printtest/printtest.scad -> printtest/stl/,
#                        printtest/README.md (procedure, band table), printtest/measurements.csv (docs/print-test.md)
#   make printtest-eval  evaluate the filled-in measurements.csv -> printtest/results.md (settings + design parameters)
#   make stl             every printable part of DESIGN -> $(STL_DIR)/*.stl (+ report.txt)
#   make plates          the parts as a Bambu Studio project, on print plates with their settings (PRINTER="P1S"); for a Prusa
#                        printer (PRINTER="MK4S") as PrusaSlicer projects
#   make check           geometry + vase-mode checks of the STLs; fails if a part fails
#   make check-geometry  only: closed meshes, on the bed, fit the bed; fit checks of the design report
#   make check-vase      only: one island per layer (spiral mode), every LAYER mm (0.2)
#   make diagrams        only the lifting-line diagrams + data.json (~15 s)
#   make vlm             only the vortex-lattice analysis (~1 min)
#   make fem             only the structural analysis (FEM: spars, shell, hinges, impacts, the spar joiner and centre
#                        fuselage, load limits; ~6 min)
#   make propulsion      only the motor / prop / battery selection (powered designs; BEMT prop, motor model, the design's polar,
#                        mass and CG; ~10 s); `make propulsion PROP_ARGS=--apply` writes the chosen setup into the design
#   make aeroelastic     only flutter (p-k, body freedom), divergence, elevon effectiveness / reversal and the hinge
#                        placement from the FEM and the VLM (~4 min); `make aeroelastic AE_ARGS=--apply` writes the
#                        recommended hinge stations into the design
#   make avl             only the AVL cross-check (tools/avl_check.py: spiral, Dutch roll, roll from AVL beside the VLM,
#                        tip-stall margin; ~40 s); make avl-build builds AVL 3.40 into .tools/avl (gfortran, X11)
#   make xfoil           only the XFOIL cross-check of the NeuralFoil polars (tools/xfoil_check.py: the design's wing and
#                        elevon sections at its flight Re; ~2 min); make xfoil-build builds XFOIL 6.99 into .tools/xfoil
#   make cfd             polars of the whole aircraft from a Navier-Stokes solution (tools/cfd.py: OpenFOAM, RANS with transition; docs/cfd.md;
#                        ~9 min with CFD_ARGS="--level coarse", ~15 min else); make cfd-install gets OpenFOAM and Gmsh
#   make lat-validate    our lateral lattice (tools/vlm_lat.py) against AVL and the AeroSandbox VLM on every design
#                        -> docs/lateral-vlm-validation.md (~2 min, needs AVL)
#   make robustness      only the robustness study (tools/robustness.py: CG, tip twist, Re and Ncrit errors -> L/D, trim,
#                        margin, stall / tip stall, Dutch roll, spiral; ~2 min)
#   make loaded          only the loaded shape (tools/loaded_shape.py: elastic twist and flexible NP at 1 g, body-freedom
#                        flutter; LOADED_ARGS=--apply writes elastic_twist / np_flex: the twist and SM are the flying wing's)
#   make sweep-corr      the lifting line's sweep load correction from the VLM (tools/sweep_correct.py; SC_ARGS=--apply)
#   make flight          only the flight checks (tools/flight_checks.py: trim / static margin / loads on the flexible wing,
#                        servo torque, CG envelope, stall progression, adverse yaw and aileron differential, the circling
#                        polar of gliders, tumbling, the dynamic gust response on the flexible aircraft; ~3 min)
#   make fc              only the flight-controller parameters (tools/fc_params.py: INAV CLI, ArduPilot .param, PX4 script
#                        and fc.md from the VLM, FEM, flight checks and propulsion; ~1 min)
#   make holes           only the lightening-hole study (tools/fem_holes.py: rib web FE with the hole, mass vs strength,
#                        crash and print limits over hole_len / hole_height / hole_shrink; ~1 min)
#   make service         only the service loads (tools/service_loads.py: prop vs structure resonance, belly landing, hand
#                        launch, motor mount, heat; ~1 min)
#   make spars           spar sizing for flutter (tools/spar_opt.py: the lightest rods that pass strength, flutter, divergence
#                        and roll reversal; ~2 min, part of `make report`); `make spars SPAR_ARGS=--apply` writes them
#   make optimize-structure   the carbon rods, then the hinge stations (tools/optimize_structure.py; STRUCT_ARGS=--apply writes
#                        both into the design; make optimize / optimize-vlm with --apply run it on their result)
#   make renders         only the OpenSCAD renders (assembly, exploded views; ~2.5 min each, parallel with -j)
#   make report-txt      only the OpenSCAD design report ($(STL_DIR)/report.txt)
#   make -j8 ...         parts and renders build in parallel
#   make unit            unit tests (pytest): Python modules and the OpenSCAD library (tests/, ~30 s);
#                        make unit-openscad: the OpenSCAD ones on desktop OpenSCAD too
#   make integration     whole tools on wing1000_fin_motor in-process (fem, aeroelastic, flight, report chain; ~10 min)
#   make coverage        unit + integration tests under coverage -> output/coverage/index.html
#   make lint            library layering: no lib/*.scad file uses a name defined in a later one (tools/check_deps.py);
#                        every OpenSCAD / Python file has its license header (tools/license_headers.py adds missing ones)
#   make web             the browser designer: web/dist/flyingwing.html (one self-contained file, opens from disk:
#                        parameters, 3D preview, checks, optimiser, STL export with OpenSCAD WebAssembly; needs Node.js)
#   make printtest-page  the print-test page: web/dist/printtest.html (instructions of docs/print-test.md, the STLs to
#                        download, the bending-shear calculator; part of make web; make printtest-e2e tests it in Chrome)
#   make web-test        the browser engine against desktop OpenSCAD: every design's report, every part's STL
#                        (needs `make reports` output to compare with)
#   make build-guide     the build instructions: output/<name>/report/build.md (parts, cut lengths, slicer, assembly,
#                        balance, controls; make report adds build.html)
#   make optimize        tools/optimize_wing.py on DESIGN with the design's optimize_args (+ OPT_ARGS; OPT_ARGS=--apply
#                        writes the result into the design file); make optimize-vlm: tools/optimize_vlm.py likewise
#   make run             the full run of DESIGN (tools/pipeline.py): analyse, optimise shape + rods + hinges, analyse the new
#                        design, check every part (vase mode), write its report (HTML, PDF) with before / after and the build
#                        instructions; the result is a new design <name>_opt. No AVL / XFOIL (RUN_ARGS=--help: options)
#   make serve           the local server (tools/server.py, http://localhost:8765): the browser designer's "Full run" tab
#                        does the same with one button
#   make shutdown        stop every running server of this user, on any port (tools/stop_server.py)
#   make test            what CI runs: lint, Python smoke test, server smoke test, golden values, report-parity, flight-check, engines
#   make golden          key figures of every design (geometry, mass, CG / NP, lifting line, stability, report checks)
#                        against tests/golden/*.json; make golden-update rewrites them after an intended change
#   make engines         every design's report: the JS engine against a fresh desktop OpenSCAD run
#   make lock            re-resolve requirements.txt and write requirements.lock (what make venv installs)
#
#   make DESIGN=designs/wing1860_fin_motor_opt.scad    -> output/wing1860_fin_motor_opt/stl/, output/wing1860_fin_motor_opt/report/
#
# Layout: output/<design>/stl/ (parts + report.txt), output/<design>/report/ (documents, diagrams, data)
#   make PY=/path/to/python ...           use an existing Python with the packages of requirements.txt
#
# Only what changed is rebuilt (the design files, lib/*.scad, airfoils/*.scad, the tools).

DESIGN   ?= designs/wing1860_fin_motor.scad
NAME     := $(basename $(notdir $(DESIGN)))
OUTPUT   ?= output/$(NAME)
STL_DIR  ?= $(OUTPUT)/stl
OUT      ?= $(OUTPUT)/report
OPENSCAD ?= openscad
VENV     ?= .venv
PY       ?= $(VENV)/bin/python
LAYER    ?= $(or $(shell sed -n 's/^layer_height[[:space:]]*=[[:space:]]*\([0-9.]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1),0.2)
DESIGNS  := $(filter-out designs/_%,$(wildcard designs/*.scad))

# a design depends on its own file, the base design it includes, the library and the airfoils
SRC := $(sort $(DESIGN) designs/wing1860_fin_motor.scad) $(wildcard lib/*.scad) $(wildcard airfoils/*.scad)

# wing_sections of the design (4: root mid flap tip + elevon elevon_tip; 3: without mid; 2: root outer + elevon; 1: wing + elevon); the design
# overrides the base design, which sets the default
SECTIONS := $(shell sed -n 's/^wing_sections[[:space:]]*=[[:space:]]*\([0-9]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
# elevon_root (elevon from the root face: two elevon parts with 2 sections, one per wing section with 4) and servo_place
# (fuselage: a servo_cradle and, without a drop bay, its servo_foot per side instead of the wing's servo box, cover and horn), read the same way
ELROOT := $(shell sed -n 's/^elevon_root[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
SPLACE := $(shell sed -n 's/^servo_place[[:space:]]*=[[:space:]]*"\([a-z]*\)".*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
# mid_count (4 sections: mid mid2 mid3 ...) and flaperon (one flaperon part per root / mid section)
MIDC     := $(or $(shell sed -n 's/^mid_count[[:space:]]*=[[:space:]]*\([0-9]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1),1)
ifneq ($(SECTIONS),4)
MIDC     := 0
endif
FLAPERON := $(shell sed -n 's/^flaperon[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
# (2 .. n: empty for n < 2; BSD seq would count down)
upto = $(shell i=2; while [ $$i -le $(1) ]; do echo $$i; i=$$((i + 1)); done)
MIDS     := $(if $(filter-out 0,$(MIDC)),mid) $(addprefix mid,$(call upto,$(MIDC)))
FPSEC    := $(or $(shell sed -n 's/^flaperon_sections[[:space:]]*=[[:space:]]*\([0-9]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1),0)
FPN      := $(if $(filter 0,$(FPSEC)),$(shell echo $$(($(MIDC) + 1))),$(FPSEC))
FLAPERONS := $(if $(filter true,$(FLAPERON)),flaperon $(addprefix flaperon,$(call upto,$(FPN))))
# servo_place = "none": a free-flying wing, no control surfaces, hinges or servos
FREE     := $(filter none,$(SPLACE))
ifeq ($(SECTIONS),1)
WING_PARTS := wing $(if $(FREE),,elevon)
else ifeq ($(SECTIONS),2)
WING_PARTS := root outer $(if $(FREE),,elevon $(if $(filter true,$(ELROOT)),elevon_tip))
else
# (elevon_root: one elevon part per wing section, elevon elevon2 ... elevon_tip - root, mid_count mids, flap, tip)
ELEVONS    := elevon $(if $(filter true,$(ELROOT)),$(addprefix elevon,$(call upto,$(shell echo $$(($(MIDC) + 2)))))) elevon_tip
WING_PARTS := root $(MIDS) flap $(if $(FREE),,$(ELEVONS)) tip $(FLAPERONS)
endif
DROPBAY := $(shell sed -n 's/^drop_bay[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
# (a flaperon wing has both: fuselage servos for the flaperons, wing servos for the elevons)
ifeq ($(SPLACE),none)
SERVO_PARTS :=
else ifeq ($(SPLACE),fuselage)
SERVO_PARTS := servo_cradle $(if $(filter true,$(DROPBAY)),,servo_foot) $(if $(filter true,$(FLAPERON)),servo_box servo_cover servo_horn)
else
SERVO_PARTS := servo_box servo_cover servo_horn
endif
# winglet = true: winglet_root and winglet per side
WINGLET := $(shell sed -n 's/^winglet[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
# root_flange > 0 (with root_cap): fused plates behind the root face, the spar tunnels and their joiner_collar parts
RFLANGE := $(shell sed -n 's/^root_flange[[:space:]]*=[[:space:]]*\([0-9.]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
CAMMOUNT := $(shell sed -n 's/^cam_mount[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
# v_tail = true: two panels (vtail) in the printed vtail_mount, in the fin's place
VTAIL  := $(shell sed -n 's/^v_tail[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
SIDED  := $(WING_PARTS) $(SERVO_PARTS) $(if $(filter true,$(WINGLET)),winglet_root winglet) $(if $(filter true,$(CAMMOUNT)),cam_mount) $(if $(filter true,$(VTAIL)),vtail) joiner $(if $(filter-out 0 0.0,$(RFLANGE)),joiner_collar)
# motor = false (glider): no motor mount; fin = false: no fin
DROPREL := $(shell sed -n 's/^drop_release[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
MOTOR  := $(shell sed -n 's/^motor[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
FIN    := $(shell sed -n 's/^fin[[:space:]]*=[[:space:]]*\([a-z]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
BODYMID := $(shell sed -n 's/^body_mid_len[[:space:]]*=[[:space:]]*\([0-9.]*\).*/\1/p' $(DESIGN) designs/wing1860_fin_motor.scad | head -n 1)
SINGLE := $(if $(FREE),,hinges) body_nose $(if $(filter-out 0 0.0,$(BODYMID)),body_mid) body_tail body_end hatch_nose hatch_tail $(if $(filter true,$(DROPBAY)),drop_door $(if $(filter true,$(DROPREL)),release_mount drop_latch)) $(if $(filter false,$(MOTOR)),,motor_mount) \
          $(if $(filter false,$(FIN)),,fin) $(if $(filter true,$(VTAIL)),vtail_mount) joiner_base
SIDED_STL  := $(foreach p,$(SIDED),$(STL_DIR)/$(p)_left.stl $(STL_DIR)/$(p)_right.stl)
SINGLE_STL := $(SINGLE:%=$(STL_DIR)/%.stl)
STLS       := $(SIDED_STL) $(SINGLE_STL)
REPORT_TXT := $(STL_DIR)/report.txt

DIAGRAMS := $(addprefix $(OUT)/,planform.png spanwise.png polar.png mass.png stability.png data.json)
VLM      := $(OUT)/vlm.txt $(OUT)/vlm_loading.png
RENDERS  := $(addprefix $(OUT)/,assembly.png exploded.png $(if $(FREE),,exploded_flap.png))
BUILD    := $(OUT)/build.md
FEM      := $(OUT)/fem.md
AE       := $(OUT)/aeroelastic.md
SPARS    := $(OUT)/spars.md
FLIGHT   := $(OUT)/flight.md
AVLCHK   := $(OUT)/avl.md
XFCHK    := $(OUT)/xfoil.md
CFD      := $(OUT)/cfd.md
ROBUST   := $(OUT)/robustness.md
LOADED   := $(OUT)/loaded.md
SERVICE  := $(OUT)/service.md
HOLES    := $(OUT)/holes.md
FC       := $(OUT)/fc.md
PROP     := $(if $(filter true,$(shell sed -n 's/^motor *= *\([a-z]*\).*/\1/p' $(DESIGN) | tail -1)),$(OUT)/propulsion.md,$(if $(filter false,$(shell sed -n 's/^motor *= *\([a-z]*\).*/\1/p' $(DESIGN) | tail -1)),,$(OUT)/propulsion.md))
# the analyses of the report that model the control surfaces: not for a free-flying design (tools/design_io.py need_controls)
ANALYSES := $(if $(FREE),,$(OUT)/.vlm $(ROBUST) $(LOADED) $(FEM) $(AE) $(SPARS) $(FLIGHT) $(SERVICE) $(HOLES) $(FC))
PT_DIR   := printtest
MATERIAL := tools/material.py $(wildcard $(PT_DIR)/material.json)   # (the LW-PLA constants measured by the bending-shear test)
HTML     := $(OUT)/report.html
PDF      := $(OUT)/report.pdf
EXPORT   := tools/export_report.py tools/report.css web/md2html.mjs
CHECK    := $(PY) tools/check_parts.py --stl $(STL_DIR) --design $(DESIGN) --report $(REPORT_TXT) --out $(OUT) --step $(LAYER)

# OpenSCAD cameras (gimbal: translate, rotate, distance; --viewall fits the distance) and label rotation.
# The labels lie flat in XY: a view turned about Z needs label_rot turned by the same angle to stay
# readable. Exploded view: span across the image, nose down (like exploded_view.jpg).
CAM_assembly      := 0,0,0,55,0,215,1
CAM_exploded      := 0,0,0,20,0,270,1
CAM_exploded_flap := 0,0,0,20,0,0,1
LROT_assembly      := 0
LROT_exploded      := 270
LROT_exploded_flap := 0

.PHONY: shutdown plates bambu-check bambu-slice prusa-check prusa-slice printtest-page printtest-e2e all reports report stl report-txt check check-geometry check-vase diagrams vlm renders fem aeroelastic propulsion avl avl-build xfoil xfoil-build cfd cfd-install lat-validate robustness loaded sweep-corr flight service holes fc spars html pdf printtest printtest-eval venv lock lint web web-test engines golden golden-update pytest-smoke unit unit-openscad integration coverage test build-guide optimize optimize-vlm optimize-structure serve run server-test server-e2e report-e2e parts-e2e mobile-e2e ui-e2e wizard-e2e report-parity flight-check \
        clean clean-stl clean-reports distclean help
.DELETE_ON_ERROR:

all: stl report check

help:
	@sed -n '2,/^$$/p' Makefile | sed 's/^# \{0,1\}//'

# ---------------------------------------------------------------- every design
reports:
	@for d in $(DESIGNS); do \
	  echo "== $$d"; $(MAKE) --no-print-directory DESIGN=$$d report || exit 1; done

# ---------------------------------------------------------------- STL export
stl: $(STLS) $(REPORT_TXT)

# root_left.stl -> part "root", side "left"
$(SIDED_STL): $(STL_DIR)/%.stl: $(SRC)
	@echo "-> $@"; mkdir -p $(@D)
	@stem=$*; $(OPENSCAD) --backend=Manifold -q -o $@ -D "part=\"$${stem%_*}\"" -D "side=\"$${stem##*_}\"" $(DESIGN)

$(SINGLE_STL): $(STL_DIR)/%.stl: $(SRC)
	@echo "-> $@"; mkdir -p $(@D)
	@$(OPENSCAD) --backend=Manifold -q -o $@ -D 'part="$*"' $(DESIGN)

report-txt: $(REPORT_TXT)
$(REPORT_TXT): $(SRC)
	@echo "-> $@"; mkdir -p $(@D)
	@$(OPENSCAD) -o $@.echo -D 'part="report"' $(DESIGN) 2>/dev/null
	@sed 's/^ECHO: //; s/"//g' $@.echo > $@ && rm -f $@.echo

# ---------------------------------------------------------------- report folder
report: $(OUT)/README.md $(HTML) $(PDF)

$(OUT)/README.md: $(BUILD) $(OUT)/.diagrams $(OUT)/.checked $(PROP) $(ANALYSES) $(RENDERS) tools/make_report.py web/src/report_free.js | $(PY)
	$(PY) tools/make_report.py $(DESIGN) --out $(OUT) --stl $(STL_DIR)

# lifting line of lib/estimate.scad: planform, spanwise solution, polars, masses, stability + data.json
diagrams: $(DIAGRAMS)
$(OUT)/.diagrams: $(SRC) tools/plot_analysis.py tools/report_data.scad | $(PY)
	@mkdir -p $(OUT)
	$(PY) tools/plot_analysis.py $(DESIGN) --out $(OUT)
	@touch $@
$(DIAGRAMS): $(OUT)/.diagrams

# vortex lattice (AeroSandbox): comparison table, elevon polars, flight envelope, dynamic modes, span loading
vlm: $(VLM)
$(OUT)/.vlm: $(SRC) tools/vlm_wing.py | $(PY)
	@mkdir -p $(OUT)
	$(PY) tools/vlm_wing.py $(DESIGN) --plot $(OUT)/vlm_loading.png > $(OUT)/vlm.txt
	@touch $@
$(VLM): $(OUT)/.vlm

# HTML (report.html, fem.html, aeroelastic.html) and PDF (report.pdf: all documents, A4) from the markdown (web/md2html.mjs + headless Chrome)
html: $(HTML)
pdf: $(PDF)
$(HTML): $(OUT)/README.md $(EXPORT) | $(PY)
	$(PY) tools/export_report.py $(OUT) --html
$(PDF): $(OUT)/README.md $(EXPORT) | $(PY)
	$(PY) tools/export_report.py $(OUT) --pdf

# print test: STLs + procedure (README.md) + measurements.csv; evaluation of the filled-in measurements
printtest: $(PT_DIR)/README.md
$(PT_DIR)/README.md: $(PT_DIR)/printtest.scad lib/printtest.scad lib/util.scad tools/print_test.py | $(PY)
	$(PY) tools/print_test.py export --dir $(PT_DIR)
	$(PY) tools/print_test.py plan --dir $(PT_DIR)
printtest-eval: $(PT_DIR)/README.md
	$(PY) tools/print_test.py evaluate --dir $(PT_DIR)

# structural analysis (PyNite FEM): fem.md + fem_*.png + fem.json; uses the VLM's stall CL and inertias
fem: $(FEM)
$(FEM): $(SRC) tools/fem_wing.py $(MATERIAL) tools/joiner_fem.py $(OUT)/.vlm | $(PY)
	$(PY) tools/fem_wing.py $(DESIGN) --out $(OUT)

# aeroelastics (p-k flutter with the reduced FEM wing, Theodorsen strips on the VLM lift slopes) and hinge placement
aeroelastic: $(AE)
$(AE): $(SRC) tools/aeroelastic.py tools/fem_wing.py $(MATERIAL) $(OUT)/.vlm | $(PY)
	$(PY) tools/aeroelastic.py $(DESIGN) --out $(OUT) $(AE_ARGS)

# motor / prop / battery selection (BEMT prop, three-constant motor, the trimmed polar; not for gliders)
propulsion: $(PROP)
$(OUT)/propulsion.md: $(SRC) $(OUT)/.diagrams tools/propulsion.py tools/data/motors.csv | $(PY)
	$(PY) tools/propulsion.py $(DESIGN) --out $(OUT) $(PROP_ARGS)

# build instructions: parts, bought parts with cut lengths, slicer settings, assembly steps, balance, controls
build-guide: $(BUILD)
$(BUILD): $(SRC) tools/build_guide.py tools/design_io.py | $(PY)
	$(PY) tools/build_guide.py $(DESIGN) --out $(OUT) --stl $(STL_DIR)

# optimisers (their options: the design's optimize_args / optimize_vlm_args, then OPT_ARGS; OPT_ARGS=--apply writes
# the result into the design file)
optimize: | $(PY)
	$(PY) tools/optimize_wing.py --design $(DESIGN) $(OPT_ARGS)
optimize-vlm: | $(PY)
	$(PY) tools/optimize_vlm.py --design $(DESIGN) $(OPT_ARGS)

# local server for the browser designer (tools/server.py): designs, jobs (make targets, optimisers), outputs
SERVER_PORT ?= 8765
serve: web/dist/flyingwing.html | $(PY)
	$(PY) tools/server.py --port $(SERVER_PORT)

# stop every running server, whatever its port, version or folder (needs no packages: any python3)
shutdown:
	@python3 tools/stop_server.py

# the full run: analysis, optimisation, analysis of the new design, all documents
run: | $(PY)
	$(PY) tools/pipeline.py $(DESIGN) $(RUN_ARGS)

# AVL cross-check: spiral, Dutch roll and roll from AVL's derivatives beside the VLM's, tip-stall margin
# (tools/build_avl.sh builds AVL into .tools/avl; without it the VLM column only)
avl: $(AVLCHK)
$(AVLCHK): $(SRC) tools/avl_check.py tools/vlm_wing.py $(OUT)/.vlm | $(PY)
	$(PY) tools/avl_check.py $(DESIGN) --out $(OUT) $(AVL_ARGS)
avl-build:
	bash tools/build_avl.sh

# XFOIL cross-check of the NeuralFoil polars on the design's own sections (tools/build_xfoil.sh builds XFOIL into
# .tools/xfoil; without it the check is skipped)
xfoil: $(XFCHK)
$(XFCHK): $(SRC) tools/xfoil_check.py tools/xfoil.py tools/vlm_wing.py | $(PY)
	$(PY) tools/xfoil_check.py $(DESIGN) --out $(OUT)
xfoil-build:
	bash tools/build_xfoil.sh

# polars of the whole aircraft from a Navier-Stokes solution (OpenFOAM; without it the run is skipped). Finished points are kept in
# $(OUT)/cfd_points.json. Not part of `make report`, which shows its verdict if it is there
cfd: $(CFD)
$(CFD): $(SRC) tools/cfd.py tools/cfd_geom.py tools/cfd_mesh.py tools/openfoam.py | $(PY)
	$(PY) tools/cfd.py $(DESIGN) --out $(OUT) $(CFD_ARGS)
cfd-install: | $(PY)
	$(PY) tools/install_openfoam.py

# our lateral lattice vs AVL on every design (the Dutch roll of tools/optimize_vlm.py --dr-model py)
lat-validate: | $(PY)
	$(PY) tools/vlm_lat.py $(filter-out designs/_% designs/test.scad,$(wildcard designs/*.scad)) --md docs/lateral-vlm-validation.md

# robustness to CG, twist, Reynolds number and Ncrit errors (VLM + NeuralFoil)
robustness: $(ROBUST)
$(ROBUST): $(SRC) tools/robustness.py tools/vlm_wing.py tools/avl_check.py $(OUT)/.vlm | $(PY)
	$(PY) tools/robustness.py $(DESIGN) --out $(OUT) $(ROBUST_ARGS)

# loaded shape: elastic twist and flexible NP at 1 g (LOADED_ARGS=--apply writes elastic_twist, np_flex), body-freedom flutter
loaded: $(LOADED)
$(LOADED): $(SRC) tools/loaded_shape.py tools/flight_checks.py $(AE) | $(PY)
	$(PY) tools/loaded_shape.py $(DESIGN) --out $(OUT) $(LOADED_ARGS)

# sweep load correction for the lifting line from the VLM (SC_ARGS=--apply writes sweep_corr into the design)
sweep-corr: | $(PY)
	$(PY) tools/sweep_correct.py $(DESIGN) --out $(OUT) $(SC_ARGS)

# flight checks: flexible-wing trim, servo torque, CG envelope, stall progression, roll / adverse yaw, circling polar
flight: $(FLIGHT)
$(FLIGHT): $(SRC) tools/flight_checks.py tools/flight_dyn.py tools/aeroelastic.py $(FEM) $(OUT)/.vlm | $(PY)
	$(PY) tools/flight_checks.py $(DESIGN) --out $(OUT) $(FLIGHT_ARGS)

# service loads: resonance with the prop, belly landing, hand launch, motor mount, heat (uses fem.json, propulsion.json)
# flight-controller parameters (INAV, ArduPilot, PX4) from the VLM and the other analyses
fc: $(FC)
$(FC): $(SRC) tools/fc_params.py tools/vlm_wing.py $(FLIGHT) $(FEM) $(PROP) $(OUT)/.vlm | $(PY)
	$(PY) tools/fc_params.py $(DESIGN) --out $(OUT)

# lightening holes: strength vs weight (holes.md + holes_study.png + holes.json; the shell loads of tools/fem_wing.py)
holes: $(HOLES)
$(HOLES): $(SRC) tools/fem_holes.py tools/fem_wing.py $(MATERIAL) $(OUT)/.vlm | $(PY)
	$(PY) tools/fem_holes.py $(DESIGN) --out $(OUT)

service: $(SERVICE)
$(SERVICE): $(SRC) tools/service_loads.py tools/aeroelastic.py $(FEM) $(PROP) $(OUT)/.vlm | $(PY)
	$(PY) tools/service_loads.py $(DESIGN) --out $(OUT) $(SERVICE_ARGS)

# carbon rods: the lightest that carry the loads and keep the flutter margin (spars.md; SPAR_ARGS=--apply writes them)
$(SPARS): $(SRC) tools/spar_opt.py tools/aeroelastic.py tools/fem_wing.py $(MATERIAL) $(OUT)/.vlm | $(PY)
	$(PY) tools/spar_opt.py $(DESIGN) --out $(OUT)
spars: $(OUT)/.vlm | $(PY)
	$(PY) tools/spar_opt.py $(DESIGN) --out $(OUT) $(SPAR_ARGS)
# the carbon rods, then the hinge stations (STRUCT_ARGS=--apply writes both into the design)
optimize-structure: $(OUT)/.vlm | $(PY)
	$(PY) tools/optimize_structure.py $(DESIGN) --out $(OUT) $(STRUCT_ARGS)

# OpenSCAD renders (full render: the headless preview draws nothing)
renders: $(RENDERS)
$(RENDERS): $(OUT)/%.png: $(SRC) tools/autocrop.py | $(PY)
	@echo "-> $@ (render, ~2.5 min)"; mkdir -p $(@D)
	@$(OPENSCAD) --backend=Manifold -q -D 'part="$*"' -D 'label_rot=$(LROT_$*)' --render --imgsize=2400,1500 \
	  --viewall --autocenter --camera=$(CAM_$*) --projection=p --colorscheme=Tomorrow -o $@ $(DESIGN)
	@$(PY) tools/autocrop.py $@

# ---------------------------------------------------------------- Bambu Studio project
# every part on a print plate with its settings: output/<design>/<design>_bambu.3mf (PRINTER="P1S": see README.md)
plates: $(STLS)
	node web/plates.mjs $(DESIGN) $(STL_DIR) $(dir $(STL_DIR)) $(if $(PRINTER),--printer "$(PRINTER)")

# ---------------------------------------------------------------- checks of the exported parts
# .checked records the results for the report (never fails the build); `make check` fails on a failed part
$(OUT)/.checked: $(STLS) $(REPORT_TXT) tools/check_parts.py | $(PY)
	@mkdir -p $(OUT)
	-@$(CHECK) geometry vase | grep -E "^(geometry|vase):|FAIL"
	@touch $@

check: $(OUT)/.checked
	@grep -q "geometry: OK" $(OUT)/geometry_check.txt && grep -q "vase: OK" $(OUT)/vase_check.txt \
	  && echo "checks OK ($(OUT)/geometry_check.txt, vase_check.txt)" \
	  || { echo "CHECK FAILED: see $(OUT)/geometry_check.txt, vase_check.txt"; exit 1; }

check-geometry: $(STLS) $(REPORT_TXT) | $(PY)
	@mkdir -p $(OUT); $(CHECK) geometry

check-vase: $(STLS) | $(PY)
	@mkdir -p $(OUT); $(CHECK) vase

# ---------------------------------------------------------------- library layering
lint: | $(PY)
	@$(PY) tools/check_deps.py
	@$(PY) tools/license_headers.py --check

# ---------------------------------------------------------------- browser designer (web/)
NPM ?= npm
web/node_modules: web/package.json
	cd web && $(NPM) install --no-audit --no-fund && touch node_modules
web: web/dist/flyingwing.html web/dist/printtest.html
printtest-page: web/dist/printtest.html
web/dist/flyingwing.html: web/node_modules web/build.mjs $(wildcard web/src/*.js web/src/scad/*.js web/src/*.html web/src/*.css) \
                          $(wildcard lib/*.scad) $(wildcard designs/*.scad) $(wildcard airfoils/*.scad)
	cd web && node build.mjs
# the print-test page: test pieces to download, instructions (docs/print-test.md), the bending-shear calculator
web/dist/printtest.html: web/node_modules web/printtest.mjs web/src/beam_eval.js web/src/printtest_app.js web/src/printtest.css web/src/zip.js \
                         docs/print-test.md $(wildcard docs/images/printtest_* docs/images/beam_*) printtest/printtest.scad lib/printtest.scad lib/util.scad
	cd web && node printtest.mjs
web-test: web/node_modules
	cd web && node test/engine_vs_native.mjs --cached && node test/csg_vs_native.mjs && node test/wizard_combos.mjs

# ---------------------------------------------------------------- tests (CI: .github/workflows/ci.yml)
# engines: every design's report echo from the JS engine against a fresh desktop OpenSCAD run (no output/ needed)
engines: web/node_modules
	cd web && node test/engine_vs_native.mjs
# golden values: key figures of every design against tests/golden/*.json (JS engine, ~25 s)
golden: web/node_modules
	node tests/golden.mjs
golden-update: web/node_modules
	node tests/golden.mjs --update
# unit tests (pytest.ini): the Python modules (tests/python/) and the OpenSCAD library (tests/scad/, on the JS engine);
# unit-openscad also runs the OpenSCAD tests on desktop OpenSCAD (minutes)
unit: | $(PY)
	$(PY) -m pytest
unit-openscad: | $(PY)
	$(PY) -m pytest -m openscad tests/test_scad.py
# whole tools on designs/wing1000_fin_motor.scad (fem, aeroelastic, flight, service, holes, spars, the report chain; ~10 min)
integration: | $(PY)
	$(PY) -m pytest -m integration tests/python
# line coverage of tools/ by the unit and integration tests (.coveragerc) -> output/coverage/index.html
coverage: | $(PY)
	mkdir -p output/coverage
	$(PY) -m coverage erase
	$(PY) -m coverage run -m pytest -m "not openscad"
	FW_TEST_INTEGRATION=1 $(PY) -m coverage run --append -m pytest -m integration tests/python
	$(PY) -m coverage report --sort=miss
	$(PY) -m coverage html -d output/coverage
# Python tools: compile, the package imports, the subprocess helper
pytest-smoke: | $(PY)
	$(PY) -m compileall -q tools
	$(PY) -c "import tools.fwrun, tools.check_parts, tools.fem_wing, tools.optimize_wing, tools.airfoil_gen, tools.design_io, tools.build_guide, tools.server, tools.avl_check, tools.vlm_eval, tools.optimize_vlm, tools.loaded_shape, tools.sweep_correct, tools.robustness, tools.xfoil, tools.xfoil_check, tools.vlm_lat, tools.openfoam, tools.cfd_geom, tools.cfd_mesh, tools.cfd, tools.cfd_flow, tools.polars, tools.install_openfoam"
# the local server: protocol, guards, a job (no browser); server-e2e: the designer in headless Chrome driving it
server-test: | $(PY)
	$(PY) tests/server_smoke.py
server-e2e: web/dist/flyingwing.html
	cd web && node test/server_e2e.mjs
# the designer's report downloads (HTML, PDF, in the ZIP) in headless Chrome, from the page on disk (no server)
printtest-e2e: web/dist/printtest.html
	cd web && node test/printtest_e2e.mjs
# the browser's design report against make_report.py on the same data: the same text and tables (~30 s)
report-parity: web/node_modules | $(PY)
	cd web && PYTHON="$(abspath $(PY))" node test/report_parity.mjs
# the browser's flight and load estimates against closed forms and the desktop tools' results, the repair wizard (~4 min)
flight-check: web/node_modules
	cd web && node test/flight_check.mjs && node test/structure_check.mjs && node test/preview_check.mjs && node test/balance_check.mjs && node test/span_check.mjs && node test/repair_check.mjs
report-e2e: web/dist/flyingwing.html
	cd web && node test/report_e2e.mjs
# the wizard's balance and the optimiser on its design, in headless Chrome
parts-e2e: web/dist/flyingwing.html
	cd web && node test/parts_e2e.mjs
ui-e2e: web/dist/flyingwing.html
	cd web && node test/ui_e2e.mjs
mobile-e2e: web/dist/flyingwing.html
	cd web && node test/mobile_e2e.mjs
wizard-e2e: web/dist/flyingwing.html
	cd web && node test/wizard_e2e.mjs
# the Bambu Studio project: plates and settings (bambu-slice: Bambu Studio, if installed, slices one for every printer)
bambu-check:
	cd web && node test/bambu_check.mjs
bambu-slice:
	cd web && node test/bambu_check.mjs --slice
# the PrusaSlicer projects likewise (PRUSA_SLICER=/path/to/PrusaSlicer)
prusa-check:
	cd web && node test/prusa_check.mjs
prusa-slice:
	cd web && node test/prusa_check.mjs --slice
test: lint pytest-smoke unit server-test golden report-parity flight-check bambu-check prusa-check engines

# ---------------------------------------------------------------- Python environment
venv: $(VENV)/bin/python
$(VENV)/bin/python: requirements.lock
	python3 tools/start.py --setup-only --no-web --no-openfoam --venv $(VENV)
	@touch $@
# re-resolve requirements.txt (ranges) in a scratch venv and lock the result
lock:
	rm -rf $(VENV).lock && python3 -m venv $(VENV).lock && $(VENV).lock/bin/pip install -q -r requirements.txt
	{ echo "# locked versions of requirements.txt and everything they pull in ($$($(VENV).lock/bin/python -V); make lock regenerates this)"; \
	  $(VENV).lock/bin/pip freeze --exclude-editable; } > requirements.lock && rm -rf $(VENV).lock

# ---------------------------------------------------------------- cleanup
clean:
	rm -rf $(OUT)
clean-reports:
	rm -rf output/*/report
clean-stl:
	rm -f $(STLS) $(REPORT_TXT)
distclean: clean-reports
	rm -rf $(VENV)
