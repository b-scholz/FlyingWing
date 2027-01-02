#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Build instructions of one design: output/<design>/report/build.md (make build-guide; make report adds build.html).

Everything comes from the design file: the parts it has (lib/parts.scad ALL_PARTS), their print heights and
footprints, the bill of materials with the cut lengths (lib/bom.scad), the features that decide the steps (wing
sections, control drive, joiner, hatch, tail, winglets, drop bay, camera), the balance point and battery position,
the control throws, the slicer values (line widths, layer height, slits) and the design's own build_notes. The
renders of the report folder (assembly, exploded views) are shown where they exist.

usage: tools/build_guide.py designs/<name>.scad [--out output/<name>/report] [--stl output/<name>/stl]
"""
import argparse
import json
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design_io as D

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

VALS = {k: k for k in ("span", "bw", "AREA", "AUW", "M_EMPTY", "battery_mass", "battery_cells", "battery_size", "CG_TGT",
                       "CG_BUILT", "X_NOSE", "X_BATT_BUILT", "target_sm", "elevon_throw", "line_width", "body_lw",
                       "layer_height", "slit_w", "one_sec", "two_sec", "MIDN", "BM_ON", "FS", "ST_UP", "ST_WAY",
                       "WS", "EL_TWO", "EL_PIN", "flaperon", "winglet", "motor", "fin", "v_tail", "vt_dihedral", "drop_bay", "RL_ON", "JB_FLOOR", "JP_ON", "cam_mount", "AR_ON",
                       "ALL_PARTS", "HS_N", "cg_mark", "tail_ballast", "DE_BUILT", "servo_place", "build_notes",
                       "main_spar_d", "rear_spar_d", "V_CRUISE", "SM_BUILT", "bed", "FREE", "washout", "CL_BUILT", "BAY", "align_rod")}
VALS.update(xle0="xle(0)", ar_on=f"[for (j = [0, 1]) AR_ON && ar_on(j)]", dr_name="FS ? DR_NAME : \"\"",
            fp_n="flaperon ? FP_N : 0", el_n="EL_N", af_st="[for (a = airfoils) [a[0], bw + a[0]*S, chord(a[0]*S), xle(a[0]*S)]]")

# per part kind: material, slicer mode, print orientation, bottom layers, what it is (the Bambu Studio project, web/src/bambu.js, and the PrusaSlicer ones, prusa.js, read the same table)
with open(os.path.join(ROOT, "tools", "data", "print_parts.json"), encoding="utf-8") as f:
    PART_INFO = {k: (d["material"], d["mode"], d["orientation"], d["bottom"], d["what"]) for k, d in json.load(f).items()}

def kind(p):
    if re.fullmatch(r"mid\d*", p): return "mid"
    if re.fullmatch(r"flaperon\d*", p): return "flaperon"
    return p


def table(head, rows, align=None):
    align = align or ["l"]*len(head)
    sep = ["---:" if a == "r" else "---" for a in align]
    esc = lambda x: str(x).replace("|", "\\|")
    return ["| " + " | ".join(head) + " |", "| " + " | ".join(sep) + " |"] + ["| " + " | ".join(esc(c) for c in r) + " |" for r in rows]


def f1(x, d=0):
    return f"{x:.{d}f}"


def turbulators(design, v):
    """the turbulator strips of the design's designed airfoils (generator parameter xt): positions per station"""
    import optimize_wing as ow                       # (design_start: the airfoils with their generator parameters)
    try:
        afs, u = ow.design_start(os.path.relpath(design, D.ROOT) if os.path.isabs(design) else design)
    except Exception:
        return []
    st = v.get("af_st") or []
    if not u or len(u) != len(st) or len(afs["af"]) != len(st):
        return []
    xt = [float(a.get("xt", 1.0)) if isinstance(a, dict) else 1.0 for a in afs["af"]]
    if all(x >= 1 for x in xt):
        return []
    rows = [(f"{q[0]:g}", f"{q[1]:.0f}", f"{q[2]:.0f}", f"{100*x:.0f} %" if x < 1 else "none",
             f"{x*q[2]:.0f}" if x < 1 else "-") for q, x in zip(st, xt)]
    md = ["## 4. Turbulators", "",
          "The design's airfoils are tuned with a turbulator (forced transition on the upper surface against the laminar "
          "separation bubble at low Reynolds numbers; the polars include it). Stick zig-zag turbulator tape (about 0.3 mm "
          "thick, 3 - 4 mm wide, the points facing forward) on the upper surface of both wings, its front edge at:", ""]
    md += table(["station u", "from the centre (mm)", "chord (mm)", "turbulator", "behind the leading edge (mm)"], rows,
                ["r", "r", "r", "r", "r"])
    md += ["", "Between two stations with a strip it runs straight; it ends at the last station that has one" + (". " if v.get("FREE") else ", and 5 mm short of the elevon hinge line. ") +
           "Without the strips the wing still flies, with a little more drag at low speed.", ""]
    return md


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design")
    ap.add_argument("--out", default=None)
    ap.add_argument("--stl", default=None)
    a = ap.parse_args()
    name = os.path.splitext(os.path.basename(a.design))[0]
    out = a.out or os.path.join(D.ROOT, "output", name, "report")
    stl = a.stl or os.path.join(D.ROOT, "output", name, "stl")
    os.makedirs(out, exist_ok=True)
    v, echo = D.evaluate(a.design, VALS)
    title = D.design_title(os.path.join(D.ROOT, a.design) if not os.path.isabs(a.design) else a.design)
    bom = [l.split("|")[1:] for l in echo if l.startswith("BOM|")]
    rep = [l for l in echo if not l.startswith("BOM|")]
    # print height / footprint per part from the report ("root: print height 237.05 ok, footprint 141.7 x 12.2 fits")
    fit = {}
    for l in rep:
        m = re.match(r"(\w+): .*?print height ([\d.]+)[^,]*, footprint ([\d.]+) x ([\d.]+) (\w+)", l)
        if m:
            fit[m.group(1)] = (float(m.group(2)), float(m.group(3)), float(m.group(4)), m.group(5))
    T = lambda k: bool(v.get(k))
    cg_nose = v["CG_TGT"] - v["X_NOSE"]
    md = [f"# {name}: build instructions", ""]
    if title:
        md += [f"*{title}*", ""]
    md += ["Generated from the design file (`tools/build_guide.py`, `make build-guide`): parts, cut lengths and numbers are "
           "this design's. The full analysis is in the [design report](README.md).", ""]
    md += table(["", ""], [
        ("span", f"{f1(v['span'])} mm"), ("wing area", f"{v['AREA']/1e4:.2f} dm²"),
        ("empty / all-up weight", f"{f1(v['M_EMPTY'])} g / {f1(v['AUW'])} g"),
        ("trim ballast", f"{f1(v['battery_mass'])} g, at most {' x '.join(f1(x) for x in v['battery_size'])} mm") if T("FREE") and not T("motor") else
        ("battery", f"{v['battery_cells']}S, {f1(v['battery_mass'])} g, {' x '.join(f1(x) for x in v['battery_size'])} mm"),
        ("balance point (CG)", f"{cg_nose:.0f} mm behind the nose tip (X = {v['CG_TGT']:.1f} mm), {v['target_sm']:g} % static margin"),
        ("speed at the design lift", f"{v['V_CRUISE']:.1f} m/s"),
        ("control", "none: free flying, no remote control") if T("FREE") else ("control throw", f"elevons ±{v['elevon_throw']:g}°"),
    ])
    md += [""]
    pics = [(p, t) for p, t in (("assembly.png", "assembly"), ("exploded.png", "exploded view"),
                                ("exploded_drive.png", "control drive"), ("exploded_flap.png", "wing servo installation"))
            if os.path.exists(os.path.join(out, p)) and not (T("FREE") and p != "assembly.png" and p != "exploded.png")]
    if pics:
        md += [f"![{pics[0][1]}]({pics[0][0]})", ""]

    # ---- 1 parts
    md += ["## 1. What you need", "", "### Printed parts", "",
           "Sided parts are printed twice: the `_left` and the `_right` STL (mirror images)."
           + (f" The STLs are in `output/{name}/stl/` (`make stl`)." if True else ""), ""]
    rows = []
    for p, sided in v["ALL_PARTS"]:
        mat, mode, orient, bottom, what = PART_INFO.get(kind(p), ("PLA", "normal", "as placed by the STL", "-", ""))
        files = [f"{p}_left.stl", f"{p}_right.stl"] if sided else [f"{p}.stl"]
        have = all(os.path.exists(os.path.join(stl, f)) for f in files)
        size = fit.get(p)
        sz = f"{size[0]:.0f} mm high, {size[1]:.0f} x {size[2]:.0f}" if size else ""
        if not sz and have:                              # (from the STL: its bounding box as printed)
            import check_parts as C
            P = C.load_stl(os.path.join(stl, files[0])).reshape(-1, 3)
            e = P.max(axis=0) - P.min(axis=0)
            sz = f"{e[2]:.0f} mm high, {e[0]:.0f} x {e[1]:.0f}"
        rows.append((" + ".join(f"`{f}`" for f in files) + ("" if have else " *(not built yet)*"), "2" if sided else "1",
                     mat, mode, orient, bottom, sz, what))
    md += table(["STL", "qty", "material", "mode", "orientation", "bottom layers", "size", "part"], rows,
                ["l", "r", "l", "l", "l", "r", "l", "l"]) + [""]
    md += ["### Bought parts (cut lengths included)", ""]
    md += table(["item", "qty", "specification", "where / use"], [tuple(r[:4]) for r in bom], ["l", "r", "l", "l"]) + [""]
    drills = sorted(set(re.findall(r"(\d+(?:\.\d+)?) mm drill|drill [^)]*?(\d+(?:\.\d+)?) ?mm", " ".join(" ".join(r) for r in bom))))
    drill_txt = ", ".join(sorted({x or y for x, y in drills}, key=float))
    md += ["### Tools and consumables", "",
           "30-min epoxy and thin CA, a sharp hobby knife and a razor saw, sanding sticks (240 / 400), a flat building "
           "board, masking tape, a soldering iron" + (" (heat-set inserts)" if T("motor") else "")
           + (f", drills {drill_txt} mm" if drill_txt else "") + ", a CG balancer or two fingertips" + ("." if T("FREE") else ", a servo tester or the radio."), ""]

    # ---- 2 slicer
    md += ["## 2. Printing", "",
           "Print the generic print test first (`make printtest`, [docs/print-test.md](../../../docs/print-test.md)): it "
           "chooses temperature, flow and line width for your filament.", ""]
    md += table(["setting", "value"], [
        ("nozzle", "0.4 mm"),
        ("layer height", f"{v['layer_height']:g} mm"),
        ("line width, wing parts (vase)", f"{v['line_width']:g} mm (must match `line_width`)"),
        ("line width, fuselage parts (vase)", f"{v['body_lw']:g} mm (must match `body_lw`)"),
        ("vase / spiral mode", "on for the parts marked *vase*; walls 1, top layers 0, infill 0"),
        ("slits", f"the parts have {v['slit_w']:g} mm slits: slice gap closing radius 0, no 'close holes'"),
        ("brim, skirt", "LW-PLA parts: brim 5 mm and a skirt of 2 lines"),
        ("Bambu Studio", "`make plates` or your Bambu Lab printer in PlankCraft's *Print* step: a project with all parts on print plates and these settings"),
        ("PrusaSlicer 2.9", "`make plates PRINTER=\"MK4S\"` or your Prusa printer in PlankCraft's *Print* step: one project per material with these settings"),
        ("bed", f"{v['bed'][0]:g} x {v['bed'][1]:g} x {v['bed'][2]:g} mm (every part checked to fit; a long one may be turned 45°)"),
    ]) + ["", "Check every part before assembly: no layer gaps, slits open, rod channels clear (push the rod through).", ""]

    # ---- 3 assembly
    st = []
    if T("FS") or True:
        st.append(("Clean up the prints", "Cut the sacrificial hole covers off the fuselage's root faces flush (they print the "
                   "spar " + ("" if T("FREE") else "and drive ") + "bores closed); open any tube end the slicer closed with a drill of the rod diameter; "
                   "drill the printed hole markers where the bill of materials says so."))
    spars = [r for r in bom if "spar" in r[0]]
    st.append(("Cut the spars", "Cut the carbon rods to length: " + "; ".join(f"{r[1]} x {r[0]}: {r[2]}" for r in spars)
               + ". Sand the cut ends round; check each slides through its channel."))
    secs = ["wing"] if T("one_sec") else ["root", "outer"] if T("two_sec") else (["root"] + [f"mid{'' if k == 0 else k + 1}" for k in range(int(v["MIDN"]))] + ["flap", "tip"])
    st.append(("Wing halves", ("Run the servo extension lead through the sections first. " if T("WS") else "")
               + ("Each wing panel is one part (`wing`): nothing to join; check that both spars slide in from the root face." if T("one_sec") else
                  f"Join {' → '.join(f'`{s}`' for s in secs)}: glue each section's inset end into the sleeve of the next with "
                  "30-min epoxy, the spars inside for alignment; cure flat on the board (left and right).")))
    if T("winglet"):
        st.append(("Winglets", f"Slide `winglet_root` onto the spar rods into `{secs[-1]}`'s tip sleeve and glue it; glue "
                   "`winglet`'s neck into `winglet_root`'s sleeve (glue fills the chamfer groove)."))
    many = int(v.get("el_n") or 1) > 2
    el = ((f"Glue the {int(v['el_n'])} elevon parts together (`elevon`, `elevon2` ... `elevon_tip`)" if many else "Glue `elevon_tip` into `elevon`")
          + " on a flat surface" + (f" with the steel joint pin{'s' if many else ''} on the hinge axis" if T("EL_PIN") else "") + ". ") if T("EL_TWO") else ""
    if v.get("fp_n"):
        el += f"Glue the {v['fp_n']} flaperon parts together. "
    if not T("FREE"):
        st.append(("Control surfaces", el + f"Glue the {int(v['HS_N'])} TPU hinges per side into the wing's slots, then into the "
               "control surface (keep glue off the flex zone); check free travel."))
    if T("FS"):
        srf = v["dr_name"] or "elevon"
        st.append(("Fuselage servos", "Lay each servo into the recess of its `servo_cradle` (the lead into the channel) and screw it on by its mounting tabs "
                   "with its own two screws. Slide servo and cradle together into the pod bay in `body_tail`, shaft on the hinge axis, "
                   "until the servo's case top sits in its seat in the end wall (the lip round it keeps the servo from slipping). "
                   + ("Drive the two M2 screws of each cradle's ear (length in the bill of materials) up into the sockets in the cavity's ceiling, from below through the drop slot. " if T("ST_UP")
                      else ("The second servo goes in past the first one. " if T("ST_WAY") else "")
                           + "Then drop the `servo_foot` of that side in through the hatch: hold its dovetail key against the end of the cradle, above the narrow part of the "
                           "keyway, and push it down to the floor. Press foot and servo outboard and drive the foot's two M2 screws (length in the bill of materials) straight down into the sockets in the "
                           "cavity floor, below the hatch opening. Do this before the joiner goes in. ")
                   + f"Centre the servos, cut each stock horn to the {srf} root's profile (sizes in the bill of materials), "
                   f"screw it on the spline; the horn is glued into the slot in the {srf}'s inboard end when the wings go on."))
    if T("WS"):
        st.append(("Wing servos", "Glue `servo_box` into the bay, fit the servo, screw on `servo_cover`; glue `servo_horn` "
                   "onto the horn pad and connect the pushrod (lengths in the bill of materials) with servo and elevon centred."))
    st.append(("Spar joiner", "Inside `body_tail` through the hatch slot: "
               + ("push each `joiner_collar` along its rod's hole into the side wall from inside, its socket's open side up, and glue it in (a rod "
                  "through it lines it up); " if any(p == "joiner_collar" for p, _ in v["ALL_PARTS"]) else "")
               + ("glue `joiner_base` onto the cavity floor (ridge in the floor's V-groove); " if T("JB_FLOOR") else
                  "`joiner_base` hangs under the halves (hold it in place while the glue cures); ") + "lower each `joiner` half on edge through the slot, turn it flat and slide it outboard onto "
               "the base until its sleeve sits against the side wall in the locating grooves" + (" and in the collars' sockets" if any(p == "joiner_collar" for p, _ in v["ALL_PARTS"]) else "") + "; "
               + ("coat the undersides of the sleeves' outer feet and the cavity floor under them well with epoxy (this joint "
                  "carries the wing's load into the fuselage); " if T("JP_ON") else "") + "glue the feet and the centre "
               "butt, drive the joiner screws, then push the spars in from the root faces to align the sleeves before the "
               "epoxy cures."))
    fus = [] if T("FREE") and not T("motor") else ["Fit the electronics (positions in the bill of materials)."]
    if any(v.get("ar_on") or []):
        fus.append(f"Glue the {v['align_rod'][0]:g} mm alignment rods (pins) into one part of each fuselage joint; they slide into the other part's channels.")
    if T("BM_ON"):
        fus.append("Fit `body_nose` over `body_mid`'s ledge and `body_mid` over `body_tail`'s ledge, screw both joints and glue them (the long nose bends them); glue `body_end` into `body_tail`'s base.")
    else:
        fus.append("Fit `body_nose` over `body_tail`'s ledge and screw the joint; glue `body_end` into `body_tail`'s base.")
    if T("fin"):
        fus.append("Dry-fit the `fin` in the pocket in the fuselage's top (it runs along the centre line behind the hatch): it must go down until its flat bottom sits on the pocket's floor; the pocket's walls hold it upright and in line. Then coat both sides of the root thinly with epoxy, push it in to the floor and wipe off what comes out.")
    if T("v_tail"):
        fus.append(f"V-tail: dry-fit the `vtail_mount` in the pocket in the fuselage's top (its tab runs along the centre line, the sockets open to both sides): it must go down until its flat bottom sits on the pocket's floor. Dry-fit the two `vtail` panels in the sockets (both are the same part: the thick edge forward), down to the sockets' floor; they stand {v['vt_dihedral']:g}° over the horizontal. Glue the panels into the mount first, then the mount into the fuselage, each thinly with epoxy; while it sets, check from behind that both tips are at the same height over the wing. The mount sets the panels' angle to the airflow, which trims the aircraft: sit it on the floor of the pocket, never on a lump of glue.")
    if T("motor"):
        fus.append("Press the heat-set inserts into `motor_mount`, run the motor wires through it, glue it into the cone's end; "
                   "fit the motor and the folding prop.")
    st.append(("Fuselage", " ".join(fus)))
    st.append(("Hatch", "Glue the magnets into `hatch_nose` and its seat (mind the polarity); screw `hatch_tail` into the seat's "
               "sockets with the countersunk screws (drill its printed markers first). The two hatch parts are not glued together."))
    if T("drop_bay"):
        st.append(("Drop bay", "Glue the door magnets (polarity!). " + (
                   "Screw the servo to the two ledges of `release_mount` from below by its tabs, shaft up. Bend the end of the release wire up by "
                   "90°, hook it from below into the horn's hole (radius in the report; drill it to 1.6 mm) and push the wire through the right-hand lugs; screw the horn on so "
                   "that it swings equally far to both sides of its middle. Hang one ring of the strap between the left lugs on the M2 x 16 "
                   "screw. Screw the mount under `joiner_base` with four M2 x 5 screws, through the open bay. Fit `drop_door` (pivot plate "
                   "forward, magnets aft), hold `drop_latch` beside the bottle's place so that the wire runs freely into its hole with the door shut, mark its "
                   "foot on the door's plug and glue it there. Put the three servo positions (LOCKED, LOADING, RELEASED: arm angles in the report) "
                   "on a three-position switch, with LOCKED as the failsafe. To load: RELEASED, strap round the bottle, its ring between the right-hand lugs; "
                   "LOADING, pull the strap tight so that the bottle sits firmly against both saddles; shut the door; LOCKED. "
                   "Test it on the ground at least ten times with a full bottle over something soft, also with the fuselage shaken, before you fly it. "
                   if T("RL_ON") else "Mount your own release under the joiner plate, fit `drop_door` "
                   "(pivot plate forward, magnets aft) and test the release on the ground. ") + "Drop only where nobody can be hit and where it is allowed."))
    if T("cam_mount"):
        st.append(("FPV camera", "Screw the camera between the two `cam_mount` halves, glue them onto `hatch_nose` at the "
                   "report's X, drill a hole for the lead just behind and fit a connector so the hatch stays removable."))
    st.append(("Wings to fuselage", "Slide the wing halves onto the spars in the joiner and glue the root faces against the "
               "fuselage's side faces" + (" (glue the cut servo horns into the control surfaces at the same time, servos and "
               "surfaces centred)" if T("FS") else "") + "; check the wing is straight and untwisted before the epoxy cures."))
    lump = "trim ballast" if T("FREE") and not T("motor") else "battery"
    bal = (f"Put the {lump} into its bay, centred at X = {v['X_BATT_BUILT']:.0f} mm ({v['X_BATT_BUILT'] - v['X_NOSE']:.0f} mm "
           f"behind the nose tip). Balance the model at {cg_nose:.0f} mm behind the nose tip"
           + (f" - the two short lines marked CG on the underside, beside the wing roots, show it" if v.get("cg_mark", 0) > 0 else "") + ". ")
    if v.get("tail_ballast") and v["tail_ballast"][0] > 0:
        bal += f"Add {v['tail_ballast'][0]:g} g ballast at X = {v['tail_ballast'][1]:g} mm. "
    bal += f"As built the estimate gives {v['SM_BUILT']:.0f} % static margin" + (f". Nothing trims this wing in the air: the balance point must be right to the millimetre, and both wing tips twisted alike ({v['washout']:g}° nose-down against the root)." if T("FREE") else f" and {v['DE_BUILT']:+.1f}° elevon trim (+ = trailing edge down).")
    st.append(("Balance", bal))
    if not T("FREE"):
        st.append(("Radio and controls", f"Elevons mixed for pitch and roll, at most ±{v['elevon_throw']:g}°; start with about "
               "±10° pitch and ±15° roll and 30 % expo." + (" The flaperons: ailerons with the elevons, down together "
               "as flaps for landing." if T("flaperon") else "") + " Flight-controller parameters: [fc.md](fc.md) (if built)."))
    for i, n in enumerate(v.get("build_notes") or []):
        st.append((f"Note {i + 1}", str(n)))
    if T("FREE"):
        step, arm = 0.5*v["AUW"]/v["battery_mass"], v["CG_TGT"] - v["X_BATT_BUILT"]
        grams = "" if T("motor") else f"; where the bay ends, take out or add {0.5*v['AUW']/arm:.1f} g instead"
        st.append(("Trim it by test glides", f"In calm air over long grass, launch it from the shoulder: wings level, nose slightly down, with a steady push at about its flying speed ({v['V_CRUISE']:.0f} m/s, "
                   f"a fast run and a throw), not harder. If it dives, move the {lump} {step:.0f} mm back; if it rises, slows down and drops its nose, {step:.0f} mm forward (that moves the balance point by half a millimetre){grams}; repeat until it glides evenly. "
                   f"If it turns, look for a twisted wing or a crooked {'V-tail' if T('v_tail') else 'fin'} first; then add a gram of clay to the wing tip on the outside of the turn. A wide circle is good: it keeps the model near. Mark the place of the {lump} and fix it there."
                   + (" Then fly with the motor: a short run (3 - 5 s) at low power first; set the timer so that the motor stops well before the height you allow." if T("motor") else "")))
        st.append(("Before the first flight", f"Nobody can steer it once it flies: choose a large open field away from roads, people, animals and airports, calm air, and follow the local rules for free-flight models. "
                   f"The CG is at the mark, the {lump} cannot slide, the hatch is closed, a label carries your name and telephone number. In thermals a free-flying model can climb out of sight: fly it early or late in the day."))
    else:
        st.append(("Before the first flight", "Controls move the right way (stick back: both elevons up; stick right: right elevon "
               "up), nothing binds over the full throw, the CG is at the mark, the battery cannot slide, the hatch is "
               "closed. Hand launch level, holding the fuselage just ahead of the CG, into the wind."))
    md += ["## 3. Assembly", ""]
    for i, (h, t) in enumerate(st):
        md += [f"{i + 1}. **{h}.** {t}"]
    md += [""]
    for p, t in pics[1:]:
        md += [f"![{t}]({p})", ""]
    md += turbulators(a.design, v)
    path = os.path.join(out, "build.md")
    open(path, "w").write("\n".join(md) + "\n")
    print(f"build instructions -> {os.path.relpath(path, D.ROOT)} ({len(st)} steps, {len(rows)} printed parts, {len(bom)} bought items)")


if __name__ == "__main__":
    main()
