#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Spar sizing with an aeroelastic constraint: the lightest carbon rod layout (main and rear rod: catalogue rods and
tubes, end stations) that carries the loads and keeps flutter, divergence and roll reversal above margin x V_D.

For every candidate (rods that fit the airfoil where they end, tools/fem_wing.fit_ok):
  * strength and stiffness as the FEM's spar layout study (tools/fem_wing.layout_check): rods at the ultimate
    loads (shell buckled, model B), the shell alone outboard of the rods (model A), tip deflection at the limit
    load, a tip-first landing carried elastically
  * symmetric flutter incl. body freedom (p-k, tools/aeroelastic.py: the FEM wing with these rods reduced to its
    stiffness, the rods' mass on their axes, the aircraft's mass changed by the rods' mass)
  * for the candidates that pass these: antisymmetric flutter, divergence, roll reversal and the roll
    effectiveness of the elevons (and of the flaperons, if any) at V_D
Search: (1) main rod x end with the design's rear rod: strength of all, flutter of the strong ones; (2) the rear rod x end for
the best main layouts likewise; (3) the full checks and the engine's report (spar tubes, joiner, fuselage channels, servo bay)
on the ones that pass so far, lightest first, until one passes everything. Rod ends stay where the library allows them.
--apply writes the winner into the design. The layouts run in parallel (--jobs).

Writes output/<design>/report/spars.md (+ spars.png, spars.json).

usage: .venv/bin/python tools/spar_opt.py designs/wing2500_winglet_motor_flaperon.scad [--vd 25 --margin 1.2 --eff-min 0.3] [--apply]
"""
import argparse, concurrent.futures as cf, copy, json, math, multiprocessing as mp, os, re, sys
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")                            # one thread per worker process: small matrices
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fem_wing as F                                          # noqa: E402
import vlm_wing as VW                                         # noqa: E402
import aeroelastic as AE                                      # noqa: E402

ROOT = F.ROOT
RHO_C = F.MAT["cfrp"]["rho"]
PAL = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]


def gpm(rd):
    return RHO_C*F.rod_sec(*rd)["A"]*1000                     # g/m


def variant(D0, md, me, rd, re_):
    """a copy of the design data with these rods (mass, ends; the AUW changes by the rods' mass)"""
    D = copy.copy(D0); D.sc = dict(D0.sc); sc0 = D0.sc
    dm = 2*((gpm(md)*me - sc0["main_gpm"]*sc0["main_end"]) + (gpm(rd)*re_ - sc0["rear_gpm"]*sc0["rear_end"]))/1000
    D.sc.update(main_d=md[0], main_gpm=gpm(md), main_end=me, rear_d=rd[0], rear_gpm=gpm(rd), rear_end=re_, AUW=sc0["AUW"] + dm)
    return D, dm


class Study:
    def __init__(self, a):
        self.a = a
        # the VLM's trimmed stall from the design's report (vlm.txt), whatever --out is; the inertias from the VLM model below
        rep = os.path.join(ROOT, "output", os.path.splitext(os.path.basename(a.design))[0], "report")
        self.D0 = F.Design(a.design, argparse.Namespace(**dict(vars(a), out=rep))); sc = self.D0.sc
        self.env = F.envelope(self.D0, a)
        self.m = VW.Model(a.design, 12, 40, loaded=False)
        AE.set_inertia(self.D0, self.m)
        self.AEx = AE.export_ae(a.design)
        self.surfs = [AE.Surface(self.D0, self.AEx, "el", a)] + ([AE.Surface(self.D0, self.AEx, "fp", a)] if sc.get("flaperon") else [])
        self.hs = {S.surf: sorted(S.hs) for S in self.surfs}
        self.vreq = a.margin*a.vd
        self.Vs = np.arange(2.0, max(1.7*a.vd, self.vreq + 6) + 0.01, 1.0)
        self.cases = F.cases_for(self.D0, a, self.env)
        self.cache = {}; self.loose = {}

    def layout(self, md, me, rd, re_, full=False):
        """one rod layout: symmetric flutter; full: also strength, antisymmetric flutter, divergence, reversal"""
        r = dict(md=md, me=me, rd=rd, re=re_, sym=self.flutter(md, me, rd, re_), mass=2*(gpm(md)*me + gpm(rd)*re_)/1000)
        if full:
            r.update(str=self.strength(md, me, rd, re_), anti=self.flutter(md, me, rd, re_, "anti"), static=self.static(md, me, rd, re_))
        return r

    def key(self, md, me, rd, re_):
        return (md, round(me, 1), rd, round(re_, 1))

    def flutter(self, md, me, rd, re_, mode="sym"):
        k = self.key(md, me, rd, re_) + (mode,)
        if k in self.cache:
            return self.cache[k]
        D, dm = variant(self.D0, md, me, rd, re_)
        mdl = AE.Aeroelastic(D, self.m, self.surfs, self.hs, self.a, mode=mode, rods=(md, rd))
        f0, names, res = AE.pk(mdl, self.Vs)
        fc = AE.first_crossing(self.Vs, res, names, self.a.zeta_s)
        fb = next((f for f, n in zip(f0, names) if "bending" in n and f > 0.3), float("nan"))
        r = dict(v=fc[0] if fc else float("inf"), hz=fc[1] if fc else None, mode=fc[2] if fc else None, f_bend=fb, dm=dm)
        self.cache[k] = r
        return r

    def static(self, md, me, rd, re_):
        D, _ = variant(self.D0, md, me, rd, re_)
        cl = AE.Aeroelastic(D, self.m, self.surfs, self.hs, self.a, mode="clamp", rods=(md, rd))
        vdiv = AE.divergence(cl)
        Vs = np.linspace(5, 3*self.a.vd, 40)
        out = dict(v_div=vdiv)
        for k, sd in enumerate(cl.sdofs):
            eff = AE.effectiveness(cl, Vs, k)
            rev = None
            for i in range(1, len(eff)):
                if eff[i - 1, 1] > 0 and eff[i, 1] <= 0:
                    rev = eff[i - 1, 0] + eff[i - 1, 1]/(eff[i - 1, 1] - eff[i, 1])*(eff[i, 0] - eff[i - 1, 0]); break
            out[sd["S"].surf] = dict(v_rev=rev or float("inf"), eff_vd=float(np.interp(self.a.vd, eff[:, 0], eff[:, 1])))
        return out

    def strength(self, md, me, rd, re_):
        D, _ = variant(self.D0, md, me, rd, re_)
        return F.layout_check(D, self.a, self.cases, md, rd, me, re_)


# ---------------------------------------------------------------- the layouts in parallel (one process each; the study is sent once)
_ST = None


def _init(st):
    global _ST
    _ST = st


def _job(j):
    kind, args = j
    if kind == "report":                                      # (design, layout, the design's own failing lines)
        return new_failures(*args)
    return _ST.layout(*args[:4], full=args[4]) if kind == "layout" else (args, _ST.strength(*args)["ok"])


class Runner:
    def __init__(self, st, jobs):
        self.st, self.ex = st, None
        if jobs > 1:
            self.ex = cf.ProcessPoolExecutor(jobs, mp_context=mp.get_context("spawn"), initializer=_init, initargs=(st,))

    def map(self, jobs):
        """results in the order of the jobs, as they come"""
        _init(self.st)
        return self.ex.map(_job, jobs) if self.ex else map(_job, jobs)

    def close(self):
        if self.ex:
            self.ex.shutdown(cancel_futures=True)


def engine_check(design, md, me, rd, re_):
    """the engine's report with these rods: failing lines"""
    ov = {"main_spar_d": md[0], "main_spar_gpm": round(gpm(md), 1), "main_spar_end": round(me), "rear_spar_d": rd[0],
          "rear_spar_gpm": round(gpm(rd), 1), "rear_spar_end": round(re_)}
    scad = os.path.join(AE.TMP, re.sub(r"\W", "_", design) + f"_spars{os.getpid()}.scad"); echo = scad[:-5] + ".echo"
    open(scad, "w").write(f"include <{os.path.join(ROOT, design)}>\npart = \"none\";\n"
                          + "".join(f"{k} = {v:g};\n" for k, v in ov.items()))
    txt = AE.engine(scad, echo)
    for f in (scad, echo):
        if os.path.exists(f):
            os.remove(f)
    if "hinges:" not in txt:                                  # (no design report)
        return [l for l in txt.splitlines() if l.startswith("FAIL")] or ["engine export failed"], ov
    bad = [l for l in txt.splitlines() if re.search(r"TOO [A-Z]+|DOES NOT FIT|TOUCHES|OVERLAPS|UNSTABLE|\bFAIL|HIT BY", l)]
    return bad, ov


def new_failures(design, l, cur_bad):
    """failing report lines of the layout l that the design does not have with its present rods (told apart by their subject: the
    text before the first number or colon)"""
    head = lambda l: re.split(r"[:(\d]", l.replace("ECHO:", "").strip(' "'))[0].strip()
    bad, ov = engine_check(design, *l)
    had = {head(l) for l in cur_bad}
    return [l for l in bad if head(l) not in had], ov


def end_limits(sc):
    """where the main and the rear rod may end (mm from the root face): the assertions of lib/layout.scad, 5 mm inside"""
    S, wl = sc["S"], sc["winglet"]
    lo = max(sc["s2"] + 15, 0.25*sc["S_END"]) if sc["two_sec"] else 0.25*sc["S_END"]
    main = sc["S_END"] - 6 if wl else S - sc["tip_cap"] - 5
    rear = sc["S_END"] - 6 if wl else (sc["s3"] if sc["s3"] > sc["s2"] else S) - 5
    return (lo, main), (lo, rear)


def apply(design, ov, note):
    p = os.path.join(ROOT, design); src = open(p).read()
    for k, v in ov.items():
        line = f"{k} = {v:g};"
        # (with a new value the old comment, and its next lines, no longer hold)
        rx = re.compile(rf"^{k}\s*=\s*([^;]*);((?:[ \t]*//[^\n]*(?:\n[ \t]+//[^\n]*)*)?)", re.M)
        m = rx.search(src)
        if m:
            src = src[:m.start()] + line + (m.group(2) if m.group(1).strip() == f"{v:g}" else "") + src[m.end():]
        else:
            src = src.rstrip("\n") + f"\n{line}\n"
    src = re.sub(r"^(main_spar_d\s*=[^;]*;)[^\n]*$", lambda m_: m_.group(1) + f"   // {note}", src, count=1, flags=re.M)
    open(p, "w").write(src)


def lbl(rd):
    return f"{rd[0]:g}x{rd[1]:g} tube" if rd[1] else f"{rd[0]:g} rod"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design"); ap.add_argument("--out", default=None)
    ap.add_argument("--nlim", type=float, default=5.0); ap.add_argument("--nneg", type=float, default=2.5)
    ap.add_argument("--sf", type=float, default=1.5); ap.add_argument("--vd", type=float, default=25.0)
    ap.add_argument("--clmin", type=float, default=-0.35)
    ap.add_argument("--defl", type=float, default=8.0); ap.add_argument("--vtip", type=float, default=3.0)
    ap.add_argument("--servo-torque", type=float, default=0.2); ap.add_argument("--servo-deg", type=float, default=3.0)
    ap.add_argument("--zeta-s", type=float, default=0.01); ap.add_argument("--margin", type=float, default=1.2)
    ap.add_argument("--eff-min", type=float, default=0.3, help="lowest roll effectiveness at V_D (flexible / rigid)")
    ap.add_argument("--top", type=int, default=4, help="main layouts carried into the rear-rod search")
    ap.add_argument("--jobs", type=int, default=min(10, max(1, (os.cpu_count() or 2) - 2)), help="parallel processes")
    ap.add_argument("--apply", action="store_true"); ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    import design_io; design_io.need_controls(a.design)  # noqa: E702
    name = os.path.splitext(os.path.basename(a.design))[0]
    a.out = a.out or os.path.join(ROOT, "output", name, "report"); os.makedirs(a.out, exist_ok=True)
    st = Study(a); D0 = st.D0; sc = D0.sc; S_END = sc["S_END"]
    rods0 = AE.rods_of(D0)
    cur = (tuple(rods0[0]), round(sc["main_end"], 1), tuple(rods0[1]), round(sc["rear_end"], 1))
    cur = (tuple(round(x, 1) for x in cur[0]), cur[1], tuple(round(x, 1) for x in cur[2]), cur[3])
    lims = dict(zip(("main", "rear"), end_limits(sc)))

    def ends(key, fr, own):
        lo, hi = lims[key]
        return sorted(set(min(hi, max(lo, round(x))) for x in [S_END*f for f in fr] + [own]))

    def score(r):                                             # how much is missing at most: 1 = just passes
        return min(r["sym"]["v"], r["anti"]["v"], r["static"]["v_div"], 10*st.vreq)/st.vreq
    run = None                                                # (the processes start once the limits are known)
    rows = lambda ls, full=False: run.map([("layout", (*l, full)) for l in ls])
    lay = lambda r: (r["md"], r["me"], r["rd"], r["re"])

    def passes(r):
        if "str" not in r:
            return None
        s = r["static"]; el = s["el"]
        roll = max(el["eff_vd"], s.get("fp", {}).get("eff_vd", -9))
        rev = max(el["v_rev"], s.get("fp", {}).get("v_rev", 0))
        fails = []
        if not r["str"]["ok"]: fails.append("strength / stiffness")
        if r["sym"]["v"] < st.vreq: fails.append(f"flutter (sym) {r['sym']['v']:.0f} m/s")
        if r["anti"]["v"] < st.vreq: fails.append(f"flutter (anti) {r['anti']['v']:.0f} m/s")
        if s["v_div"] < st.vreq: fails.append(f"divergence {s['v_div']:.0f} m/s")
        if rev < st.vreq: fails.append(f"roll reversal {rev:.0f} m/s")
        if roll < a.eff_min: fails.append(f"roll effectiveness {roll:.2f} at V_D")
        r["fails"] = fails
        return not fails

    print(f"{name}: V_D {a.vd:g} m/s, required {st.vreq:.0f} m/s; current rods: main {lbl(cur[0])} to s {cur[1]:.0f}, rear {lbl(cur[2])} to s {cur[3]:.0f}", flush=True)
    base = st.layout(*cur, full=True); passes(base)
    own_s = base["str"]                                       # a hard landing on a tip and the deflection: no worse than the design's own
    for k, lim, better in (("vtip", "vtip", max), ("defl", "defl", min)):
        v = getattr(a, lim)
        if better(own_s[k], v) != own_s[k]:
            setattr(a, lim, own_s[k]*(0.99 if better is max else 1.01)); st.loose[k] = v
    if st.loose:
        base["str"] = st.strength(*cur); base["fails"] = []; passes(base)
        print("  the design's rods miss: " + ", ".join(f"{dict(vtip='tip-first landing', defl='tip deflection')[k]} {own_s[k]:.1f} (wanted {v:g})" for k, v in st.loose.items())
              + ": no worse than that is asked for", flush=True)
    print(f"  current: sym flutter {base['sym']['v']:.1f} m/s, anti {base['anti']['v']:.1f}, divergence {base['static']['v_div']:.0f}, "
          f"fails: {', '.join(base['fails']) or 'none'}", flush=True)
    def search(ls):
        """strength of all layouts, the design report of the strong ones, symmetric flutter of those that fit"""
        ls = list(dict.fromkeys(ls))
        strong = [l for l, ok in run.map([("strength", l) for l in ls]) if ok]
        new = [l for l in strong if l != cur]
        rep = dict(zip(new, run.map([("report", (a.design, l, cur_bad)) for l in new])))
        for l, (b, o) in rep.items():
            ovs[l] = o
            for x in b[:1]:
                k = re.sub(r'^ECHO: "|"$', "", x)[:60]; misfit[k] = misfit.get(k, 0) + 1
        strong = [l for l in strong if l == cur or not rep[l][0]]
        rs = list(rows(strong))
        for r in rs:
            print(f"  main {lbl(r['md'])} to s {r['me']:.0f}, rear {lbl(r['rd'])} to s {r['re']:.0f}: rods {r['mass']:.0f} g, bending {r['sym']['f_bend']:.1f} Hz, "
                  f"sym flutter {r['sym']['v']:.1f} m/s", flush=True)
        return rs, len(ls)
    cur_bad = engine_check(a.design, *cur)[0]
    ovs, misfit = {cur: {}}, {}
    run = Runner(st, a.jobs)
    # (1) main rod x end, the design's rear rod
    mains = [r for r in F.RODS_MAIN if r[1] >= 3] if not a.quick else [r for r in F.RODS_MAIN if r[1] in (4, 6, 8, 10, 12, 16)]
    A1, n1 = search([((do, di), me, cur[2], cur[3]) for _, do, di in mains
                     for me in ends("main", (0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0), sc["main_end"]) if F.fit_ok(D0, "main", do, me)])
    ok1 = sorted([r for r in A1 if r["sym"]["v"] >= st.vreq], key=lambda r: r["mass"])
    stiff = sorted(A1, key=lambda r: (-min(r["sym"]["v"], 1e3), r["mass"]))
    top = ok1[:a.top] + [r for r in stiff if r not in ok1[:a.top]][:max(1, a.top - len(ok1[:a.top]))]
    # (2) rear rod x end for the best main layouts
    rears = [r for r in F.RODS_REAR if r[1] >= 1.5]
    A2, n2 = search([(t["md"], t["me"], (do, di), re_) for t in top for _, do, di in rears for re_ in ends("rear", (0.35, 0.5, 0.75, 1.0), sc["rear_end"])
                     if F.fit_ok(D0, "rear", do, re_) and not ((do, di) == t["rd"] and re_ == t["re"])])
    allr = A1 + A2; st.n_searched = n1 + n2
    print(f"  {n1 + n2} layouts, {len(allr)} strong enough and buildable" + (f" (the report rejects {sum(misfit.values())} strong ones: "
          + "; ".join(f"{n} x {k}" for k, n in sorted(misfit.items(), key=lambda t: -t[1])[:4]) + ")" if misfit else ""), flush=True)
    # (3) the full checks and the engine's report, lightest first
    own = lambda r: lay(r) == cur
    if not base["fails"] and not any(own(r) for r in allr):
        allr.append(base)
    best, near, bad, ov, checked = None, None, [], {}, []
    cand = sorted([r for r in allr if r["sym"]["v"] >= st.vreq], key=lambda r: r["mass"])

    def full_check(rs, stop):
        """full checks in batches; the first that passes everything (stop) -> it, its overrides"""
        n = max(1, a.jobs)
        for k in range(0, len(rs), n):
            for f in list(rows(map(lay, rs[k:k + n]), True)):
                ok = passes(f); checked.append(f); f["ov"] = ovs.get(lay(f), {})
                print(f"  check {lbl(f['md'])} to {f['me']:.0f} + {lbl(f['rd'])} to {f['re']:.0f} ({f['mass']:.0f} g): "
                      f"{'PASS' if ok else 'fails ' + ', '.join(f['fails'])}", flush=True)
                if ok and stop:
                    return f
        return None
    best = full_check(cand[:60], True)
    if best and not base["fails"] and base["mass"] - best["mass"] < 0.05*base["mass"]:
        best = dict(base, ov={})                              # the design's own rods pass and are as light within 5 %
    if not best:                                              # the best compromise among the layouts that are strong enough
        full_check([r for r in sorted(allr, key=lambda r: (-min(r["sym"]["v"], 1e3), r["mass"])) if r["sym"]["v"] > base["sym"]["v"]][:8], False)
        fit = [f for f in checked if not any(x.startswith("strength") for x in f["fails"])]
        near = max(fit, key=lambda f: (score(f), -f["mass"])) if fit else None
        if near and score(near) < score(base) + 0.05:
            near = None                                       # nothing better than what the design has
    run.close()
    win = best or near
    ov = win.get("ov", {}) if win else {}
    print(f"  {'recommended' if best else 'best compromise' if near else 'no better layout'}"
          + (f": main {lbl(win['md'])} to s {win['me']:.0f}, rear {lbl(win['rd'])} to s {win['re']:.0f}, {win['mass']:.0f} g" + (" (the design's own)" if own(win) else "") if win else ""), flush=True)
    applied = False
    if a.apply and best and ov:
        apply(a.design, ov, f"tools/spar_opt.py: flutter {best['sym']['v']:.0f} / {best['anti']['v']:.0f} m/s (required {st.vreq:.0f})")
        applied = True
        print(f"  applied to {a.design}: " + ", ".join(f"{k} = {v:g}" for k, v in ov.items()), flush=True)
    write(a, st, base, allr, checked, best, near, bad, ov, applied)


def write(a, st, base, allr, checked, best, near, bad, ov, applied):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    D0 = st.D0; sc = D0.sc; name = D0.name; out = a.out; vreq = st.vreq
    fig, ax = plt.subplots(figsize=(8.5, 5))
    groups = {}
    for r in allr:
        groups.setdefault(lbl(r["md"]), []).append(r)
    for i, (g, rs) in enumerate(sorted(groups.items(), key=lambda t: t[1][0]["md"][0])[:8]):
        ax.scatter([r["mass"] for r in rs], [min(r["sym"]["v"], st.Vs[-1]) for r in rs], s=18, color=PAL[i], label=f"main {g}")
    ax.scatter([base["mass"]], [min(base["sym"]["v"], st.Vs[-1])], s=120, facecolors="none", edgecolors="#1d2733", linewidths=2, label="current")
    if best or near:
        w = best or near
        ax.scatter([w["mass"]], [min(w["sym"]["v"], st.Vs[-1])], marker="*", s=220, color="#1d2733", label="recommended" if best else "best compromise")
    ax.axhline(vreq, color="#66727f", lw=1, ls="--"); ax.text(ax.get_xlim()[0], vreq, f"  required {vreq:.0f} m/s", va="bottom", fontsize=8, color="#66727f")
    ax.set(xlabel="rods, both wings (g)", ylabel="symmetric flutter speed (m/s)",
           title=f"{name}: spar layouts (flutter capped at the sweep's {st.Vs[-1]:.0f} m/s)")
    ax.grid(alpha=.25); ax.legend(fontsize=8, ncol=2); fig.tight_layout(); fig.savefig(os.path.join(out, "spars.png"), dpi=120); plt.close(fig)

    def desc(r):
        return f"main {lbl(r['md'])} to s {r['me']:.0f}, rear {lbl(r['rd'])} to s {r['re']:.0f}"

    def line(r, tag=""):
        s = r.get("static", {}); el = s.get("el", {}); fp = s.get("fp")
        stt = r.get("str")
        return (f"| {tag}{desc(r)} | {r['mass']:.0f} | {r['sym']['f_bend']:.1f} | {r['sym']['v']:.0f} | "
                + (f"{r['anti']['v']:.0f} | {s['v_div']:.0f} | {el['v_rev']:.0f} / {el['eff_vd']:.2f}" if "anti" in r else "– | – | –")
                + (f" | {fp['v_rev']:.0f} / {fp['eff_vd']:.2f}" if fp else " | –")
                + (f" | {stt['rod_ratio']:.2f} / {stt['shell_ratio']:.2f} / {stt['defl']:.1f} % / {stt['vtip']:.1f}" if stt else " | –")
                + f" | {', '.join(r.get('fails', [])) or ('✓' if stt else '')} |").replace("inf", "∞")
    L = [f"# {name}: spar sizing for flutter", "",
         f"Generated by `tools/spar_opt.py`. Back to the [design report](README.md) · [aeroelastics](aeroelastic.md) · [FEM](fem.md).", "",
         f"The lightest carbon rod layout that carries the loads (as the [FEM's layout study](fem.md)) **and** keeps flutter, divergence and roll "
         f"reversal above {a.margin:g} × V_D = {vreq:.0f} m/s, with a roll effectiveness of at least {a.eff_min:g} at V_D (elevons or flaperons). "
         f"{getattr(st, 'n_searched', len(allr))} layouts searched (main rod × end with the current rear rod, then the rear rod × end for the best ones), "
         f"{len(allr)} of them strong enough and without a new failure in the design report."
         + ("" if not st.loose else " The design's own rods miss the wanted " + " and ".join(f"{dict(vtip='tip-first landing speed (m/s)', defl='tip deflection (%)')[k]} {v:g}"
            for k, v in st.loose.items()) + f" (they have {base['str']['vtip']:.1f} m/s, {base['str']['defl']:.1f} %): the layouts here are no worse."), "",
         "## Result", ""]
    same = lambda r: r and (r["md"], r["me"], r["rd"], r["re"]) == (base["md"], base["me"], base["rd"], base["re"])
    if same(best):
        L += [f"**Keep the design's rods** ({desc(best)}, {best['mass']:.0f} g): they pass everything and nothing in the catalogue is more than 5 % lighter.", ""]
    elif best:
        L += [f"**{desc(best)}**: {best['mass']:.0f} g of rods ({best['mass'] - base['mass']:+.0f} g against now), symmetric flutter "
              f"{best['sym']['v']:.0f} m/s, antisymmetric {best['anti']['v']:.0f} m/s.".replace("inf m/s", "above the sweep") + (" Applied to the design." if applied else
              " `make spars SPAR_ARGS=--apply` writes it into the design."), ""]
        if base["fails"]:
            L += [f"The design's rods now fail: {', '.join(base['fails'])}.", ""]
    elif near:
        L += [f"**No layout of the catalogue passes everything.** The best compromise that is strong enough: {desc(near)} ({near['mass']:.0f} g): "
              f"{', '.join(near['fails']) or 'passes'}. With it the wing is safe to "
              f"**V_D = {min(near['sym']['v'], near['anti']['v'], near['static']['v_div'])/a.margin:.0f} m/s** (flutter / {a.margin:g}).", ""]
    else:
        L += [f"**No layout of the catalogue does better than the design's rods, and these fail: {', '.join(base['fails'])}.** Rods alone do not fix this wing: fly it "
              f"below {min(base['sym']['v'], base['anti']['v'], base['static']['v_div'])/a.margin:.0f} m/s (flutter / {a.margin:g}), or see the method notes.", ""]
    if ov:
        L += ["```", *[f"{k:14}= {v:g};" for k, v in ov.items()], "```", "",
              "Engine check (spar tubes, joiner, fuselage channels, servo bay): no new failure in the design report.", ""]
    w = best or near or base; bore = lambda d: d + sc["spar_clear"]
    L += ["| rod | size | ends at s (mm) | printed bore (mm) | tube around it (mm) | section depth where it ends (mm) |", "|---|---|---:|---:|---:|---:|"]
    for nm, key, rd, end in (("main", "main", w["md"], w["me"]), ("rear", "rear", w["rd"], w["re"])):
        k = int(np.argmin(abs(D0.s - end)))
        L.append(f"| {nm} | {lbl(rd)}, {gpm(rd):.0f} g/m | {end:.0f} | {bore(rd[0]):.2f} | {bore(rd[0]) + 2*sc['lw'] + 2*sc['slit_w']:.1f} | {F.thickness_at(D0.st[k]['ring'], D0.st[k][key][0]):.1f} |")
    L += [""]
    L += ["![spars](spars.png)", "",
          "| layout | rods (g) | 1st bending (Hz) | flutter sym (m/s) | flutter anti | divergence | elevon reversal / effectiveness at V_D | "
          "flaperon reversal / eff. | rods / shell / tip defl. / tip strike | fails |",
          "|---|---:|---:|---:|---:|---:|---|---|---|---|", line(base, "current: ")]
    for r in checked[:12]:
        L.append(line(r))
    top = sorted(allr, key=lambda r: -r["sym"]["v"])[:8]
    L += ["", "Highest symmetric flutter speeds of the search:", "", "| layout | rods (g) | 1st bending (Hz) | flutter sym (m/s) |", "|---|---:|---:|---:|"]
    for r in top:
        L.append(f"| {desc(r)} | {r['mass']:.0f} | {r['sym']['f_bend']:.1f} | {r['sym']['v']:.0f} |".replace("inf", "∞"))
    L += ["", "## Method", "",
          "* Body-freedom flutter couples the aircraft's short period with the wing's first bending. Raising the bending frequency helps slowly "
          "(the flutter speed rises about in proportion); the mode **shape** matters as much: a stiff inboard spar with a flexible outer wing "
          "moves the bending node outboard and reduces the coupling with the pitch motion.",
          "* Each layout: the FEM wing with those rods (tools/fem_wing.wing_model, shell effective) reduced to its stiffness, the rods' mass on "
          "their axes, the aircraft's mass and the rigid-body remainder changed by the rods' mass; p-k with Theodorsen strips scaled to the "
          "VLM (tools/aeroelastic.py). Strength: the FEM layout check (ultimate loads, the shell alone outboard of the rods, tip deflection, tip strike).",
          "* Fit: the printed tube fits the airfoil where the rod ends (tools/fem_wing.fit_ok); the winner is checked by the engine's report.",
          "* Not varied: the rods' chordwise positions, the shell (line width, rib grid), the hinge layout. The servo stiffness is as "
          f"tools/aeroelastic.py (--servo-torque {a.servo_torque:g} N m at {a.servo_deg:g}°).", ""]
    open(os.path.join(out, "spars.md"), "w").write("\n".join(L) + "\n")
    f0 = lambda v: v if math.isfinite(v) else None
    js = lambda r: None if not r else dict(main=lbl(r["md"]), md=r["md"], me=r["me"], rear=lbl(r["rd"]), rd=r["rd"], re=r["re"], mass=r["mass"],
                                          v_sym=r["sym"]["v"], v_anti=r.get("anti", {}).get("v"), v_div=r.get("static", {}).get("v_div"),
                                          fails=r.get("fails"),
                                          roll_eff=max([v["eff_vd"] for v in r["static"].values() if isinstance(v, dict)], default=None) if r.get("static") else None)
    def clean(o):
        if isinstance(o, dict): return {k: clean(v) for k, v in o.items()}
        if isinstance(o, (list, tuple)): return [clean(v) for v in o]
        if isinstance(o, float) and not math.isfinite(o): return None
        return o
    json.dump(clean(dict(design=name, vd=a.vd, margin=a.margin, current=js(base), best=js(best), near=js(near), engine_ok=not bad, applied=applied,
                   params=ov, loosened=st.loose, layouts=[[*r["md"], r["me"], *r["rd"], r["re"], r["mass"], r["sym"]["f_bend"], f0(r["sym"]["v"])] for r in allr])), open(os.path.join(out, "spars.json"), "w"), indent=1, default=float)
    print(f"spars -> {out}/spars.md (+ spars.png, spars.json)")


if __name__ == "__main__":
    main()
