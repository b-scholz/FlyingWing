# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/pipeline.py (the full run) and tools/compare.py: scheduler, progress, names, file protection, verdicts."""
import json
import sys

import pytest

import compare as C
import pipeline as P


@pytest.fixture
def times(tmp_path, monkeypatch):
    monkeypatch.setattr(P, "TIMES", str(tmp_path / "times.json"))


def run(steps, capsys, cores=4):
    P.Runner(steps, cores).run()
    out = capsys.readouterr().out.splitlines()
    return out, [json.loads(x[10:]) for x in out if x.startswith("@progress ")]


def test_order_failures_and_progress(times, capsys):
    ran = []
    ok = lambda n: lambda say: ran.append(n)
    def boom(say): raise ValueError("no")
    S = [P.Step("a", "A", 0, ok("a"), secs=1), P.Step("b", "B", 1, boom, ["a"]), P.Step("c", "C", 2, ok("c"), ["b"]),
         P.Step("m", "M", 1, lambda say: False, ["a"], must=True), P.Step("x", "X", 2, ok("x"), ["m"]),
         P.Step("cmd", "Cmd", 2, [sys.executable, "-c", "print('hello')"], ["c"])]
    out, prog = run(S, capsys)
    assert ran == ["a", "c"]                                   # an optional step may fail, a needed one stops what follows
    assert {s.name: s.state for s in S} == dict(a="done", b="failed", c="done", m="failed", x="skipped", cmd="done")
    assert any(x == "[cmd] hello" for x in out) and any("ValueError: no" in x for x in out)
    pct = [p["pct"] for p in prog]
    assert pct == sorted(pct) and prog[-1]["done"] == 5 and prog[-1]["total"] == 6 and prog[-1]["left"] == 0
    assert json.load(open(P.TIMES)).keys() == {"a", "c", "cmd"}      # the times of the good steps, for the next estimate


def test_cores_budget(times, capsys):
    import threading, time
    now, most, lock = [0], [0], threading.Lock()
    def work(say):
        with lock: now[0] += 1; most[0] = max(most[0], now[0])
        time.sleep(0.1)
        with lock: now[0] -= 1
    run([P.Step(f"s{i}", "S", 0, work, cores=2) for i in range(5)], capsys, cores=4)
    assert most[0] == 2


def test_names_and_foreign_files(tmp_path, monkeypatch):
    monkeypatch.setattr(P, "ROOT", str(tmp_path)); d = tmp_path / "designs"; d.mkdir()
    assert [P.new_name(n) for n in ("w", "w_opt", "w_opt2")] == ["w_opt", "w_opt2", "w_opt3"]
    (d / "w_opt.scad").write_text("span = 1;\n")
    assert P.new_name("w") == "w_opt2"                          # somebody's own file is left alone
    (d / "w.scad").write_text('// Design "w": test\nspan = 2;\n')
    say = []
    assert P.copy_design(str(d / "w.scad"), str(d / "w_opt.scad"), say.append) is False
    assert (d / "w_opt.scad").read_text() == "span = 1;\n"
    assert P.copy_design(str(d / "w.scad"), str(d / "w_opt2.scad"), say.append)
    t = (d / "w_opt2.scad").read_text()
    assert 'Design "w_opt2"' in t and "span = 2;" in t and P.MARK in t
    assert P.new_name("w") == "w_opt2" and P.copy_design(str(d / "w.scad"), str(d / "w_opt2.scad"), say.append)      # its own may be replaced


def test_plan_has_no_external_programs():
    a = P.argparse.Namespace(optimise=True, jobs=8, rounds=1, pictures=False, quick=False, keep_shape=False)
    S, info = P.plan("designs/wing1000_fin_motor.scad", "w_opt", a)
    names = [s.name for s in S]
    assert len(set(names)) == len(names) and all(n in names[:i] for i, s in enumerate(S) for n in s.needs)
    cmds = " ".join(" ".join(s.cmd) for s in S if isinstance(s.cmd, list))
    assert "avl" not in cmds and "xfoil" not in cmds and "--no-structure" in cmds and "optimize_structure.py" in cmds
    assert P.Runner(S, 4).env["FW_EXTERNAL"] == "0"


def test_plan_with_openfoam(monkeypatch):
    import openfoam as OF
    monkeypatch.setattr(OF, "cores", lambda: 6)
    a = P.argparse.Namespace(optimise=True, keep_shape=False, rounds=2, jobs=8, pictures=False, quick=False, cfd="coarse", films=True)
    S, _ = P.plan("designs/wing1000_fin_motor.scad", "w_opt", a); by = {s.name: s for s in S}
    assert by["cfd"].cmd[-2:] == ["--level", "coarse"] and by["cfd"].env == {"FW_CFD": "1"} and by["cfd"].cores == 6
    assert "cfd" in by["films"].needs and {"cfd", "films"} <= set(by["write"].needs)
    assert not any(s.env for s in S if s.name not in ("cfd", "films")) and P.DOCS.search("flow_12deg.gif")


def test_plan_keeps_the_shape():
    a = P.argparse.Namespace(optimise=True, jobs=8, rounds=1, pictures=False, quick=False, keep_shape=True)
    S, _ = P.plan("designs/wing1000_fin_motor.scad", "w_opt", a)
    names = [s.name for s in S]
    assert "shape" not in names and "structure" in names and all(n in names[:i] for i, s in enumerate(S) for n in s.needs)


def test_external_programs_off(monkeypatch):
    import avl_check, xfoil
    monkeypatch.setenv("FW_EXTERNAL", "0")
    assert avl_check.find_avl() is None and xfoil.exe() is None


def test_metrics_verdicts():
    M = {m["key"]: m for m in C.metrics(dict(ld=10.0, sink=0.6, sm=9, hinge=30, flutter=40), dict(ld=11.0, sink=0.7, sm=10, hinge=35, flutter=40.2))}
    assert M["ld"]["verdict"] == "better" and M["sink"]["verdict"] == "worse" and M["sm"]["verdict"] == ""
    assert M["hinge"]["verdict"] == "same" and M["flutter"]["verdict"] == "same"
    assert C.metrics(dict(ld=10.0), {})[0]["after"] is None
