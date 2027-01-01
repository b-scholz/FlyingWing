# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""The designer's local server in-process, on a scratch repository (designs/, lib/, output/ in tmp_path):
the read API, the design PUT rules, the Host / Origin guards, path traversal and a job that runs a stub tool."""
import json
import os
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

import server as S


@pytest.fixture
def srv(tmp_path, monkeypatch):
    for d in ("designs", "lib", "airfoils", "tools", "output/demo/report"):
        (tmp_path / d).mkdir(parents=True)
    (tmp_path / "designs" / "demo.scad").write_text('// Demo wing\ntitle = "Demo";\ninclude <../lib/flyingwing.scad>\n')
    (tmp_path / "designs" / "_scratch.scad").write_text("x = 1;\n")
    (tmp_path / "lib" / "util.scad").write_text("function f() = 1;\n")
    (tmp_path / "output" / "demo" / "report" / "README.md").write_text("# report\n")
    (tmp_path / "output" / "secret.txt").write_text("no")
    (tmp_path / "tools" / "stub.py").write_text("import sys\nprint('stub', *sys.argv[1:])\n")
    monkeypatch.setattr(S, "ROOT", str(tmp_path))
    monkeypatch.setitem(S.TOOL_TASKS, "stub", ("tools/stub.py", "test stub", "positional"))
    jobs = S.Jobs(1)
    h = ThreadingHTTPServer(("127.0.0.1", 0), None)
    port = h.server_address[1]
    h.RequestHandlerClass = S.make_handler(jobs, {f"127.0.0.1:{port}", f"localhost:{port}"})
    h.daemon_threads = True
    threading.Thread(target=h.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{port}", tmp_path
    h.shutdown(); h.server_close()


def call(base, path, method="GET", body=None, headers=None):
    data = json.dumps(body).encode() if body is not None else None
    h = {"Content-Type": "application/json"} if data else {}
    h.update(headers or {})
    req = urllib.request.Request(base + path, data=data, method=method, headers=h)
    try:
        with urllib.request.urlopen(req, timeout=20) as r:
            raw = r.read(); ct = r.headers.get("Content-Type", "")
            return r.status, (json.loads(raw) if ct.startswith("application/json") else raw), r.headers
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"{}"), e.headers


def test_info_designs_files(srv):
    base, _ = srv
    c, info, _ = call(base, "/api/info")
    assert c == 200 and info["designs"] == ["demo"] and "stub" in info["tasks"] and info["tools"]["web"] is False
    c, ds, _ = call(base, "/api/designs")
    assert ds[0]["name"] == "demo" and ds[0]["outputs"]["readme"] and not ds[0]["outputs"]["stl"]
    c, fs, _ = call(base, "/api/files")
    assert set(fs) == {"lib/util.scad", "designs/demo.scad"}
    c, d, _ = call(base, "/api/designs/demo")
    assert c == 200 and "Demo" in d["text"]
    assert call(base, "/api/designs/nope")[0] == 404
    c, page, _ = call(base, "/")
    assert c == 200 and b"make web" in page


def test_outputs_and_traversal(srv):
    base, _ = srv
    c, outs, _ = call(base, "/api/outputs/demo")
    assert [o["path"] for o in outs] == [os.path.join("report", "README.md")]
    c, body, h = call(base, "/out/demo/report/README.md")
    assert c == 200 and body == b"# report\n" and h["Content-Type"].startswith("text/plain")
    assert call(base, "/out/demo/../secret.txt")[0] == 404
    assert call(base, "/out/demo/%2e%2e/secret.txt")[0] == 404
    assert call(base, "/api/outputs/..")[0] == 400
    assert call(base, "/nowhere")[0] == 404


def test_guards(srv):
    base, _ = srv
    assert call(base, "/api/info", headers={"Host": "evil.example:80"})[0] == 403
    assert call(base, "/api/info", headers={"Origin": "https://evil.example"})[0] == 403
    c, _, h = call(base, "/api/info", headers={"Origin": "http://localhost:5173"})
    assert c == 200 and h["Access-Control-Allow-Origin"] == "http://localhost:5173"
    assert call(base, "/api/info", headers={"Origin": "null"})[0] == 200
    assert call(base, "/api/info", method="OPTIONS")[0] == 204


def test_put_design(srv):
    base, root = srv
    assert call(base, "/api/designs/new1", "PUT", {"text": "a = 1;"})[0] == 200
    assert (root / "designs" / "new1.scad").read_text() == "a = 1;\n"
    assert call(base, "/api/designs/new1", "PUT", {"text": "a = 2;"})[0] == 409
    assert call(base, "/api/designs/new1", "PUT", {"text": "a = 2;", "overwrite": True})[0] == 200
    assert call(base, "/api/designs/bad.name", "PUT", {"text": "a = 1;"})[0] == 400
    assert call(base, "/api/designs/x", "PUT", {"text": "  "})[0] == 400
    st, r = call(base, "/api/designs/newer", "PUT", {"text": "include <not_here.scad>\ninclude <../airfoils/nor_this.scad>\n"})[:2]
    assert st == 400 and "not_here.scad, nor_this.scad" in str(r) and "git pull" in str(r)      # a page newer than the folder
    assert call(base, "/api/designs/loop", "PUT", {"text": "include <loop.scad>\n"})[0] == 400
    req = urllib.request.Request(base + "/api/designs/y", data=b"a=1", method="PUT", headers={"Content-Type": "text/plain"})
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(req, timeout=10)
    assert e.value.code == 400
    assert call(base, "/api/other", "PUT", {"text": "a"})[0] == 404


def test_job_rules_and_run(srv):
    base, _ = srv
    assert call(base, "/api/jobs", "POST", {"design": "nope", "task": "stub"})[0] == 400
    assert call(base, "/api/jobs", "POST", {"design": "demo", "task": "rm"})[0] == 400
    assert call(base, "/api/jobs", "POST", {"design": "demo", "task": "stub", "args": ["; rm -rf /"]})[0] == 400
    assert call(base, "/api/jobs", "POST", {"design": "demo", "task": "vlm", "args": ["--x"]})[0] == 400
    c, j, _ = call(base, "/api/jobs", "POST", {"design": "demo", "task": "stub", "args": ["--n", "3"], "apply": True})
    assert c == 201 and j["cmd"][-4:] == ["designs/demo.scad", "--n", "3", "--apply"]
    for _ in range(200):
        c, v, _ = call(base, f"/api/jobs/{j['id']}?since=0")
        if v["state"] in ("done", "failed"):
            break
        time.sleep(0.05)
    assert v["state"] == "done" and v["rc"] == 0
    assert "stub designs/demo.scad --n 3 --apply" in v["log"]
    c, lst, _ = call(base, "/api/jobs")
    assert lst[0]["id"] == j["id"] and "log" not in lst[0]
    assert call(base, "/api/jobs/abc123")[0] == 404
    assert call(base, f"/api/jobs/{j['id']}/cancel", "POST", {})[0] == 200
    assert call(base, "/api/jobs/abc123/cancel", "POST", {})[0] == 404
    assert call(base, "/api/zzz", "POST", {})[0] == 404


def test_job_commands():
    assert S.Job("w", "vlm", [], False).cmd[:4] == ["make", f"-j{S.NPROC}", "--no-print-directory", "vlm"]
    cmd = S.Job("w", "propulsion", ["--cells", "3"], True).cmd
    assert cmd[-1] == "PROP_ARGS=--cells 3 --apply"
    assert S.Job("w", "propulsion", [], True).cmd[-1] == "PROP_ARGS=--apply"
    cmd = S.Job("w", "optimize", ["--rounds", "1"], False).cmd
    assert cmd[3:5] == ["--design", "designs/w.scad"] and cmd[-2:] == ["--rounds", "1"]


def test_job_cancel_queued_and_log_cap(monkeypatch):
    j = S.Job("w", "vlm", [], False)
    j.cancel(); assert j.state == "cancelled"
    j.run(); assert j.started is None                     # a cancelled job does not start
    monkeypatch.setattr(S, "LOG_MAX", 5)
    for i in range(12):
        j.add(f"l{i}\n")
    assert j.log == [f"l{i}" for i in range(7, 12)]


def test_job_missing_program(tmp_path, monkeypatch):
    monkeypatch.setattr(S, "ROOT", str(tmp_path))
    j = S.Job("w", "vlm", [], False); j.cmd = ["/nonexistent/prog"]
    j.run()
    assert j.rc == 127 and j.state == "failed" and "cannot run" in j.log[1]
