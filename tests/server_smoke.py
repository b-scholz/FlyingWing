#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Smoke test of the local server (tools/server.py): info, files, designs, the guards (Host, origin, names,
overwrite, self-include, path traversal), saving a design, a build-guide job and its output, cancelling a job.
Cleans up after itself. usage: python tests/server_smoke.py   (make server-test; CI)"""
import io
import json
import os
import shutil
import subprocess
import sys
import time
import urllib.error
import urllib.request
import zipfile

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
PORT = 8767
B = f"http://127.0.0.1:{PORT}"
NAME = "smoke_server_test"
fails = []


def req(method, path, body=None, headers=None):
    h = {"Content-Type": "application/json", **(headers or {})}
    r = urllib.request.Request(B + path, method=method, headers=h, data=json.dumps(body).encode() if body is not None else None)
    try:
        with urllib.request.urlopen(r, timeout=30) as f:
            data = f.read()
            return f.status, json.loads(data) if f.headers.get("Content-Type", "").startswith("application/json") else data
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"{}")


def check(ok, what):
    print(("ok   " if ok else "FAIL ") + what)
    if not ok:
        fails.append(what)


def build_guide():
    s, j = req("POST", "/api/jobs", {"design": NAME, "task": "build-guide"})
    check(s == 201, "build-guide job queued")
    for _ in range(240):
        s, j = req("GET", f"/api/jobs/{j['id']}?since=0")
        if j["state"] in ("done", "failed", "cancelled"): break
        time.sleep(0.5)
    check(j["state"] == "done", "build-guide job done" + ("" if j["state"] == "done" else ":\n" + "\n".join(j["log"][-15:])))
    s, out = req("GET", f"/api/outputs/{NAME}")
    check(s == 200 and any(f["path"] == "report/build.md" for f in out), "build.md listed")
    s, md = req("GET", f"/out/{NAME}/report/build.md")
    check(s == 200 and b"1020 mm" in md, "build.md served, shows the design's span")


def full_run():
    """the page's Run button, short (FW_QUICK): progress, the new design, its documents"""
    s, j = req("POST", "/api/jobs", {"design": NAME, "task": "run"})
    check(s == 201 and j["new"] == NAME + "_opt", "run queued, the new design's name known")
    check(req("POST", "/api/jobs", {"design": NAME, "task": "run"})[0] == 409, "a second run into the same design refused")
    seen = []
    for _ in range(1800):
        s, j = req("GET", f"/api/jobs/{j['id']}?since=0")
        if j["progress"]: seen.append(j["progress"]["pct"])
        if j["state"] in ("done", "failed", "cancelled"): break
        time.sleep(0.5)
    check(j["state"] == "done" and bool(j.get("result")), "run done" + ("" if j["state"] == "done" else ":\n" + "\n".join(j["log"][-15:])))
    check(len(set(seen)) > 3 and seen[-1] == 100, "progress reported")
    check(not any(x.startswith("@progress") for x in j["log"]), "progress lines are not in the log")
    n = NAME + "_opt"
    s, z = req("GET", f"/out/{n}/{n}_documents.zip")
    names = zipfile.ZipFile(io.BytesIO(z)).namelist() if s == 200 else []
    check(f"{n}/report.html" in names and f"{n}/build.html" in names and f"{n}/{n}.scad" in names and not any(x.endswith(".stl") for x in names), "documents ZIP, without STLs")
    check(req("GET", f"/api/designs/{NAME}")[1]["text"].count("span = 1020") == 1, "the design itself is unchanged")


def main():
    srv = subprocess.Popen([sys.executable, os.path.join(ROOT, "tools", "server.py"), "--port", str(PORT)], cwd=ROOT,
                           stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, env=dict(os.environ, FW_QUICK="1"))
    try:
        for _ in range(50):
            try:
                urllib.request.urlopen(B + "/api/info", timeout=1); break
            except Exception:
                time.sleep(0.2)
        s, info = req("GET", "/api/info")
        check(s == 200 and info["server"] == "flyingwing" and "wing1000_fin_motor" in info["designs"], "info")
        s, files = req("GET", "/api/files")
        check(s == 200 and "lib/flyingwing.scad" in files and "designs/wing1000_fin_motor.scad" in files, "files")
        s, _ = req("GET", "/api/info", headers={"Host": f"evil.example:{PORT}"})
        check(s == 403, "foreign Host refused")
        s, _ = req("GET", "/api/info", headers={"Origin": "https://evil.example"})
        check(s == 403, "foreign origin refused")
        s, _ = req("PUT", "/api/designs/..%2Fx", {"text": "x"})
        check(s in (400, 404), "bad design name refused")
        s, _ = req("PUT", f"/api/designs/{NAME}", {"text": f"include <{NAME}.scad>\n"})
        check(s == 400, "self-include refused")
        text = f'// =====\n//  Design "{NAME}": smoke test\n// =====\ninclude <wing1000_fin_motor.scad>\nspan = 1020;\n'
        s, _ = req("PUT", f"/api/designs/{NAME}", {"text": text})
        check(s == 200 and os.path.exists(os.path.join(ROOT, "designs", NAME + ".scad")), "save design")
        s, _ = req("PUT", f"/api/designs/{NAME}", {"text": text})
        check(s == 409, "existing design needs overwrite")
        s, d = req("GET", f"/api/designs/{NAME}")
        check(s == 200 and d["text"] == text, "read design back")
        s, _ = req("POST", "/api/jobs", {"design": NAME, "task": "rm -rf /"})
        check(s == 400, "unknown task refused")
        s, _ = req("POST", "/api/jobs", {"design": NAME, "task": "optimize", "args": ["--x; rm -rf /"]})
        check(s == 400, "shell characters in args refused")
        if not info["tools"]["make"]:                               # (Windows: the make tasks run in WSL)
            s, j = req("POST", "/api/jobs", {"design": NAME, "task": "report-txt"})
            time.sleep(1)
            check("needs GNU make" in "\n".join(req("GET", f"/api/jobs/{j['id']}?since=0")[1]["log"]), "no make: the job says so")
            s, _ = req("POST", "/api/jobs", {"design": NAME, "task": "sweep-corr"}); jid = _["id"]
            for _ in range(240):
                j = req("GET", f"/api/jobs/{jid}?since=0")[1]
                if j["state"] in ("done", "failed", "cancelled"): break
                time.sleep(0.5)
            check(j["state"] == "done", "a Python job done" + ("" if j["state"] == "done" else ":\n" + "\n".join(j["log"][-15:])))
        else:
            build_guide()
        if info["tools"]["node"]:
            full_run()
        s, _ = req("GET", f"/out/{NAME}/%2e%2e/%2e%2e/designs/wing1000_fin_motor.scad")
        check(s == 404, "path traversal refused")
        s, j2 = req("POST", "/api/jobs", {"design": NAME, "task": "optimize-vlm"})   # (starts slowly and needs no OpenSCAD to do so)
        for _ in range(100):
            if req("GET", f"/api/jobs/{j2['id']}")[1]["state"] != "queued": break
            time.sleep(0.05)
        time.sleep(0.3)
        s, j2 = req("POST", f"/api/jobs/{j2['id']}/cancel", {})
        for _ in range(40):
            s, j2 = req("GET", f"/api/jobs/{j2['id']}")
            if j2["state"] not in ("running", "queued"): break
            time.sleep(0.25)
        check(j2["state"] == "cancelled", "cancel a job")
    finally:
        srv.terminate()
        for n in (NAME, NAME + "_opt"):
            p = os.path.join(ROOT, "designs", n + ".scad")
            if os.path.exists(p): os.remove(p)
            shutil.rmtree(os.path.join(ROOT, "output", n), ignore_errors=True)
    print("server smoke test: " + ("ok" if not fails else f"{len(fails)} FAILED"))
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
