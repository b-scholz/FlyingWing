# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Shared test setup: the tools/ directory on the import path (the tools import each other by module name), the
repository root and skips for the external programs."""
import os
import shutil
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(ROOT, "tools")
if TOOLS not in sys.path:
    sys.path.insert(0, TOOLS)


@pytest.fixture(scope="session")
def root():
    return ROOT


def have_node():
    return shutil.which("node") is not None


def have_openscad():
    return shutil.which(os.environ.get("OPENSCAD", "openscad")) is not None


needs_node = pytest.mark.skipif(not have_node(), reason="needs Node.js (the JS engine, web/cli.mjs)")


def pytest_collection_modifyitems(config, items):
    """the `integration` tests (whole tools, minutes each) run only when asked for: -m integration (or a marker
    expression naming it) or FW_TEST_INTEGRATION=1"""
    if os.environ.get("FW_TEST_INTEGRATION") == "1" or "integration" in (config.getoption("markexpr") or ""):
        return
    skip = pytest.mark.skip(reason="integration test: run with -m integration or FW_TEST_INTEGRATION=1")
    for it in items:
        if "integration" in it.keywords:
            it.add_marker(skip)
