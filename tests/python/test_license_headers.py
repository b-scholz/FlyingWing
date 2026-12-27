# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""tools/license_headers.py: header placement (after a shebang / coding line), idempotence, the file selection."""
import license_headers as LH


def test_python_header_after_the_shebang():
    t = LH.text_with_header("tools/x.py", '#!/usr/bin/env python3\n"""doc"""\n')
    assert t.splitlines()[:3] == ["#!/usr/bin/env python3", f"# {LH.SPDX}", f"# {LH.OWNER}"]
    assert t.endswith('"""doc"""\n')


def test_python_header_after_a_coding_line():
    t = LH.text_with_header("tools/x.py", "#!/usr/bin/env python3\n# -*- coding: utf-8 -*-\nx = 1\n")
    assert t.splitlines()[2] == f"# {LH.SPDX}"


def test_python_header_without_shebang():
    assert LH.text_with_header("tests/t.py", "import os\n").splitlines()[0] == f"# {LH.SPDX}"


def test_scad_header_first():
    t = LH.text_with_header("lib/x.scad", "// title\nx = 1;\n")
    assert t.splitlines()[:3] == [f"// {LH.SPDX}", f"// {LH.OWNER}", "// title"]


def test_idempotent():
    once = LH.text_with_header("lib/x.scad", "x = 1;\n")
    assert LH.text_with_header("lib/x.scad", once) is None


def test_file_selection_skips_airfoils_and_scratch(root):
    fs = LH.files()
    assert "tools/license_headers.py" in fs and "lib/util.scad" in fs
    assert not any(f.startswith(("airfoils/", "designs/_")) or f == "designs/test.scad" for f in fs)
