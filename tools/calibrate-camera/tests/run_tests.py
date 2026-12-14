"""Run every test of the Calibrate Camera web tool:  python tests/run_tests.py

1. index.html is the current build of src/           (python build.py --check)
2. SciPy writes MAT-file fixtures                     (tests/make_fixtures.py)
3. the maths, in Node                                 (tests/core.test.js)
4. MAT-file reader/writer and the exports, in Node    (tests/io.test.js)
5. Python reads what the JavaScript wrote             (tests/check_outputs.py)
6. the page in a headless browser                     (tests/ui_test.py; skipped without Playwright)

Needs Node 18 or newer, Python with NumPy and SciPy. OpenCV and Playwright are optional.
Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
import os, shutil, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
tmp = tempfile.mkdtemp(prefix="calcam_")
node = shutil.which("node")
if not node:
    sys.exit("Node.js was not found; it is needed for the JavaScript tests")
steps = [("build is current", [sys.executable, os.path.join(ROOT, "build.py"), "--check"]),
         ("fixtures", [sys.executable, os.path.join(HERE, "make_fixtures.py"), tmp]),
         ("maths (Node)", [node, os.path.join(HERE, "core.test.js"), tmp]),
         ("files and exports (Node)", [node, os.path.join(HERE, "io.test.js"), tmp]),
         ("Python reads the outputs", [sys.executable, os.path.join(HERE, "check_outputs.py"), tmp]),
         ("page in a browser", [sys.executable, os.path.join(HERE, "ui_test.py"), tmp])]
failed = []
for name, cmd in steps:
    print(f"\n=== {name}", flush=True)
    if subprocess.run(cmd, cwd=ROOT).returncode:
        failed.append(name)
shutil.rmtree(tmp, ignore_errors=True)
print("\n" + ("FAILED: " + ", ".join(failed) if failed else "ALL PASSED"))
sys.exit(1 if failed else 0)
