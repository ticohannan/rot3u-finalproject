"""Check that files saved or exported by a CAD seat sit only in the folders set aside for them.

  python scripts/origin_check.py [--root <repo>] [--restricted solidworks ...] [--staged] [--strict]

A repo that publishes the same part twice, once from its spec under the project's own license
and once as SolidWorks output under the seat's terms, keeps the two apart by path
(docs/OUTPUT_LICENSING.md). This reads the tracked files (or, with --staged, the files about
to be committed) and reports:

  native     a SolidWorks file type (.SLDPRT, .SLDASM, .SLDDRW, templates, .CWR, eDrawings)
             outside the restricted folders
  producer   a STEP, IGES, Parasolid, 3MF or PDF outside them that names SolidWorks as its writer
  unmarked   an STL or 3MF outside them with no sign of where it came from: no
             <stem>_origin.json beside it with "origin": "spec", and no "origin" metadata
             (a warning; --strict makes it an error)
  no_license a restricted folder that holds files but no LICENSE

Exit 0 when clean, 1 when there is an error. Standard library only, any OS, so it can be
copied into a repo that does not use the kit and run as a pre-commit hook:

  printf '#!/bin/sh\\npython tools/origin_check.py --staged\\n' > .git/hooks/pre-commit

What it cannot see: a screenshot or plot made by the seat, a PDF whose footer is drawn as
vectors with no producer string, numbers copied into a table. Those follow the path rule by
hand.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import zipfile
from pathlib import Path

NATIVE = {".sldprt", ".sldasm", ".slddrw", ".prtdot", ".asmdot", ".drwdot", ".slddrt", ".sldlfp",
          ".sldftp", ".cwr", ".eprt", ".easm", ".edrw"}
NEUTRAL = {".step", ".stp", ".igs", ".iges", ".x_t", ".x_b", ".pdf"}
MESH = {".stl", ".3mf"}
NEEDLE = b"solidworks"


def tracked(root: Path, staged: bool) -> list[str]:
    cmd = (["git", "diff", "--cached", "--name-only", "--diff-filter=ACMR", "-z"] if staged
           else ["git", "ls-files", "-z"])
    out = subprocess.run(cmd, cwd=root, capture_output=True, check=True).stdout
    return [p for p in out.decode("utf-8", "replace").split("\0") if p]


def _names_solidworks(path: Path) -> bool:
    try:
        if path.suffix.lower() == ".3mf":
            with zipfile.ZipFile(path) as z:
                return any(NEEDLE in z.read(n)[:8192].lower() for n in z.namelist() if n.endswith(".model"))
        data = path.read_bytes()
    except (OSError, zipfile.BadZipFile):
        return False
    if path.suffix.lower() == ".pdf":
        return NEEDLE in data[:65536].lower() or NEEDLE in data[-65536:].lower()
    return NEEDLE in data[:8192].lower()


def _mesh_marked(path: Path) -> bool:
    side = path.with_name(path.stem + "_origin.json")
    if side.exists():
        try:
            return json.loads(side.read_text(encoding="utf-8")).get("origin") == "spec"
        except (OSError, ValueError):
            return False
    if path.suffix.lower() == ".3mf":
        try:
            with zipfile.ZipFile(path) as z:
                return any(b'name="origin"' in z.read(n)[:8192] for n in z.namelist() if n.endswith(".model"))
        except (OSError, zipfile.BadZipFile):
            return False
    return False


def check(root: Path, restricted: list[str], staged: bool = False) -> dict:
    root = Path(root)
    dirs = [r.strip("/").replace("\\", "/") + "/" for r in restricted]
    errors, warnings = [], []
    files = tracked(root, staged)
    for rel in files:
        if any(rel.startswith(d) or f"/{d}" in f"/{rel}" for d in dirs):
            continue
        p, ext = root / rel, Path(rel).suffix.lower()
        if ext in NATIVE:
            errors.append({"code": "native", "file": rel})
        elif ext in NEUTRAL | {".3mf"} and p.exists() and _names_solidworks(p):
            errors.append({"code": "producer", "file": rel})
        elif ext in MESH and p.exists() and not _mesh_marked(p):
            warnings.append({"code": "unmarked", "file": rel})
    for d in dirs:
        held = [f for f in tracked(root, False) if f.startswith(d)]
        if held and not any(Path(f).name.upper().startswith("LICENSE") and f.count("/") == d.count("/")
                            for f in held):
            errors.append({"code": "no_license", "file": d})
    return {"checked": len(files), "restricted": dirs, "errors": errors, "warnings": warnings}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=".")
    ap.add_argument("--restricted", nargs="*", default=["solidworks"],
                    help="folders that may hold seat output (default: solidworks)")
    ap.add_argument("--staged", action="store_true", help="only files staged for commit")
    ap.add_argument("--strict", action="store_true", help="warnings are errors")
    a = ap.parse_args(argv)
    r = check(Path(a.root), a.restricted, a.staged)
    bad = r["errors"] + (r["warnings"] if a.strict else [])
    for kind, rows in (("error", r["errors"]), ("warning", r["warnings"])):
        for e in rows:
            print(f"{kind}: {e['code']}: {e['file']}")
    print(f"origin_check: {r['checked']} files, {len(r['errors'])} errors, {len(r['warnings'])} warnings; "
          f"seat output allowed in: {', '.join(r['restricted'])}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
