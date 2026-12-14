"""Check the bring-up guide against itself and against the code it names (bringup/maintaining.md, section 5).

    python bringup/tools/check_guide.py

Prints every problem found and exits with 1 if there is any. Needs only Python 3.8+; with numpy and
matplotlib installed it also redraws the figures into a temporary folder and compares the file names.
Copyright (c) 2026 Tico Hannan. BSD-3-Clause, see LICENSE.
"""
import re
import sys
import tempfile
from pathlib import Path

GUIDE = Path(__file__).resolve().parents[1]
REPO = GUIDE.parent

STAGE_PARTS = ["What this stage is for", "You start with", "You finish with", "Flow chart", "Code used",
               "Step by step", "Record", "Check before moving on", "If it goes wrong", "Example"]
NO_VERSION_LINE = {"CHANGELOG.md", "LICENSE"}          # pages that do not repeat the guide's version
LINK = re.compile(r"!?\[[^\]]*\]\(([^)\s]+)\)")


def pages():
    """Every Markdown page of the guide, worksheets included."""
    return sorted(p for p in GUIDE.rglob("*.md"))


def guide_version():
    m = re.search(r"^\*\*Version:\*\*\s*(\S+)", (GUIDE / "README.md").read_text(encoding="utf-8"), re.M)
    return m.group(1) if m else None


def check_versions(problems):
    v = guide_version()
    if not v:
        problems.append("README.md: no **Version:** line"); return
    for p in pages():
        if p.name in NO_VERSION_LINE or p.parent.name == "worksheets" or p == GUIDE / "README.md":
            continue
        m = re.search(r"\*\*Guide version:\*\*\s*(\S+)", p.read_text(encoding="utf-8"))
        if not m:
            problems.append(f"{p.relative_to(GUIDE)}: no **Guide version:** line")
        elif m.group(1) != v:
            problems.append(f"{p.relative_to(GUIDE)}: guide version {m.group(1)}, README says {v}")
    if not re.search(r"^\|\s*" + re.escape(v) + r"\s*\|", (GUIDE / "CHANGELOG.md").read_text(encoding="utf-8"), re.M):
        problems.append(f"CHANGELOG.md: no row for version {v}")


def check_stage_parts(problems):
    stages = sorted((GUIDE / "stages").glob("*.md"))
    readme = (GUIDE / "README.md").read_text(encoding="utf-8")
    for p in stages:
        heads = re.findall(r"^## (.+)$", p.read_text(encoding="utf-8"), re.M)
        at = 0
        for part in STAGE_PARTS:
            hit = next((i for i in range(at, len(heads)) if re.match(re.escape(part) + r"(?![A-Za-z])", heads[i])), None)
            if hit is None:
                problems.append(f"stages/{p.name}: part '{part}' is missing or out of order")
            else:
                at = hit + 1
        n = int(p.name[:2])
        if f"stages/{p.name}" not in readme:
            problems.append(f"README.md: the stage table has no link to stages/{p.name}")
        if not re.search(rf"Stage {n}</b>", readme):
            problems.append(f"README.md: the master flow chart has no box for stage {n}")
    return stages


def check_links(problems):
    for p in pages():
        text = re.sub(r"```.*?```", "", p.read_text(encoding="utf-8"), flags=re.S)   # not inside code blocks
        for target in LINK.findall(text):
            if re.match(r"[a-z]+://", target) or target.startswith(("#", "mailto:")):
                continue
            path = (p.parent / target.split("#")[0]).resolve()
            if not path.exists():
                problems.append(f"{p.relative_to(GUIDE)}: link to '{target}' points at nothing")


def check_flow_charts(problems):
    for p in pages():
        text = p.read_text(encoding="utf-8")
        if text.count("```") % 2:
            problems.append(f"{p.relative_to(GUIDE)}: a ``` code fence is not closed")
        for block in re.findall(r"```mermaid\n(.*?)```", text, re.S):
            if not block.lstrip().startswith("flowchart"):
                problems.append(f"{p.relative_to(GUIDE)}: a mermaid block does not start with 'flowchart'")
            if block.count("[") != block.count("]") or block.count("{") != block.count("}"):
                problems.append(f"{p.relative_to(GUIDE)}: unbalanced brackets in a flow chart")


def table_rows(text, first_header):
    """Rows (lists of cells) of the Markdown table whose header row starts with first_header."""
    rows, inside = [], False
    for line in text.splitlines():
        if line.startswith("|"):
            cells = [c.strip() for c in line.strip().strip("|").split("|")]
            if cells[0] == first_header:
                inside = True; continue
            if inside and not set(cells[0]) <= set("-: "):
                rows.append(cells)
        else:
            inside = False
    return rows


def source_version(path):
    """The version a source file (or its tool's README) states, or None."""
    f = REPO / path
    if f.suffix == ".ino":
        m = re.search(r'#define\s+FW_VERSION\s+"([^"]+)"', f.read_text(encoding="utf-8"))
    elif f.name == "__init__.py":
        m = re.search(r'__version__\s*=\s*"([^"]+)"', f.read_text(encoding="utf-8"))
    else:
        m = None
        for folder in (f.parent, f.parent.parent):
            readme = folder / "README.md"
            if readme.exists():
                m = re.search(r"^\*\*Version:\*\*\s*(\S+)", readme.read_text(encoding="utf-8"), re.M)
                if m:
                    break
    return m.group(1) if m else None


def code_name(cell):
    m = re.search(r"`([^`]+)`", cell)
    return m.group(1) if m else None


def check_code_versions(problems, stages):
    rows = table_rows((GUIDE / "code-versions.md").read_text(encoding="utf-8"), "Code")
    if not rows:
        problems.append("code-versions.md: the table was not found"); return
    by_stage = {int(p.name[:2]): p for p in stages}
    manifest = {}
    for r in rows:
        if len(r) != 7:
            problems.append(f"code-versions.md: row '{r[0]}' has {len(r)} cells, not 7"); continue
        code, repo, path, version, commit, used, _ = r
        path = path.strip("`")
        name = code_name(code)
        if name:
            manifest.setdefault(name, set()).add(version)
        if not re.fullmatch(r"[0-9a-f]{7,40}", commit):
            problems.append(f"code-versions.md: '{code}' has no pinned commit")
        if repo == "this":
            if not (REPO / path).exists():
                problems.append(f"code-versions.md: '{code}' points at {path}, which does not exist"); continue
            if re.fullmatch(r"[0-9][0-9.]*", version):
                found = source_version(path)
                if found != version:
                    problems.append(f"code-versions.md: '{code}' is listed as {version}, the source says {found}")
        for n in [int(x) for x in re.findall(r"\d+", used)]:
            page = by_stage.get(n)
            if page is None:
                problems.append(f"code-versions.md: '{code}' names stage {n}, which has no page")
            elif name and name not in page.read_text(encoding="utf-8"):
                problems.append(f"code-versions.md: '{code}' names stage {n}, but stages/{page.name} never mentions {name}")
    for p in stages:                                      # the versions in each page's own "Code used" table
        for r in table_rows(p.read_text(encoding="utf-8"), "Code"):
            name = code_name(r[0])
            if len(r) >= 3 and name in manifest and re.fullmatch(r"[0-9][0-9.]*", r[2]) and r[2] not in manifest[name]:
                problems.append(f"stages/{p.name}: {name} is listed as {r[2]}, code-versions.md says {sorted(manifest[name])}")


def check_figures(problems):
    have = sorted(p.name for p in (GUIDE / "figures").glob("*.svg"))
    try:
        sys.path.insert(0, str(GUIDE / "figures"))
        import make_figures
    except ImportError as e:                               # numpy or matplotlib missing: nothing to compare
        return f"figures not redrawn ({e})"
    with tempfile.TemporaryDirectory() as tmp:
        drawn = make_figures.main(tmp)
    if drawn != have:
        problems.append(f"figures: make_figures.py draws {drawn}, the folder holds {have}")
    return f"{len(drawn)} figures redrawn"


def run():
    problems = []
    check_versions(problems)
    stages = check_stage_parts(problems)
    check_links(problems)
    check_flow_charts(problems)
    check_code_versions(problems, stages)
    note = check_figures(problems)
    return problems, note


if __name__ == "__main__":
    found, said = run()
    for line in found:
        print("PROBLEM", line)
    print(f"guide {guide_version()}: {len(pages())} pages, {said}, {len(found)} problem(s)")
    sys.exit(1 if found else 0)
