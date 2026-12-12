"""Checks for checkers_board.py v2.1: every tag decodes on every page where the layout JSON says it is,
nothing is printed inside the edge strips, and the layout keeps its promises (quiet zones, IDs).

    python test_checkers_board.py          (needs numpy, opencv-python, reportlab, pymupdf)
Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
import json, subprocess, sys, tempfile
from pathlib import Path
import numpy as np
import cv2

HERE = Path(__file__).resolve().parent


def detect(gray):
    d = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))
    _, ids, _ = d.detectMarkers(gray)
    return set() if ids is None else set(int(i) for i in ids.ravel())


def check(paper):
    import pymupdf
    out = Path(tempfile.mkdtemp()) / f"mat_{paper}.pdf"
    subprocess.run([sys.executable, str(HERE / "checkers_board.py"), "--paper", paper, "--output", str(out)],
                   check=True, capture_output=True)
    lay = json.loads(out.with_suffix(".json").read_text())
    m = lay["settings"]["margin_in"]
    for i, page in enumerate(pymupdf.open(str(out)), start=1):
        pix = page.get_pixmap(dpi=300, colorspace=pymupdf.csGRAY)
        g = np.frombuffer(pix.samples, np.uint8).reshape(pix.h, pix.w)
        k = int(m * 300) - 2
        ink = g < 250
        assert not (ink[:k].any() or ink[-k:].any() or ink[:, :k].any() or ink[:, -k:].any()), f"ink in edge strip p{i}"
        want = {t["id"] for t in lay["tags"] if i in t["pages"]}
        got = detect(g)
        assert want == got, (paper, i, sorted(want ^ got))
    ids = [t["id"] for t in lay["tags"]]
    assert len(ids) == len(set(ids)) and {0, 1, 2, 3} <= set(ids)
    # quiet zones of different tags never overlap or touch a dark square
    S = lay["settings"]["square_mm"]
    boxes = [(t["center"], t["side_mm"] / 2 + t["quiet_mm"]) for t in lay["tags"]]
    for a in range(len(boxes)):
        for b in range(a + 1, len(boxes)):
            (ca, ea), (cb, eb) = boxes[a], boxes[b]
            assert abs(ca[0] - cb[0]) >= ea + eb or abs(ca[1] - cb[1]) >= ea + eb
    for (c, e) in boxes:
        for sq in lay["squares"]:
            if sq["dark"]:
                assert abs(c[0] - sq["center"][0]) >= e + S / 2 - 1e-9 or abs(c[1] - sq["center"][1]) >= e + S / 2 - 1e-9
    # square numbers 1-32 and row numbers 1-8 are printed as text
    text = " ".join(page.get_text() for page in pymupdf.open(str(out))).split()
    assert all(str(n) in text for n in range(1, 33)), "a square number is missing"
    # v2.1.0 adds only the far-margin tags: everything of v2.0.0 is where it was
    old = json.loads((HERE.parent / "v2.0.0" / "checkers_board_v2.json").read_text())
    if paper == "letter":
        new_tags = {t["id"]: t for t in lay["tags"]}
        for t in old["tags"]:
            assert new_tags[t["id"]]["corners"] == t["corners"], t["id"]
        assert [s["center"] for s in lay["slots"]] == [s["center"] for s in old["slots"]]
        assert [s["center"] for s in lay["squares"]] == [s["center"] for s in old["squares"]]
        assert lay["bbox_X0_Y0_X1_Y1"] == old["bbox_X0_Y0_X1_Y1"] and lay["pages"]["count"] == old["pages"]["count"]
        extra = [t for t in lay["tags"] if t["kind"] == "margin"]
        assert len(extra) == 12 and min(t["id"] for t in extra) == 256
    print(f"{paper}: {lay['pages']['count']} pages, {len(ids)} tags decoded, edge strips clear")


if __name__ == "__main__":
    for p in ("letter", "a4"):
        check(p)
    print("all checks pass")
