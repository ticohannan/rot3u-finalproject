"""Build index.html, the single-file page, from src/. Run:  python build.py   (python build.py --check only compares)

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
import base64, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
VERSION = "1.0.0"


def read(*parts, mode="r"):
    with open(os.path.join(HERE, *parts), mode, **({} if "b" in mode else {"encoding": "utf-8"})) as f:
        return f.read()


def build():
    page = read("src", "app.html")
    img = "data:image/jpeg;base64," + base64.b64encode(read("sample", "CameraCalP1.jpg", mode="rb")).decode()
    for mark, text in (("/*__CORE__*/", read("src", "core.js")), ("/*__MAT__*/", read("src", "matfile.js")), ("/*__IO__*/", read("src", "io.js")),
                       ("__SAMPLE_IMG__", img), ("/*__SAMPLE_POINTS__*/[]", read("sample", "sample_points.json").strip()), ("__VERSION__", VERSION)):
        if page.count(mark) != 1:
            raise SystemExit(f"build: marker {mark!r} found {page.count(mark)} times in src/app.html")
        page = page.replace(mark, text)
    return page


if __name__ == "__main__":
    out, page = os.path.join(HERE, "index.html"), build()
    if "--check" in sys.argv:
        same = os.path.exists(out) and read("index.html") == page
        print("index.html is up to date" if same else "index.html is OUT OF DATE: run python build.py")
        sys.exit(0 if same else 1)
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write(page)
    print(f"wrote index.html ({len(page) / 1e6:.2f} MB), version {VERSION}")
