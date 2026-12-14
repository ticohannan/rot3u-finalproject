"""Command line: python -m magpick run constraints/checkers_magnet.json --out results/my_run [--quick]
                 python -m magpick compare results/my_run/results.json results/reference/results.json
Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import argparse
import json
import sys
import time

from . import report, study


def main(argv=None):
    p = argparse.ArgumentParser(prog="magpick")
    sub = p.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="run the whole study from a constraints file")
    r.add_argument("constraints")
    r.add_argument("--out", default="results/latest")
    r.add_argument("--quick", action="store_true", help="coarser grid (forces 2-5 % lower), about twice as fast")
    c = sub.add_parser("compare", help="compare two results.json files")
    c.add_argument("a")
    c.add_argument("b")
    c.add_argument("--tol", type=float, default=0.10, help="relative tolerance on forces")
    a = p.parse_args(argv)
    if a.cmd == "run":
        t0 = time.time()
        res = study.run(study.load_constraints(a.constraints), "quick" if a.quick else "reference")
        path = study.save(res, a.out)
        report.write(res, a.out)
        print(f"wrote {path} and report.md in {time.time() - t0:.0f} s")
        return 0
    ra, rb = json.load(open(a.a)), json.load(open(a.b))
    bad = report.compare(ra, rb, a.tol)
    print("same within tolerance" if not bad else f"{bad} values differ by more than {a.tol:.0%}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
