"""Motion study for the magnet pick-up, in the simulator: one T40 carried from square 22 through every square and every
usable storage slot and back, by armprec.magnet with joint zero errors the arm model does not know, the board check
after every move and the magnet's heat limit (servo_bridge 0.6) on the simulated board.

    python tour.py [--quick] [--out results]   under a minute; writes results/tour.json (tour_quick.json) and a table

The same jobs run on the arm from the pick_place notebook (studies/magnet-pickup/docs/pick-and-place.md).

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "arm-precision"))
from armprec import pickplace, simmagnet  # noqa: E402

WRONG = (0.8, -1.0, 0.6, 1.2, 0.0)        # joint zero errors, deg (as the pick-and-place tests)


def main(out: Path, quick=False):
    S, pp, pieces, spec = simmagnet.make_sim(squares=(22,), offsets=WRONG)
    pp.set_board({22: 1})
    jobs = pp.tour_jobs(22, quick=quick)
    views, where, unseen = pp.board_views()
    rows, t0 = [], time.time()
    for k, j in enumerate(jobs):
        n0 = len(pp.records); ts = S.world.t if hasattr(S, "world") else None
        row = {"n": k + 1, "a": j["a"], "b": j["b"]}
        try:
            r = pp.move(j["a"], j["b"])
            row.update(ok=True, error_mm=r.get("error_mm"), phi_pick=r["pick"]["phi"], phi_place=r["phi"],
                       attempts=r["attempt"] + 1, check=r.get("check"))
        except pickplace.RunStop as e:
            row.update(ok=False, why=str(e))
            print(k + 1, j, "STOPPED:", e)
            rows.append(row)
            break
        row["sim_s"] = round(S.world.t - ts, 1) if ts is not None else None
        rows.append(row)
        print(f"{k + 1:3d} {str(j['a']):>4} -> {str(j['b']):<4} "
              + (f"{row['error_mm']:4.1f} mm" if row.get("error_mm") is not None else "  -    ")
              + f"  pitch {row['phi_pick']}/{row['phi_place']}  tries {row['attempts']}  {row.get('sim_s')} s")
    waits = [e for e in getattr(pp, "_log_events", [])]
    errs = [r["error_mm"] for r in rows if r.get("error_mm") is not None]
    summary = {"moves": len(jobs), "done": sum(1 for r in rows if r.get("ok")),
               "placed_error_mm": {"median": float(np.median(errs)) if errs else None, "max": max(errs) if errs else None,
                                   "measured": len(errs)},
               "retried": [f"{r['a']}->{r['b']}" for r in rows if r.get("attempts", 1) > 1],
               "board_views": len(views), "not_checked": [str(u) for u in unseen],
               "magnet_hot_cutouts": pieces.world.arm.mag_hot,
               "sim_minutes": round(sum(r.get("sim_s") or 0 for r in rows) / 60, 1), "wall_s": round(time.time() - t0)}
    out.mkdir(parents=True, exist_ok=True)
    (out / ("tour_quick.json" if quick else "tour.json")).write_text(json.dumps({"summary": summary, "moves": rows}, indent=1, default=str) + "\n")
    print(json.dumps(summary, indent=1))
    return summary


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(HERE / "results"))
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    main(Path(a.out), a.quick)
