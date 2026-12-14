"""The bring-up guide (bringup/): its own check, and the example touch file through touch_refit."""
import csv
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "bringup" / "tools"))
sys.path.insert(0, str(REPO / "tools"))


def test_guide_is_consistent():
    """BU-1, BU-3, BU-4, BU-7: versions, stage-page parts, links, flow charts, code versions, figures."""
    import check_guide
    problems, _ = check_guide.run()
    assert not problems, "\n".join(problems)


def test_example_touch_file_refits():
    """The worksheet's example recovers the offsets it was made with (base -2 deg, wrist +2 deg). The example was
    made with Sir Pinch-a-lot's config of 2026-11-22, kept in tests/data."""
    import rot3u_kin as K
    import touch_refit
    rob = K.read_robot(REPO / "tests" / "data" / "robot_config_sir_pinch_a_lot_2026-11-22.h")
    task = K.read_task(REPO / "configs" / "tasks" / "demo3_task_config.h")
    touches = []
    for row in csv.reader(open(REPO / "bringup" / "worksheets" / "touches-example.csv", encoding="utf-8")):
        if row and not row[0].strip().startswith("#"):
            v = [float(x) for x in row]
            touches.append((v[:5], v[5], v[6], v[7]))
    assert len(touches) == 6
    d, _, res = touch_refit.refit(rob, task, touches, joints=(0, 3))
    assert abs(d[0] + 2.0) < 0.4 and abs(d[3] - 2.0) < 0.4, d
    assert (res[:, 0] ** 2 + res[:, 1] ** 2).max() ** 0.5 < 2.0, res
