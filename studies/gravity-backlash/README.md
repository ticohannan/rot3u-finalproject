# Gravity torque and backlash-flip study

Which side of its gear gap each joint of a ROT3U arm rests on, where that flips along a path, and how far
the joint sags. The answers come from a per-link mass model, so the pulse calibration can be corrected
ahead of time without extra sensors. The first arm is Sir Pinch-a-lot (ROT3U arm A, Rev B, wrist camera fitted).

| Folder | What it holds |
| --- | --- |
| `arms/` | One arm file per physical arm: DH table, pulse calibration, per-link mass / center of mass / inertia, backlash parameters (format in `docs/design.md` §2) |
| `gravbacklash/` | Python package: gravity torque (Spong g(q)), backlash model and feedforward, IK and paths, figures |
| `results/reference/` | Figures and `summary.json` behind the numbers below |
| `docs/` | `design.md` (requirements DD-GRAV GB-1 to GB-10, arm file format, tests), `method.md` (mass model, hand checks, flips, camera measurement plan) |
| `tests/` | `python tests/run_tests.py` |
| `cad/` | Part placements behind the arm file (transforms and part names only, no geometry) and `check_placements.py`, for rebuilding the arm in CAD (design §1 GB-11); mass exports, arm files made from them and comparisons (GB-12) |

**Status:** tested on Linux (Python 3.12); **not yet run on WinPython**. Backlash, stiffness and the friction band
in the arm file are **placeholders** until measured. NOT YET RUN ON HARDWARE.

## Results in one paragraph (reference run, 2026-11-15)

Holding torque at the straight-out home pose is 0.79 N·m at the shoulder, 0.41 at the elbow, 0.14 at the wrist
pitch and 0.016 at the roll. That is close to the MG996R's stall torque at the shoulder. On a Robot Demo 3 pick
and place (approach −75°) no joint changes face. The shoulder flips only when the arm leans back past about
θ2* 101–113°, and the elbow only with the forearm near vertical. The wrist pitch depends only on the gripper's
approach angle: it flips at −93° (roll A) or −82° (roll B), so a **straight-down pick puts the wrist at its
flip point**. The base and the roll are never loaded by gravity and need a same-side approach rule instead.

## Install (Windows, WinPython 3.12)

numpy and matplotlib only, both from wheels; no Visual C++ build tools are needed.

1. Take `studies/gravity-backlash` from the repository (or unzip it) to a path without spaces, for example
   `C:\work\gravity-backlash`.
2. Open the **WinPython Command Prompt** and go to the folder:
   ```
   cd C:\work\gravity-backlash
   ```
3. Install:
   ```
   pip install -e .
   ```
4. Run the tests (a few seconds):
   ```
   python tests\run_tests.py
   ```
   The last line should read `22 passed, 0 failed, 2 skipped` (the skipped tests need the source STL files, see "Rebuilding the arm in CAD").
5. Make the figures:
   ```
   python -m gravbacklash
   ```
   They go to `results\latest\`. Compare `summary.json` with `results\reference\summary.json`.

## Use from Python or Jupyter

```python
from gravbacklash import ArmModel, corrected_command
arm = ArmModel("arms/rot3u_sir_pinch_a_lot_revB.json")
arm.gravity_torque([10, 60, -70, -60, 0])   # N*m, joints 1..5, theta* in degrees as ik_demo's J takes them
arm.set_payload(0.025)                      # 25 g at the grasp point
corrected_command(arm, [10, 60, -70, -60, 0])   # pulses, commanded theta*, predicted error
```

## Adding an arm or a new mass model

Write a new file in `arms/` in the format of `docs/design.md` §2, for example from a SolidWorks Mass Properties
export with one coordinate system per DH frame at the home pose. Then run
`python -m gravbacklash arms/<file>.json results/<name>`. The format test checks every file in `arms/`.

## Rebuilding the arm in CAD

`cad/sir_pinch_a_lot_revB_placements.json` places every part of Sir Pinch-a-lot Rev B at the home pose: one
4x4 transform per part instance (237, screws and nuts included) from the part's STL coordinates to DH frame 0,
in mm, plus the DH frames 1–5 and the mass overrides. A CAD script can insert each source STL with its
transform. To check the placements against the arm file, with the source model's STL files in a folder:

```
python cad\check_placements.py C:\path\to\stl_folder
```

Links 1–4 pass; link 5 differs by 0.28 mm in center of mass (see `docs/design.md` §5).

## Credit

Masses and centers of mass are derived from Addison Sears-Collins' 6-DOF robotic arm CAD model (2020,
automaticaddison.com). That model states no license, so its geometry is not included here.

Copyright (c) 2026, Tico Hannan. BSD-3-Clause, see `LICENSE`.

## A new arm file from a CAD mass export

A **mass export** (`docs/design.md` §2.1) lists each link's mass, center of mass and inertia about the center
of mass in its own DH frame at the home pose, in g, mm and g·mm². The SolidWorks route writes one from Mass
Properties with one coordinate system per DH frame; `cad/mass_export.py` writes the same thing offline from the
placements and the source STL files, which gives the values a CAD rebuild should reproduce:

```
python cad\mass_export.py C:\path\to\stl_folder results\stl_export.json
```

Turn an export into an arm file (`dh`, `calibration` and `backlash` are copied from the base arm file), run it,
and compare it with the reference link by link and flip by flip:

```
python cad\arm_from_export.py <export.json> arms\rot3u_sir_pinch_a_lot_revB_sw.json
python -m gravbacklash arms\rot3u_sir_pinch_a_lot_revB_sw.json results\sw
python cad\compare_arms.py arms\rot3u_sir_pinch_a_lot_revB.json arms\rot3u_sir_pinch_a_lot_revB_sw.json results\reference\summary.json results\sw\summary.json
```

`compare_arms.py` flags a center of mass more than 3 mm away and a flip point more than 2° away. The offline
export from the STL files differs from the reference arm file only on link 5 (0.28 mm, see `docs/design.md`
§5) and moves no flip point by more than 0.1°.

