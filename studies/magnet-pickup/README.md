# Magnet pick-up study

Can Sir Pinch-a-lot (ROT3U arm) pick up a stackable checker with a small electromagnet instead of the
gripper jaws? The checker (S40 from [`studies/stackable-pieces`](../stackable-pieces)) gets a steel screw
in its tip; a small electromagnet hangs under the gripper and is switched from the Arduino. This study
works out what the checker weighs, how much pull each kind of coil gives on each kind of screw, whether
a stack of two (a king) can be lifted by its top screw, what a tether does, how hot the magnet gets, and
how to drive it.

Everything is computed from a **constraints file** (`constraints/checkers_magnet.json`). Change it and
rerun to redo the study for another piece, screw, magnet or supply voltage.

**Status:** computed only. Tested on a PC (Linux, Python 3.13); **not yet run on WinPython**; **no magnet
has been built or measured**. The inner dimensions of the bought magnets and of the relay coil are
estimates (marked ESTIMATE in the constraints file); the bench tests in
[`docs/build-and-drive.md`](docs/build-and-drive.md) are what settle them.

## Results in short (reference run, 2026-11-16)

Supply 5.6 V. Pull is with the magnet's pole sitting on the screw. "Low" uses fewer ampere-turns (a
sparser winding, or the number that reproduces the seller's holding force) and a supply sagging to 5.0 V.

| Question | Answer |
| --- | --- |
| Weight of one checker with its screw | 2.9 g (2 walls, 15 % infill) to 7.6 g (solid); 4.9 g for 3 walls and 30 %. Weight 28-75 mN; a king is twice that |
| Pull asked for | 3 x the heaviest piece: 0.22 N for one checker, 0.45 N for a king |
| Earbud or speaker voice coil | **No.** An earbud coil survives about 6 ampere-turns and pulls 0.01-0.06 mN; a small speaker coil about 17 ampere-turns and 0.02-0.09 mN. That is roughly a thousand times too little. On the 5.6 V rail they would burn out within seconds and still pull under 1.5 mN. Slipped over an iron pin or bolt they reach 0.3-2.6 mN: still 30-200 times short |
| Coil and core cut from a 5 V relay (70 ohm, 80 mA) | Core alone: 22-56 mN, below the weight of most pieces. With its iron frame kept, between that and 160-390 mN (the upper figure treats the frame as a full shell). May lift a light piece; test before relying on it |
| 10 x 10 mm holding magnet, 6 V version (about 5 g) | 0.5-1.8 N nominal, 0.09-0.34 N low. Meets 3 x only with an M3 pan head. Draws 0.31 A and 1.7 W: about 8 K warmer per 10 s pick, so short on-times only |
| 20 x 15 mm holding magnet, 5 V (P20/15, 22.7 g) | 0.28-0.83 N nominal, 0.12-0.36 N low. Meets 3 x in the low case with M2x10 grub, M3x10 grub and M3x8 pan. 0.25 A, 1.4 W, about 15 K rise at 20 % on-time. **The safe choice** |
| Screw | Longer and thicker is better. M2x10 grub and M2x8 pan fit the S40 tip as it is. M3 grub needs the tip flat 0.2 mm wider; M3 pan needs it 5.6 mm wide and 0.6 mm lower, which costs 0.8 mm of stacking capture. Use zinc-plated carbon steel (not stainless, which a magnet barely holds) |
| King lifted by the top screw | Only if the two screws nearly touch. With P20/15 and M3 screws the lower piece gets 3-5 x its weight at a 0.1 mm gap, under 1 x at 0.5 mm, 0.1 x at 2 mm. So the steel must run the full 12 mm from tip to tip. Otherwise move a king as two pieces, or grip it |
| Release | Soft zinc-plated screws: left-over pull under 0.3 mN, the piece drops. Hardened grub screws: up to 9-16 mN (a third to a half of the lightest piece's weight); one layer of tape on the pole cuts that to 3-5 mN |
| Tether | Pull on the hold rises only 3-10 % from swing. But on a 10-20 mm tether the piece swings 5-11 mm at the end of a move and takes 4-8 s to settle under 1 mm (estimated arm acceleration and damping), which is as large as the stack's capture range. Touch down before switching off, or use a short sliding plunger instead of a free tether |
| Drive | A spare PCA9685 channel cannot power the coil (10 mA source, 25 mA sink) but can switch a logic-level MOSFET, fully on or fully off only. A diode across the coil is enough (under 2 mJ stored, lets go in under 3 ms). AC solid-state relays do not switch DC |

Full tables: [`results/reference/report.md`](results/reference/report.md). What to buy and build, wiring
and a test sketch: [`docs/build-and-drive.md`](docs/build-and-drive.md). How it is calculated and what it
leaves out: [`docs/method.md`](docs/method.md).

| Folder | What it holds |
| --- | --- |
| `constraints/` | `checkers_magnet.json`: supply, checker, screws, magnets, tether, each value with a note |
| `magpick/` | Python package: parts and coils, the field solver, tether / heating / switching models, the study, the report |
| `notebooks/` | Jupyter notebooks 01-03 that walk through the study |
| `results/reference/` | The full run behind the table above: `results.json`, `report.md`, two figures |
| `driver/` | The magnet driver board: schematic, perfboard layout, DigiKey parts list, multimeter checks before power, first power-up (`driver/README.md`) |
| `docs/` | `design.md` (requirements DD-MAG MP-1 to MP-11 and their tests), `method.md`, `build-and-drive.md` |
| `tests/` | `python tests/run_tests.py` |

## Install (Windows, WinPython 3.12)

Everything installs from wheels (numpy, scipy, matplotlib, pandas); no Visual C++ build tools are needed,
and WinPython already has all four.

1. Get the repository (or update it):
   ```
   git clone https://github.com/ticohannan/rot3u-robots.git
   ```
   or, in an existing copy, `git pull`.
2. Open the **WinPython Command Prompt** and go to the folder:
   ```
   cd rot3u-robots\studies\magnet-pickup
   ```
3. Optional (the notebooks and the commands below also work without it, run from this folder):
   ```
   pip install -e .
   ```

## Check that it works (about 10 seconds)

```
python tests/run_tests.py
```

## Notebooks

```
jupyter lab
```
Open `notebooks/01_weight_and_coils.ipynb` and work through 01 to 03. The first cell of each has
`QUICK = True` (coarse grid, a subset of cases; all three run in about a minute) and the few values most
worth changing. The notebooks are generated from `notebooks/_build_notebooks.py`; edit that file and run
it (`python notebooks/_build_notebooks.py --run`) to change them.

| Notebook | Covers |
| --- | --- |
| 01 | Checker weight, which screws fit the tip, ampere-turns and heating of each coil, why a voice coil cannot work |
| 02 | Checks of the field solver, field pictures, holding force, pull against gap, sensitivity to the screw steel, stack of two, release |
| 03 | Tether swing, heating over a game, switching the coil |

## Rerun the study (about 5 minutes)

```
python -m magpick run constraints/checkers_magnet.json --out results/my_run
python -m magpick compare results/my_run/results.json results/reference/results.json
```
Add `--quick` for the coarse grid (about 2 minutes; forces 2-5 % lower).

## Your own magnet or screw

Add an entry under `magnets` in the constraints file (copy the nearest one): the winding's inner and
outer radius and length, its resistance from a multimeter, the core and shell sizes from calipers, the
mass from a scale. Add screws under `screws.candidates`. Then rerun.

## Hand it to someone

```
python make_zip.py
```
writes `magnet-pickup-<version>.zip`. The recipient follows **Check that it works** and **Notebooks**.

## License

Author: Tico Hannan. BSD-3-Clause, see `LICENSE`.
