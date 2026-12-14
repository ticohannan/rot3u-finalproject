# checker_s40_band: print plates and notes

Print plates for the `checker_s40` test pieces with a color band. No new geometry and no
SolidWorks build: the plates are made from `../checker_s40/checker_s40_spec.json` with build123d by
`checker_s40_band_plates.py` (spec origin; numbers in `plates.json`). The bands are set
in Bambu Studio with a height range modifier per piece.

![pieces](preview.png)

## Requirements

| # | Requirement | Met | How / value |
|---|---|---|---|
| 1 | Geometry = checker_s40 | met | build123d solid 5,659.463 mm³ (checker_s40 report: 5,659.463); print mesh 5,657.821 mm³ per piece (−0.03 %, tessellation) |
| 2 | Color bands by layer | met (slicer setting) | A, C: layers 51–60 (z 10.0–12.0); B: layers 56–60 (z 11.0–12.0); body color from layer 61; top layer 111. Band volume 961.1 mm³ (A, C), 481.2 mm³ (B) |
| 3 | Counts A × 2, B, C, D | met | 3 plates, 5 objects |

## Plates

| File | Objects | Envelope (mm) | Gap | Checks |
|---|---|---|---|---|
| `plate1_AAB.3mf` | A1, A2, B | 95.0 × 25.0 × 22.1 | 10.00 | ok |
| `plate2_C.3mf` | C | 25.0 × 25.0 × 22.1 | — | ok |
| `plate3_D.3mf` | D | 25.0 × 25.0 × 22.1 | — | ok |

Each object reads back at 5,657.821 mm³; all inside the 235.5 × 256 × 256 two-material
envelope.

## Printing in Bambu Studio

Filaments: **1 = red PLA, 2 = white PLA.**

### Plate 1 (A, A, B)
1. File > Import > Import 3MF/STL… > `plate1_AAB.3mf`. If asked, load geometry only.
2. Choose the X2D printer, preset `kit 0.20 functional`, supports off. In the layer settings,
   check: layer height 0.2, initial layer height 0.2, variable layer height off.
3. In the Filament panel, set two filaments: 1 PLA red, 2 PLA white.
4. In the object list, set filament 1 (red) on A1, A2 and B.
5. On **A1**: right-click > **Height range Modifier**. Set the range to **10.00 – 12.00** and
   its filament to **2**. Repeat for **A2**.
6. On **B**: right-click > **Height range Modifier**, range **11.00 – 12.00**, filament **2**.
7. Slice. In the preview, drag the layer slider and check:

   | Layer | A1, A2 | B |
   |---|---|---|
   | 50 | red | red |
   | 51 | white | red |
   | 55 | white | red |
   | 56 | white | white |
   | 60 | white | white |
   | 61 | red | red |

8. Send to the printer. In the send dialog, map filament 1 to the red AMS slot and 2 to the
   white slot.

### Plate 2 (C)
Same steps with `plate2_C.3mf`, but the body is **white** and the band **red**:
- Step 4: C on filament 2.
- Step 5: Height range Modifier **10.00 – 12.00** on filament **1**.
- Check: layer 50 white, layers 51–60 red, layer 61 white.

### Plate 3 (D)
Import `plate3_D.3mf` and set D on filament 2 (white). No modifier.

### Filament changes
The X2D has two nozzles. Bambu Studio's filament grouping usually puts red and white on
different nozzles; then each change is a nozzle switch with a short wipe on the prime tower
instead of an AMS purge. Keep the prime tower.

If both colors end up on one nozzle, each change is an AMS swap with a purge:

| Plate | Changes |
|---|---|
| 1 | about 6: one per layer on 51–55 (both colors on those layers), none at 56, one at 61 |
| 2 | 2 (layers 51 and 61) |
| 3 | 0 |

Putting C and D on one plate would need about 20 changes on a single nozzle (both colors on
every layer 51–60). That is why they are separate plates.

## Build checks
- Spec built offline (build123d): 2 steps, solid 5,659.463 mm³.
- Print frame: −Z down, z0 min; 25.00 × 25.00 × 22.13. Bed contact 79.8 mm² per piece (rim annulus).
- Plates: written and read back, envelope and gap checks ok.

## Assumptions
- Band edges follow the 0.2 mm layer grid with a 0.2 mm first layer (all band heights are
  multiples of 0.2, so the layer boundaries fall exactly on them). With other layer settings,
  rerun the script with `--layer` / `--first`.
- The height range modifier assigns a layer by its height inside the range; layers 51–60 are
  inside 10.0–12.0 and layers 50 and 61 are outside. The preview check in step 7 confirms
  this.
- Two-material prints use the right head's envelope (235.5 × 256 × 256).
- The plates are spec-origin files (BSD-3-Clause, Tico Hannan), not SolidWorks output.

## Open questions
Nozzle grouping and prime tower: slicer defaults. After printing, Tico photographs the pieces for the arm-precision tests.

