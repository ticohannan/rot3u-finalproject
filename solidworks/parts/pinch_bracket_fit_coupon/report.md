# pinch_bracket_fit_coupon: report, rev 1 (kit 0.17.2)

Fit coupon for `pinch_bracket_frame`: five PCA9685 press-fit pins Ø2.50-2.90, one Mega
standoff with its M3 pilot, one M3 clearance hole. Built from
`specs/pinch_bracket_fit_coupon.json` (request rev 1, Release block as `release`), MMGS,
**Front base plane** (spec (x, y, z) = SW (X, Y, Z)): base on the bed, SW +Z up, origin at the
base's lower-left corner, bottom face Z = 0. **All must-have requirements met.**
Deliverables: `pinch_bracket_fit_coupon.3mf` (print orientation) + `_print.json`, `.step`,
`.SLDPRT`, spec, `preview.png`. No drawing.

## Requirements

| # | Requirement | Met | How / value |
|---|---|---|---|
| 1 | Envelope X 0..62, Y 0..14, Z 0..10.9 | yes | SolidWorks bbox X 0..62.000, Y 0..14.000, Z 0..10.900 |
| 2 | `Base` X 0..62, Y 0..14, Z 0..3 (`T` 3.0) | yes | 2,604.000 mm³ |
| 3 | Pin row: 5 × Ø5 standoffs Z 3..8 at Y 7, X 6..42 (pitch 9); pins Z 8..10.9, Ø2.50 / 2.60 / 2.70 / 2.80 / 2.90 from X 6, 0.6 × 45° tip chamfer | yes | standoffs = feature `Pins` (+490.874), pins = `PinTips` (+83.248), chamfer `PinChamfer` (−6.503, all five tip edges, `PIN_CH`); smallest pin at X 6, Ø2.90 at X 42 next to the Mega standoff |
| 4 | `MegaStandoff` Ø6.5, Z 3..8 at (51, 7); Ø2.7 pilot Z 0..8 | yes | +165.915; pilot `MegaPilot` through all (−45.804); wall around the pilot 1.90 |
| 5 | `M3Hole` Ø3.6 through the base at (58, 7) | yes | −30.536 |
| 6 | Volume 3,261.194 mm³, one solid | yes | build123d **3,261.194**, SolidWorks **3,261.194**; every step matched |
| 7 | 3MF + print JSON, every check ok, extents 62 × 14 × 10.9; STEP | yes | `print_export.py` (SW −Z down, z0 min): **62.00 × 14.00 × 10.90**, mesh 3,260.360 mm³ (−0.03 % vs SolidWorks, tessellation), bed contact **852.12 mm²** (= 62 × 14 − Ø2.7 − Ø3.6 holes), checks ok; STEP exported from SolidWorks |

Nice-to-have:
- **Diameter labels (raised text):** skipped; partspec has no text feature. Order from X = 6:
  2.50, 2.60, 2.70, 2.80, 2.90 (Ø2.90 is the one beside the big standoff).
- Material: this seat's libraries have no PLA, nothing assigned; mass from volume ×
  1.24 g/cm³ = **4.04 g**.

## Assumptions
- Requirement 3 names one feature `Pins`; partspec needs two extrudes (Ø5 standoffs, then the
  five different pins), so `Pins` = the standoffs and `PinTips` = the pins.
- Positions are Global Variables too (`PIN_X0` 6, `PIN_PITCH` 9, `ROW_Y` 7, `MEGA_X` 51,
  `M3_X` 58, `BASE_L` 62, `BASE_W` 14), in addition to the requested `PIN1_D`..`PIN5_D`,
  `MEGA_PILOT`, `M3_CLR`; also `T`, `SO_H`, `PCA_SO_D`, `MEGA_SO_D`, `PIN_L`, `PIN_CH`.
- Description `PINCH BRACKET FIT COUPON` (set_description.py). Part number, revision unset.

## Build checks
- Steps (build123d = SolidWorks): Base 2,604.000; Pins 3,094.874; MegaStandoff 3,260.789;
  PinTips 3,344.037; PinChamfer 3,337.534; MegaPilot 3,291.730; M3Hole 3,261.194.
- Sketches all fully defined. `flex_test` ok for all 20 params. `equation_health` clean
  (0 bad, 0 drifted, What's Wrong 0).
- Sign change: every position is positive (origin at the corner); the flex test's automatic
  sign-change cases (e.g. `ROW_Y` −7) were skipped because build123d gives no single solid
  there, which is expected: they aren't real values for this part.

## Print
X2D left head, PLA, `kit 0.20 functional`, no supports, compensation none. Base on the bed,
every feature vertical, no overhangs or bridges. Report back: which pin holds, whether the
M3 × 8 taps the pilot by hand, whether an M3 passes the Ø3.6 hole (they set `PIN_D`,
`MEGA_PILOT`, `M3_CLR` on the frame and clip).

## Open questions
None.
