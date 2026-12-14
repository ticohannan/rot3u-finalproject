# elp_camera_bracket_20: report, rev 1 (kit 0.17.3 + c21f919)

elp_camera_bracket rev 1.4 with the camera plate leaning forward by Global Variable `TILT`
(nominal 20°, lens axis 20° below +X toward the jaw tips), board 2 mm further up the plate
(`LZ` 23). Built from `specs/elp_camera_bracket_20.json` as written (request rev 1, Release block
as `release`), MMGS, Top base plane, in the request's frame. Six native steps from partspec, then
`scripts/elp20_tilted.py` (Mode 2) for the three tilted features; the script ran unchanged on
SolidWorks.
**All must-have requirements met, at `TILT` 15, 20 and 25.**
Deliverables: `elp_camera_bracket_20.3mf` + `_print.json` (20°), `elp_camera_bracket_20_t15.3mf` /
`_t15_print.json`, `elp_camera_bracket_20_t25.3mf` / `_t25_print.json`, `.step` (20°), `.SLDPRT`
(saved at 20°), spec, `preview.png`. No drawing.

## Requirements

| # | Requirement | Met | How / value |
|---|---|---|---|
| 1 | Envelope X −9..31.622, Y 0..38.972, Z ±17.6; every downward face at Y = 0; bed contact 520.55 | yes | SolidWorks bbox X −9.000..31.622, Y 0.000..38.972, Z −17.600..17.600; 3MF z min 0 (nothing below the bed); bed contact **520.57 mm²** (`print_export.py`) |
| 2 | `Tab` polygon (−9, 0), (14.704, 0), (15.796, 3), (−9, 3), Z −3.4..+9; front end in the plate front-face plane | yes | 902.099 mm³ (request 902.099); front vertices `XF` and `XF + T·SIN_T/COS_T`, sketch fully defined |
| 3 | `Holes` 2 × Ø3.4 at (X, Z) = (±5, 0) | yes | −54.475 mm³ (step 4,288.468) |
| 4 | `Plate` 2.4 thick at `TILT`, corners (12.15, 0), (14.704, 0), (28.590, 38.152), (26.335, 38.972); Z ±17.6 | yes | +3,371.776 mm³ (step 4,273.875); bbox after `Ledge` X max 28.590, Y max 38.972 (= native preview) |
| 5 | `CableSlot` Z ±10.75, u 13.0 to past the top, plate only | yes | −1,424.160 mm³ (= 27.6 × 2.4 × 21.5); window bottom Y 12.216 front / 13.037 back face (offline) |
| 6 | `Gusset` (6.242, 3), (13.242, 3), (15.636, 9.578), Z +6..+9 | yes | +69.067 mm³ (step 4,342.943); apex Y 9.578 |
| 7 | `Bosses` 4 × Ø5, n 0..3.6, at (u, Z) = (8.925 / 37.075, ±14.075); margins | yes | Mode 2, **+282.743 mm³** (step 3,676.219); sketch fully defined; boss to ledge top 2.500, plate top 1.025, plate side 1.025, **window 0.825 (minimum)** |
| 8 | `CamHoles` 4 × Ø2.6, n −2.4..4.98, not reaching the ledge | yes | Mode 2, **−127.423 mm³** (step 3,548.796) |
| 8a | `NutPockets` 4.3 AF × 1.8, flats parallel to Z; margins | yes | Mode 2, **−77.065 mm³** (step 3,471.731); lower flats u 6.775..11.075 (1.925 below the window), upper 34.925..39.225 (1.375 below the top), corners Z ±11.592..±16.558 (window 0.842, plate edge 1.042, gusset 2.592); lowest pocket point Y 7.187 |
| 8b | `Ledge` (14.704, 0), (16.046, 3.688), (20.726, 1.985), (20.004, 0), Z ±17.6; top u 3.925 | yes | +529.168 mm³ (native part **3,393.476**); front top edge **Y 1.985**, Y 3.688 at the plate; board lower edge carried n 3.6..4.98 |
| 9 | Camera position and aim (reported) | yes | from the model (offline, `elp20_checks.py`): board-front hole-pattern centre (27.438, 19.841), board centre (27.412, 19.771), lens front centre **(42.624, 14.314)**, lens lowest (39.802, 6.562), board lowest point **Y 1.917**, upper edge (33.911, 37.625); lens axis (0.93969, −0.34202, 0) |
| 10 | Handedness, positions, `sw` MATCH at nominal, `TILT` 15 / 25, `LZ` 21.5 / 25 | yes | `elp20_checks.py sw`: **MATCH** (volume 3,471.731, centre of mass (15.088, 9.842, 0.800), box all = build123d; centre of mass +Z puts tab and gusset on +Z, plate, bosses and ledge at +X; min Y 0). `sw TILT=15` **MATCH** 3,500.479; `sw TILT=25` **MATCH** 3,440.693; `sw LZ=21.5` **MATCH** 3,082.067; `sw LZ=25` **MATCH** 3,991.283; each restored to the nominal part (MATCH), equations clean |
| 11 | Global Variables as listed, Mode 2 features linked | yes | all of the table present with the listed values and equations (`TILT` = 20mm, `SIN_T` Taylor polynomial, `COS_T` = sqr(1 − `SIN_T`^2)); Mode 2 dimensions are equations of `LZ`, `HP_Y`, `HP_Z`, `SIN_T`, `XF`, `PT`, `BOSS_D`, `BOSS_L`, `CAM_HOLE`, `NUT_AF`, `NUT_D`, `LEDGE_H`; the `TILT` / `LZ` rebuilds move them (req. 10) |
| 12 | Volumes: native 3,393.476, final 3,471.731; every step | yes | SolidWorks = build123d = request at every step: 902.099, 4,273.875, 4,342.943, 4,288.468, 2,864.308, 3,393.476, 3,676.219, 3,548.796, **3,471.731** |
| 13 | The three tilts | yes | SolidWorks: 15° **3,500.479**, box X −9..28.355, Y 0..39.838; 20° 3,471.731, X −9..31.622, Y 0..38.972; 25° **3,440.693**, X −9..34.786, Y 0..37.810 (all = request); bed contact 513.06 / 520.57 / 530.76 (request 513.04 / 520.55 / 530.73) |
| 14 | Print files at 15, 25, then 20; checks ok; STEP at 20 | yes | three 3MFs, 3,060 triangles each, `ok: true`, mesh volume −0.005 % of SolidWorks, X2D left head envelope ok: 15° 37.4 × 35.2 × 39.8, 20° 40.6 × 35.2 × 39.0, 25° 43.8 × 35.2 × 37.8 (x = SW X, z = SW Y); part saved at `TILT` 20; STEP exported from SolidWorks at 20° |

Nice-to-have:
- **Material:** SolidWorks' libraries have no PLA (`assign_material.py`: closest PVAL, PMMA); no
  stand-in picked. Mass from volume × 1.24 g/cm³: **4.30 g** at 20° (4.34 g at 15°, 4.27 g at 25°).
- R1 fillet and 0.5 chamfer: skipped, as asked.
- **Clearance check:** done offline (below).
- **Gripper clearance:** not checked here (CAD estimate in the request).

## Mating parts and clearances

From `scripts/elp20_checks.py offline` at 20° (build123d, reference solids in plate coordinates);
every value equals the request's:

| Against | Expected | Measured |
|---|---|---|
| Servo body (tab inboard edge / plate back face bottom edge) | 1.000 / 2.105 | 1.000 / 2.105 |
| Servo ear | 0 (contact on Y = 0) | 0.000, overlap 0 |
| Board | 0 (seated) | 0.000, overlap 0 |
| USB connector | 0.590 to the +Z window edge; 11.89 from the servo | 0.590; 11.887 (box X 20.741..31.181, Y 30.328..37.960) |
| Lens holder 18.6 sq *(est.)* | 4.537 | 4.537 |
| Lens-holder screw heads *(est.)* | 2.100 | 2.100 |
| Camera washers / socket heads | 1.580 / 1.880 | 1.580 / 1.880 |
| Ear washers Ø7 | 0 (on the tab top) | 0.000 |

- **Camera screws M2 × 8:** stack 7.880; tip 0.120 behind the back face, 0.320 past the nut; lower
  tips (15.389, 9.249), **5.344 in front of the servo front face**. M2 × 6 too short (tip n −0.52,
  short of the nut); M2 × 12 not used.
- **Screwdriver, +X ear screw:** largest round tool around the axis Ø16.2 at Y 6, Ø21.5 at Y 10,
  Ø33.1 at Y 15, Ø42.0 at Y 30; about 7 mm of shaft below the handle is enough, **10 asked for**.
- **Overhangs:** downward faces steeper than 45° above the bed: 17.9 mm² at 20° from straight down
  and 45.1 mm² each at 23° and 39° (the nut-pocket roofs, boss and hole undersides the request
  lists); no supports.

## Assumptions

- Spec built exactly as committed; nothing changed. The Mode 2 script ran unchanged.
- `TILT` is a Global Variable written `20mm` whose number is the angle in degrees (request req. 11);
  it works only in MMGS document units, which the part has.
- Description `ELP CAMERA BRACKET 20` from the Release block; part number and revision unset
  (defaulted, as rev 1.4).
- `after_build.leave_open: part`: the part is left open in SolidWorks for review (Open question 4).

## Build checks

- **Native steps:** 6/6 match build123d; every sketch fully defined (Mode 2 sketches too).
- **Flex test:** all 32 literal params pass the +5 % nudge (`TILT` at 21, `LZ` at 24.15 included).
  Sign-change cases: 8 ok (`T`, `PITCH`, `SERVO_FRONT`, `GAP`, `GUS`, `LZ`, `PCB_T`, `BOSS_L`),
  5 skipped because build123d rejects every candidate (impossible parts: `PT`, `TAB_IN_GAP`,
  `SLOT_D`, `HP_Y`, `HOLE_EDGE`). One fails:
  **`PL_ABOVE` = −63.6**, which puts the plate top 40.6 below the bed (the plate turned upside
  down): SolidWorks is short exactly the `Ledge` volume (4,194.3 vs 4,723.5 mm³). That value is not
  a valid part (the ledge then stands only on the tab's front edge), so it is not a defect in the
  usable range; `TILT` and `LZ` at the requested values all match.
- **Equation health:** no bad equations, no drifted dimensions, What's Wrong 0, at every value tried.
- **Kit fix during the build:** the first build stopped with a bare `math domain error` after the
  part was saved: the flex test's sign-change step asked for `TILT` ≈ 393°, where
  `sqrt(1 − SIN_T²)` is undefined. Fixed in the kit (c21f919: such values are skipped); that
  unchecked first part was discarded and the part rebuilt from scratch.

## Open questions

1. **Tilt value:** 20 nominal; 15 and 25 printed as variants; pick on the arm with the jaws open and
   closed.
2. **`LZ` 23 instead of 21:** rerun `reach_check.py` with the camera position in req. 9.
3. **Fingers vs board:** CAD estimate only; confirm on the arm.
4. **`after_build.leave_open`:** `part` assumed; the part is open in SolidWorks.
5. **Lens lateral offset:** lens at Z = 0; true finger midline unmeasured.
6. **Boss underside droop:** if the board rocks on the boss faces, shave 0.2 off the end faces or add
   a `TILT`-matched chin under each boss.
7. **Part number and revision:** unset.
