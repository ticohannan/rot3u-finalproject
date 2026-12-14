# checker_s40 (rev 1.1) build report

Built with kit 0.17.3 from `specs/checker_s40.json` as written (one `revolve`, one `revolve_cut`). Part left open in SolidWorks for review.

## Requirements

| # | Requirement | Met | How / value |
|---|---|---|---|
| 1 | Envelope Ø25 × 22.13, volume 5,659.463 mm³ | met | SolidWorks bbox 25 × 25 × 22.13; volume 5,659.463 mm³ (request 5,659.463) |
| 2 | Grip band Ø25, z 0 to 12, chamfers CB 0.4 / CT 0.5 | met | `body` stations; step 1 volume 7,309.331 = preview |
| 3 | Shoulder at z 12, Ø21.0 to Ø24.0 | met | `body` stations |
| 4 | 40° cone, Ø21 to flat tip Ø4 at z 22.13 | met | `body` stations; SLOPE = 0.8391 (equation) |
| 5 | Socket: mouth Ø22.0, roof z 10.63, Ø4.16 | met | `socket` cut; MOUTH_D, SOCK_H, ROOF_D, SLOPE are equations; step 2 volume 5,659.463 = preview |
| 6 | Stacking fit | met (by construction) | Pitch HC = 12; gap at cone base CLR 0.5; tip clearance VCLR 0.5; not a separate assembly test |
| 7 | Wall checks ≥ 0.8 | met | rim 1.1 at mouth; roof 1.37 below shoulder (request numbers, same geometry) |
| 8 | Plate of 2 pieces | met | `checker_s40_plate2.3mf`, below |

## Build checks
- Steps 2/2 match build123d to 0.001 mm³; sketches `body` and `socket` fully defined; position checks 6/6 and 2/2.
- Flex test: 9/9 free params ok (4 derived skipped). Equation health: no bad equations, no drift, What's Wrong 0.
- Print file `checker_s40.3mf` (−Z down, z0 min): 25.00 × 25.00 × 22.13 mm, mesh 5,653.471 mm³ (−0.11 % vs CAD, mesh tessellation), bed contact 79.80 mm², checks ok.
- Plate: 2 objects read back, 5,653.471 mm³ each; envelope 60.0 × 25.0 × 22.1 mm (x 98.0..158.0, y 115.5..140.5) inside 256 × 256 × 260; gap 10.00 mm (want ≥ 10); all checks ok. The request's offline expectation was 5,657.8 mm³ per object (offline preview mesh); the SolidWorks STL mesh is 0.08 % lower. Open it in Bambu Studio, apply `kit 0.20 functional` (no supports), slice, send through Bambu cloud. Not yet done.

## Assumptions
- The spec had no `release` block; I added the request's Release block to `specs/checker_s40.json` (units, material, title block, fab, `after_build`) so the material, description and print steps could read it. Geometry is untouched.
- Material: PLA is not in SolidWorks' libraries and no `material_map` stand-in was given, so no material is assigned (SolidWorks mass uses the default 1000 kg/m³ density and is not meaningful). Mass by volume × 1.24 g/cm³: 7.02 g (CAD 5,659.463 mm³), 7.01 g (print mesh).
- Description property set: `STACKABLE CHECKER S40`. Part number and revision unset (defaulted).
- `base_plane` front (spec Z = SolidWorks Z = piece axis), per the request; the print orientation uses −Z down.

## Open questions
Request open questions 1 to 5 are unchanged and non-blocking (finger room on the board, colors, sanding test, leave-open default, base plane). New: should a `material_map` stand-in be set for PLA?

## Drawing review
No drawing requested.
