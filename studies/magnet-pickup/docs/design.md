# DD-MAG: magnet pick-up of stackable checkers

**Version:** 0.1.0
**Status:** PROPOSED. Code written and tested on a PC; NOT YET RUN ON WinPython; no hardware built or measured
**Updated:** 2026-11-16
**Applies to:** `studies/magnet-pickup` (`magpick` 0.1.0)

## 1. Purpose

Decide whether a small electromagnet hung under Sir Pinch-a-lot's gripper can pick up a stackable
checker by a steel screw in its tip, which magnet and screw to use, whether a king (two stacked) can be
lifted by its top screw, and how to switch the magnet from the Arduino. The numbers feed the final
project (a checkers-playing arm) and the piece design in `studies/stackable-pieces`.

## 2. Requirements

| ID | Requirement |
| --- | --- |
| MP-1 | Mass of one printed piece from its profile: outer shell of a given wall thickness printed solid, the inside at an infill fraction, plus a screw less the plastic it replaces. Range over the walls and infills in the constraints |
| MP-2 | Screws: M2, M2.5, M3; headless (grub) or pan head; mass; the tip flat each needs, how far a pan head must sit below the tip to clear the socket of the piece above, the stacking capture that costs, and the longest screw the piece holds |
| MP-3 | Coils: turns from resistance and copper area when not known; current, power and ampere-turns at the supply; heating rate of the bare copper; the current a bare coil carries for long. Ampere-turns for a given window depend on power only |
| MP-4 | Field solver for bodies of revolution: flux function on a graded tensor grid through every material edge, finite volumes, sparse direct solve |
| MP-5 | Iron saturation: reluctivity as a function of flux density, iterated through the field strength so that saturated cells do not oscillate; reports whether it converged |
| MP-6 | Force on a body from the Maxwell stress on a closed cylinder in air around it; refuses a surface that touches iron |
| MP-7 | Holding force for every magnet and screw at the contact gap and with a shim, for nominal and low ampere-turns; margin against the heaviest and the design piece; pull against gap and reach; stack of two against the gap between the screws; left-over pull from a magnetized screw |
| MP-8 | Tether: pendulum under a gripper that ramps up, cruises and ramps down; swing left at the stop and time to fall under 1 mm, worst case over move lengths; pull along the tether as a multiple of the weight; tip-off acceleration for a rigid mount |
| MP-9 | Heating: one thermal mass in still air; rise when left on, at a duty cycle, and per pick |
| MP-10 | Switching: inductance from the field solution, current rise and decay with a clamp, time for the pull to fall below the weight, stored energy |
| MP-11 | One command runs everything from a constraints file and writes `results.json`, `report.md` and figures; a second compares two runs. Notebooks cover the same steps with a quick setting |

## 3. Constraints file

`constraints/checkers_magnet.json`. Keys starting with `_` are notes. `supply` (volts, sagged volts);
`checker` (S40 shoulder-family parameters, density, walls, infill, design print, minimum wall, socket
clearance); `requirement` (safety factor, contact gap, shim gap); `tether` (length, centre of mass below
it, arm speed and accelerations, damping); `magnets` (per magnet: winding `r_in`, `r_out`, `length`,
`resistance_ohm`, and either `turns` + `wire_d` or `fill`; `coil_z0`; `core_d`, `core_len`; optional pole
shoe, back plate and shell; mass; rated volts; note); `catalog` (sellers' holding force); `screws`
(candidates, permeability, coercivity by steel); `analysis` (gaps, fill range).

Scene frame for the field solver: z = 0 at the pole face, magnet above, checker below; the top of the
upper screw at z = -gap; the lower screw's top one stack pitch below that.

## 4. Tests

`python tests/run_tests.py` (23 tests, about 10 s).

| Requirement | Test |
| --- | --- |
| MP-1 | `test_parts::test_s40_volume_and_height`, `test_mass_range_is_plausible` |
| MP-2 | `test_parts::test_screw_masses`, `test_tip_fit_rules` |
| MP-3 | `test_parts::test_ampere_turns_depend_on_power_not_wire_gauge`, `test_voice_coil_cannot_take_the_supply` |
| MP-4 | `test_fem::test_air_coil_axis_field_matches_closed_form`, `test_closed_magnet_force_is_below_the_ideal_circuit_and_near_it` |
| MP-5 | `test_fem::test_saturation_iteration_converges_to_the_same_force`, `test_force_grows_with_ampere_turns_squared_when_unsaturated` |
| MP-6 | `test_fem::test_maxwell_stress_force_matches_energy_method`, `test_force_box_must_run_through_air` |
| MP-7 | `test_study::test_quick_grid_reproduces_reference_within_8_percent`, `test_conclusions_of_the_reference_run`, `test_king_needs_the_screws_almost_touching`, `test_stack_force_quick`, `test_soft_screw_lets_go_hard_screw_may_not` |
| MP-8 | `test_dynamics::test_pendulum_under_constant_acceleration`, `test_swing_stays_small_load`, `test_peel` |
| MP-9 | `test_dynamics::test_thermal_steady_state` |
| MP-10 | `test_dynamics::test_release_time_and_decay` |
| MP-11 | `test_study::test_report_and_compare` |

## 5. Not covered

Sideways offset between magnet and screw (the solver is axisymmetric); the relay's one-sided frame (only
bounded: no frame, full shell); hysteresis (the release figure is an upper estimate); eddy currents;
the checker's own motion when the magnet approaches; firmware. A magnet command in `ik_demo` would be a
separate change, starting from `docs/design/ik_demo.md`.
