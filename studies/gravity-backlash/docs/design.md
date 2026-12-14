# Design: Gravity torque and backlash-flip study (DD-GRAV)

**Version:** 0.3.1
**Status:** IMPLEMENTED: tested on Linux (Python 3.12); not yet run on WinPython; backlash, stiffness and
the friction band are placeholders until measured. NOT YET RUN ON HARDWARE
**Updated:** 2026-11-15
**Applies to:** `studies/gravity-backlash` (package `gravbacklash` 0.1.0), arm file format `gravbacklash-arm 1`

Each servo joint of a ROT3U arm has a gear gap of about a degree, and gravity decides which side of the gap the
joint rests on. This study predicts, for any pose, which face is loaded on each joint, where along a path
it flips, and how far the joint sags. That lets the pulse calibration be corrected ahead of time
(feedforward) without extra sensors. It starts from per-link masses and centers of mass taken from a CAD model
of the arm.

The folder is self-contained (no imports from the rest of the repository, relative paths only), so it can be
moved out with `git subtree split -P studies/gravity-backlash`.

## 1. Requirements

| ID | Requirement |
| --- | --- |
| GB-1 | One JSON **arm file** per physical arm (`arms/*.json`, format below) holds the DH table, the pulse calibration, the per-link mass, center of mass and inertia in each DH frame, and the backlash parameters. Files without the format tag are refused |
| GB-2 | Forward kinematics follows `docs/robots/rot3u.md`: Spong DH, theta_4 = theta4* + 90°, angles in theta* degrees as `ik_demo` takes them |
| GB-3 | `gravity_torque(q)` returns Spong's g(q) = −Σ J_v,ci^T m_i g0 for joints 1–5 in N·m: the torque each servo must supply to hold the pose. It agrees with the gradient of the potential energy and with hand calculations at the home pose and at [45, 45, −90, −90, −90] |
| GB-4 | A payload mass can be added at any point of frame 5 (default: the grasp point). Soft limits in degrees come from the pulse limits |
| GB-5 | Backlash model: e = θ_actual − θ_cmd = −face·b/2 − τ/k. face = sign(τ) while abs(τ) ≥ band, and the last face is kept inside the band |
| GB-6 | Feedforward for one pose: command θ_d − e(θ_d), returned as θ* and as pulses |
| GB-7 | Front / elbow-up IK identical to `ik_demo` branch 0, including the joint-limit check |
| GB-8 | Flip analysis: torque along an `ik_demo` pick and place, the wrist torque against approach angle for both roll choices, shoulder and elbow load-face maps over the soft-limit box, and the two flip-test sweeps of the measurement plan (C1, C2), with the lowest point of each |
| GB-9 | `python -m gravbacklash [arm file] [out dir]` writes the figures and `summary.json` (package version, SHA-256 of the arm file with its line endings read as LF, the key numbers). `results/reference/` holds the run behind the published numbers |
| GB-10 | Runs on WinPython 3.12 with numpy and matplotlib wheels only (no compiler) |
| GB-11 | `cad/<arm>_placements.json` (format `gravbacklash-placements 1`, mm) lists every part instance behind an arm file: source STL name as in the source model, instance id, link (0 = base, 1–5), and a 4x4 rigid transform (rotation, no mirror) from the STL's own coordinates to DH frame 0 at the home pose (all theta* = 0); plus the DH frames 1–5 at home, densities, mass overrides and point masses. No geometry is stored. `cad/check_placements.py <STL folder>` rebuilds each link's mass and center of mass in its DH frame from it and compares with the arm file: pass within 0.1 g and 0.1 mm per link |
| GB-12 | A **mass export** (format `gravbacklash-massexport 1`, §2.1) holds, for links 1–5, the mass, the center of mass and the inertia about the center of mass in that link's DH frame at the home pose. `cad/mass_export.py <STL folder> <out>` writes one offline from the placements file and the source STL files; the SolidWorks route (sw-parts) writes one from Mass Properties. `cad/arm_from_export.py <export> <arm file>` turns an export into an arm file, copying `dh`, `calibration` and `backlash` from a base arm file; it refuses an export with the wrong format, missing links or an inertia that is not symmetric and positive definite or breaks the triangle inequality. `cad/compare_arms.py` compares two arm files link by link (mass, center of mass) and two `summary.json` files (flip points, home torques) and flags a center-of-mass difference over 3 mm or a flip-point difference over 2° |

## 2. Arm file format (`gravbacklash-arm 1`)

Units: kg, m, kg·m², degrees, N·m, µs. Any tool that writes this format can feed the study, including a CAD
mass export or a SolidWorks Mass Properties export.

| Key | Content |
| --- | --- |
| `format` | `"gravbacklash-arm 1"` |
| `arm`, `rev`, `wrist_camera` | Which physical arm and build revision |
| `gravity_frame0` | Gravity vector in frame 0, `[0, 0, -9.81]` |
| `dh` | `alpha_deg`, `r`, `d`, `theta_offset_deg`: five entries each, joints 1–5 (r_i = the book's a_i) |
| `calibration` | `US0`, `USPD`, `MIN_US`, `MAX_US` for channels 0–4: us = US0 + USPD·θ*. Copy from the arm's `robot_config.h` |
| `backlash` | `b_deg` (full dead band), `k_nm_per_deg` (stiffness), `band_nm` (abs(τ) below which gravity does not move the joint), `status` (say "PLACEHOLDER" until measured) |
| `links[]` | One entry per link 1–5: `mass`; `com_in_frame` = center of mass **in that link's DH frame**; `inertia_about_com` = 3×3, about the center of mass, axes parallel to the DH frame; `parts`; `confidence` |
| `excluded` | What the masses leave out (cable, leads, base) |
| `source_geometry`, `method` | Where the geometry came from and how the masses were obtained |

**Link membership rule.** Link i holds every part that moves with joint i and not with joint i+1. The servo
that drives joint i+1 is usually bolted to link i, so it belongs to link i.

**Frame rule for a CAD export.** Report each link's center of mass and inertia in a coordinate system placed
at DH frame i at the **home pose** (all θ* = 0): origin o_i, axes x_i, y_i, z_i as in `docs/robots/rot3u.md`.
A SolidWorks export does this with one Coordinate System per link and Mass Properties "relative to" it.

### 2.1 Mass export format (`gravbacklash-massexport 1`)

Units: g, mm, g·mm². The values a CAD tool reports, before conversion to the arm file's SI units.

| Key | Content |
| --- | --- |
| `format` | `"gravbacklash-massexport 1"` |
| `arm`, `rev` | As in the arm file |
| `units` | `{"mass": "g", "length": "mm", "inertia": "g*mm^2"}` |
| `source`, `method` | Which tool and version produced the numbers, and how (materials, overrides, point masses) |
| `links[]` | Links 1–5: `link`, `mass_g`, `com_mm` (in that link's DH frame at home), `inertia_about_com_gmm2` (3×3, about the center of mass, axes parallel to the DH frame), `parts` (list of strings); optional `checks` (free-form, e.g. a second method's values) |
| `excluded` | What the masses leave out |

`arm_from_export.py` writes `method` and `source` into the arm file and records the export's SHA-256 under
`mass_export`, with line endings read as LF so a Windows and a Linux checkout give the same hash.

## 3. Units and sign conventions

τ_i > 0 means the servo pushes toward +θ_i and gravity pulls toward −θ_i, so the joint rests on its low-θ face. In
pulse terms, multiply by sign(USPD): the elbow and wrist pitch have negative USPD. Joint 1 (vertical axis)
never carries gravity torque.

## 4. Tests

`python tests/run_tests.py`

| Requirement | Test |
| --- | --- |
| GB-1 | `test_model::test_arm_file_format`, `test_model::test_arm_file_rejects_wrong_format` |
| GB-2 | `test_model::test_forward_kinematics_matches_dh_document` |
| GB-3 | `test_model::test_hand_calculation_home`, `test_hand_calculation_worked_pose`, `test_jacobian_equals_potential_gradient`, `test_base_joint_carries_no_gravity_torque` |
| GB-4 | `test_model::test_payload_adds_its_own_torque`, `test_model::test_limits_from_calibration` |
| GB-5 | `test_flips::test_error_sign_and_hysteresis` |
| GB-6 | `test_flips::test_corrected_command_cancels_the_error` |
| GB-7 | `test_flips::test_ik_round_trip` |
| GB-8 | `test_flips::test_pick_and_place_does_not_flip`, `test_wrist_flip_at_straight_down`, `test_flip_test_sweeps` |
| GB-9 | run by CI: `python -m gravbacklash arms/rot3u_sir_pinch_a_lot_revB.json results/latest` |
| GB-10 | dependencies in `pyproject.toml`: numpy, matplotlib only |
| GB-11 | `test_placements::test_placements_format`, `test_placements_frames_match_arm_file`, `test_placements_part_counts_match_arm_file`; with the STL files: `test_placements_stl::test_rebuild_matches_arm_file` (runs when `GRAVBACKLASH_STL_DIR` is set) and `python cad/check_placements.py <STL folder>` |
| GB-12 | `test_mass_export::test_tetra_inertia_of_a_box`, `test_arm_from_export_round_trip`, `test_arm_from_export_refuses_bad_exports`, `test_compare_flags`, `test_hash_ignores_line_endings`; with the STL files: `test_placements_stl::test_export_matches_arm_file` |

## 5. Not covered yet

- **Link 5 center of mass differs from the placements by 0.28 mm** (mass agrees to 0.001 g). The arm file took
  each finger's center of mass as its bounding-box center; the placements use the finger STL's own center of
  mass, 3.5 mm closer to the roll horn. `check_placements.py` therefore reports link 5 as FAIL. Links 1–4 pass
  (0.006–0.046 mm). Updating the arm file to the placement values moves link 5's center of mass 0.28 mm toward
  the wrist (gravity torque change below 0.4 mN·m) and needs a new reference run.

- The camera measurement of b, k and the band (`docs/method.md` §5); the arm file holds placeholders.
- Hooking `corrected_command()` into `ik_demo` or the Python host. `ik_demo` has its own simpler gravity model
  (`MASS_*_G`, `TOOL_COM_MM`, `BAL_BAND_GMM` in `robot_config.h`). Comparing it with this one and changing
  the firmware needs a DD-IK change first.
- Dynamics (inertia terms). The inertias are stored for later; only gravity is used.
- Arm B (Don Pinzas): no arm file yet.
