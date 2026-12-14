# Method: gravity torque, flips and the measurement plan

**Updated:** 2026-11-15. Arm: Sir Pinch-a-lot (ROT3U arm A), Rev B, wrist camera fitted.

## 1. Mass model

Per-link masses and centers of mass in the DH frames, from the STL meshes of Addison Sears-Collins' public
6-DOF arm CAD model (2020, automaticaddison.com). No license is stated for that model, so no geometry is
kept here, only the derived numbers with credit.

| Link | Contents | Mass (g) | COM x, y, z in its DH frame (mm) |
| --- | --- | --- | --- |
| 1 | yoke U-bracket, shoulder bracket, shoulder servo, base horn | 86.6 | 13.4, −9.8, 1.4 |
| 2 | two U-brackets back to back, shoulder and elbow horns | 44.4 | −53.3, −0.6, 2.2 |
| 3 | elbow bracket, L bracket, elbow servo, forearm U-bracket, wrist-pitch horn | 97.0 | −71.7, −1.8, 1.7 |
| 4 | pitch servo and bracket, roll servo and bracket | 132.8 | −4.9, −5.1, 19.9 |
| 5 | roll horn, gripper plates and linkage, gripper servo, camera, pads | 122.0 | 12.2, −13.0, −70.9 |

- **Mass basis:** brackets, horns and gripper plates are volume × 2.70 g/cm³. Screws, nuts and bearings are volume × 7.85 g/cm³; their counts match the drawing's bill of materials. The MG996R uses a weighed 55.26 g. The camera, board and bracket weigh 15.6 g (a similar unit was weighed). The rubber pads are estimated at 2 × 2 g.
- **Wrist stack:** Arm A's wrist bracket stack was rebuilt from its hole patterns and caliper readings. The roll bracket's base plate is bolted to the pitch bracket's side wall with 4 bolts, which gives r4 = 0.5 mm.
- **Checks:** d5 = 169.2 mm against the measured 170, and r2 and r3 match within 1 mm.
- **Left out:** the camera USB cable (about 21 g, drapes to the table, pose-dependent) and the servo leads beyond each servo body.

Sanity checks that need no disassembly:

- Total arm mass by model: 677 g, of which the base is 194 g. Weigh the arm to compare.
- Outer arm balance (links 3–5, 352 g): with the servos unpowered and the wrist straight, it should balance 119 mm from the elbow axis.

## 2. Hand checks

All pitch axes are horizontal and perpendicular to the arm's plane. So τ_j = 9.81 · Σ m_i · (horizontal lever
of COM_i from axis j), summed over the links outboard of joint j.

**Home pose (all θ* = 0).** COM x positions in frame 0: link 2 at 50.67 mm, link 3 at 129.26, link 4 at 220.89, link 5 at 300.13.

- τ2 = 9.81 (0.04437·0.05067 + 0.09701·0.12926 + 0.13285·0.22089 + 0.12201·0.30013) = 9.81 · 0.080752 = **0.7922 N·m**
- τ3 (levers measured from x = 104 mm) = 9.81 (0.09701·0.02526 + 0.13285·0.11689 + 0.12201·0.19613) = **0.4111**
- τ4 (levers measured from x = 201 mm) = 9.81 (0.13285·0.01989 + 0.12201·0.09913) = **0.1446**
- τ5: the axis is z4 = +x0, so the lever is the sideways offset of COM5 (y = +13.03 mm): 9.81 · 0.12201 · 0.01303 = **0.0156**

**Worked pose [45, 45, −90, −90, −90].** Radial distances ρ in the arm plane: o2 at 73.54 mm, o3 at 142.13, o5 at 21.92.

COM ρ for each link:
- Link 2: 0.7071 (50.67 + 0.65) = 36.29 mm.
- Link 3: 73.54 + 0.7071 (25.26 − 1.82) = 90.11.
- Link 4 (x4 points at −45°, z4 at −135°): 142.13 + 0.7071 (−4.85 − 19.89) = 124.64.
- Link 5: θ5 = −90 makes y5 = x4, so 21.92 + 0.7071 (−13.03) − 0.7071 (−70.87) = 62.82.

Torques:
- τ2 = 9.81 (0.04437·0.03629 + 0.09701·0.09011 + 0.13285·0.12464 + 0.12201·0.06282) = **0.3392**
- τ3 = 9.81 (0.09701·0.01657 + 0.13285·0.05110 − 0.12201·0.01072) = **0.0695**
- τ4 = 9.81 (−0.13285·0.01749 − 0.12201·0.07931) = **−0.1177**
- τ5: ẑ × z4 = −0.7071 e⊥, and the out-of-plane COM5 offset is +12.16 mm (x5 = −y4 = −z3). So τ5 = −0.7071 · 9.81 · 0.12201 · 0.01216 = **−0.0103**

Both poses are outside the soft limits (θ2* ≥ 11.4°, θ4* ≥ −85.5°, roll 0–180°). They check the model only.
The code also agrees with the numerical gradient of the potential energy to within 1e−10 N·m at random poses.

## 3. Where the flips are

| Joint | Flips when | Reference pick and place |
| --- | --- | --- |
| 2 shoulder | the arm leans back: θ2* ≈ 113° at θ3* −30°, θ4* −45° (generally θ2* > about 101°) | 0.13–0.57 N·m, no flip |
| 3 elbow | the forearm is near vertical: θ2*+θ3* ≈ ±92° (approach −90°) to ±107° (approach −60°); 123° at approach 0° | 0.29–0.33 N·m, no flip |
| 4 wrist pitch | depends **only** on φ = θ2*+θ3*+θ4* and the roll: **φ = −93.3° with roll A, −81.8° with roll B** | approach −75°: 0.045–0.08 N·m, no flip |
| 5 roll | lateral COM offset only, 0.004–0.008 N·m | inside any realistic band: history decides |

The reference pick and place is the Robot Demo 3 layout: block at paper [15, 0], tower at [5, 5], front/elbow-up,
roll A, and a 15 g block while carried (placeholder until weighed). Figures are in `results/reference/`.

What this means in practice:
1. On ordinary picks no pitch joint changes face. One correction per joint plus a sag term is enough there.
2. **Wrist pitch is the risky joint.** A straight-down approach leaves τ4 at about 0.01 N·m with roll A, inside
   the band. With roll B at −85° or −90° the wrist is flipped. Use an approach of −80° or shallower with roll A
   when accuracy matters, or always arrive at the wrist angle from the same side.
3. The base and the roll are never set by gravity. Give them a same-side approach rule: overshoot, then come back.

## 4. Backlash model

e_i = θ_actual − θ_cmd = −face_i · b_i/2 − τ_i/k_i, where face_i = sign(τ_i) outside the band and the last
face is kept inside it. The feedforward command is θ_d − e(θ_d). The arm file's b, k and band are
placeholders (1°, 0.3 N·m/°, 0.02 N·m), so predicted error sizes mean nothing yet. Only the signs and
flip positions are meaningful.

## 5. Measurement plan: b, k and the band with a camera

**Idea.** Sweep a joint slowly through its predicted flip. The measured angle error jumps by b_i where τ_i
changes sign. Away from the jump it changes in proportion to τ_i, with slope 1/k_i. One sweep per joint
gives b_i, k_i, the flip position (which checks the mass model) and, from up and down passes, the band.
A payload test checks k_i independently.

### Setup
1. **Side camera.** A fixed USB camera 0.6–0.8 m away, square to the arm plane, with the base turned so
   the plane faces it. Keep the arm in the middle third of the image to stay clear of lens distortion, and
   do not move the camera during a run. Angles are differences, so a small tilt only scales them.
2. **Markers.** Two 10 mm matte dots of one color on each link, as far apart as the link allows:
   - Upper arm: near the shoulder and elbow axes.
   - Forearm: near the elbow and wrist axes.
   - Gripper: on the palm plate, along the tool axis.
   - One dot on the fixed base, as a reference.
3. **Link angle.** Class Atan2(Δx, −Δy) = Python `atan2(-dy, dx)`; image y points down. The joint angle is the
   link angle minus the previous link angle. Average 30 frames per reading. With 100 mm between dots at about
   1.5 px/mm and 0.15 px of centroid noise, that is about 0.06° per link angle.
4. **Wrist camera as a cross-check.** Pointed at a fixed checkerboard or the table grid, it sees 25–30 px
   per degree of rotation. That is about 10× finer than the side camera, but it measures the sum of the pitch
   errors.
5. **Log per step:** time, pulses for channels 0–4, θ_cmd, sweep direction, marker centroids, link angles and
   the model's τ.
6. **No datum check needed first.** A constant calibration offset c_i is fitted along with b_i and k_i.
   Run with the camera cable in its normal drape and note how it hangs.

### Tests
| Joint | Test | Pose / path | Gives |
| --- | --- | --- | --- |
| 2 shoulder | **C1:** θ2* 60 → 150 → 60 at θ3* −30, θ4* −45, roll A. 2° steps, 1° steps within ±10° of the flip, 1 s settle, slow speed, three passes each way | lowest point 99 mm | b2, k2, band, flip (model: 112.6°) |
| 3 elbow | same C1 sweep, forearm markers | flip at θ2* 134.7°, 22° from joint 2's flip | b3, k3, band |
| 4 wrist pitch | **C2:** θ4* −1 → −85 → −1 at θ2* 70, θ3* −80, **roll B** (flip at −71.8°). Roll A flips at −83.3°, only 2° inside the limit | grasp point 24 mm above the table at the low end: clear the table or raise the paper | b4, k4, band |
| 2–4 stiffness | **Payload:** 0, 50, 100, 150 g (weighed) at the grasp point, at the ready pose and at a 250 mm reach | gaps stay closed | k from Δτ (model with the payload) / Δθ |
| 1 base | **Staircase** ±10° with a reversal; side camera above, or wrist camera on the grid | any | b1 only |
| 5 roll | **Staircase** ±10° with a reversal, gripper pointing down; the image rotation of a grid line is θ5 directly | any | b5 (k5 not needed) |

**Fit per joint:** e_meas = c_i − face·b_i/2 − τ_i/k_i by least squares, with face from the model sign and the
band hysteresis. Write b, k and the band into the arm file and set `status` to the date and method.
If the measured flip is more than about 5° from the prediction, the mass model is off; check the camera cable first.

The measured b includes the MG996R's electronic dead band (a few µs, about 0.3–0.5°), not only the gear gap.
That is what the feedforward needs.
