// robot_config.h - ONE PHYSICAL ROBOT (format: docs/design/config-format.md, CFG_FORMAT 1)
// Sir Pinch-a-lot: ROT3U 6-DOF arm A, Build Revision B (aluminium horns), MG996R servos; shoulder DS3235MG and elbow DS3235SG since 2026-12-08.
// Saved copy: configs/rot3u_sir_pinch_a_lot_revB/robot_config.h
// Copyright (c) 2026 Tico Hannan. BSD-3-Clause, see LICENSE.
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H
#include "RobotTypes.h"

#define ROBOT_NAME "Sir Pinch-a-lot (ROT3U arm A, Rev B)"
#define CAL_VALID  true            // false: solve and print only, the arm never moves
#define KIN_MODEL  KIN_ROT3U       // kinematic model: docs/robots/rot3u.md

// ---- servo driver (docs/design/servo-driver.md)
// #define SERVO_DRIVER_PINS       // servos on Arduino pins instead of a PCA9685
#define PCA_ADDR   0x40
#define SERVO_PIN_LIST {2, 3, 4, 5, 6, 7}   // used only with SERVO_DRIVER_PINS, one pin per channel 0..5

// ---- joints, in KINEMATIC order (base, shoulder, elbow, wrist pitch, wrist roll)
// Angle conventions: docs/robots/rot3u.md. Calibration 2026-10-11: base circle fit (3 grid points),
// shoulder 3 points, elbow 2 points, wrist 3 points after the 90 deg bracket move, roll 2 points;
// touch-test refit (6 points): base -2.9 deg, wrist +3.3 deg. Residual 1.7 mm rms, worst 3.1 mm.
// 2026-11-22: elbow slope from a chord check (jaw tip at 250 mm from the elbow axis, commanded 20 deg from
// level_view, chord 92 mm = 21.21 deg: the elbow turns 1.060 x what -11.587 us/deg said; the 10-11 fit had 2
// points). New slope -10.928 us/deg, US0 moved so the pulse at -90 deg is unchanged (1374.9 us). Was 332.1, -11.587.
// 2026-11-28: shoulder, elbow and wrist from a fit over 39 poses spread over the work area (arm-precision
// section 5, camera position held at its measured place on the gripper, 34.1 / -0.8 / -52.0 mm in frame 5):
// the 11-22 slopes with the fitted gains (shoulder +0.3 %, elbow +0.4 %, wrist +4.5 %) and zeros. Residual
// 5.7 mm rms, against 9.9 with the 11-27 values and 7.5 with the 11-22 values. The 11-27 sweeps (slopes 0.975,
// 0.933, 0.907 of 11-22) were measured over 16-24 deg about one pose and do not hold over the work area.
// Base from the 11-27 sweeps (1475.7 / 10.953; was 1475.6 / 10.901). History: 11-22 shoulder 408.8 / 10.625,
// elbow 391.1 / -10.928, wrist 519.5 / -11.111; 11-27 sweeps 393.2 / 10.895, 277.4 / -11.709, 446.3 / -12.246.
// LASH = half dead band (us) from the 11-27 sweeps. Link lengths as before.
// 2026-12-08: shoulder MG996R replaced by a DSSERVO DS3235MG (it let go when hot and dropped the arm on the
// table; docs/robots/servos.md). New horn seated on the tooth nearest the old 1386 us pose. Rough numbers by
// a phone level on the gripper at shoulder 909, 1386 and 1862 us (gripper at 30, 75 and 8 deg from level with
// the elbow and wrist as set): shoulder 50, 96 and 142 deg, so 391.0 / 10.360; the tips 14 cm above the mat at
// 591 us agree. Limits 580-2170 us (18-172 deg; the game uses 24-165): at 2286 us the upper arm comes within a
// few mm of the board mount behind the base. To be replaced by the sweep (arm-precision 4d) and the mat fit.
// LASH 8.00 is the MG996R's, not measured on the new servo. Was 432.2 / 10.593, 530-2470.
// 2026-12-08: elbow MG996R replaced by a DSSERVO DS3235SG coreless (blue case) for its smaller dead band
// (the MG996R's measured 24 us, about 2 deg). Phone level on the gripper with the shoulder at 1386 us and the
// wrist at 539: 44 deg up, 2 deg up and 34 deg down at elbow 900, 1330 and 1700 us, so 366.5 / -10.256 (the horn
// was first one tooth more folded: 185 / -10.78, and the far corner was out of reach). Limits 510-1900 us
// (-14 to -149 deg; the game uses down to about -144): folded at 1930-1940 us, with the shoulder at 1862, the
// wrist servo comes within 1-3 mm of the elbow servo. LASH 10.70 is the MG996R's. Was 350.1 / -10.884, 530-2020.
const JointCal JOINTS[] = {
  //  ch  type     US0      USPD    MIN   MAX   LASH  LOAD  name
  {  0, J_ROT, 1475.7,   10.953,  530, 2470,  8.90, 0, "base"     },
  {  1, J_ROT,  391.0,   10.360,  580, 2170,  8.00, 1, "shoulder" },
  {  2, J_ROT,  366.5,  -10.256,  510, 1900, 10.70, 1, "elbow"    },
  {  3, J_ROT,  539.4,  -10.633,  530, 1470,  8.50, 1, "wrist"    },  // brackets collide above 1500
  {  4, J_ROT,  500.0,   11.111,  500, 2500,  0.00, 0, "roll"     },  // 500/2500 = jaws sideways
};
const GripCal GRIP = { 5, 1150, 1580, 1124, 1920 };   // holds a 25 mm cube at 1570, releases at 1500

// ---- geometry of the ROT3U model, mm (measured by hand 2026-10-10, +/- 1 mm)
const float ARM_D1  = 113.0;       // base plate to shoulder axis
const float ARM_R2  = 104.0;       // shoulder axis to elbow axis
const float ARM_R3  = 97.0;        // elbow axis to wrist-pitch axis
const float ARM_TIP = 174.0;       // wrist-pitch axis to the jaw tips, along the tool
const float JAW_HALF_MM = 0.0;     // half the jaw height across the tool axis (not measured: 0)

// ---- via pose: shoulder, elbow, wrist angles (deg) of a tall, safe pose. A joint move that would hit
// the paper or a stack goes through it instead (base and roll turn while the arm is up there).
const float VIA_DEG[3] = {90.0, -30.0, -60.0};

// ---- mass model for the gravity side of the backlash (grams, rough is fine)
const float MASS_UPPER_G = 30.0;   // upper-arm link (bracket), at its midpoint
const float MASS_ELBOW_G = 60.0;   // elbow servo
const float MASS_FORE_G  = 30.0;   // forearm link, at its midpoint
const float MASS_WRIST_G = 120.0;  // wrist-pitch and roll servos
const float MASS_TOOL_G  = 80.0;   // gripper with its servo
const float TOOL_COM_MM  = 60.0;   // gripper centre of mass, from the wrist-pitch axis
const float BAL_BAND_GMM = 500.0;  // |gravity torque| below this (g*mm) = balanced: side from motion

#define LASH_COMP_DEFAULT false    // start with backlash compensation off (LASH ON to enable)

#endif
