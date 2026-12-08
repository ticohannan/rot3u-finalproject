# Servos: the models on the arms and the replacements on hand

**Version:** 1.0
**Status:** ACTIVE
**Updated:** 2026-12-08
**Applies to:** Sir Pinch-a-lot (ROT3U arm A, Rev B); any ROT3U-type arm built with standard-size servos (25-tooth spline)

Figures for the servo models this project uses, so a joint's servo can be chosen and its numbers in
`robot_config.h` set without going back to the sellers' pages. The two DS3235 columns are copied from the
listings the servos were bought from (read 2026-12-08); they have not been measured here.

## 1. The three models

| | MG996R | DS3235, blue label ("35KG Coreless Digital Servo") | DS3235SG, red label ("35Kg DC4.8~6.8V") |
| --- | --- | --- | --- |
| Where | all six joints of both arms as built | 2 on hand, not fitted | 2 on hand, not fitted |
| Operating voltage | 4.8 to 7.2 V | **5 to 7.4 V** | **4.8 to 6.8 V** |
| Motor | brushed | coreless | brushed |
| Stall torque | 9.4 kg·cm at 4.8 V, 11 at 6 V | 29 kg·cm at 5 V, 32 at 6 V, 35 at 7.4 V | 33 kg·cm at 5 V, 42 at 6.8 V |
| Stall current | 2.5 A at 6 V | 1.9 A at 5 V, 2.1 at 6 V, 2.3 at 7.4 V | 3.1 A at 5 V, 3.9 at 6.8 V |
| Speed, no load | 0.17 s/60° at 4.8 V, 0.14 at 6 V | 0.13 s/60° at 5 V, 0.12 at 6 V, 0.11 at 7.4 V | 0.14 s/60° at 5 V, 0.12 at 6.8 V |
| Idle current | | 5 mA | 4 mA at 5 V, 5 mA at 6.8 V |
| Travel | about 180° | 180° | 180° for 500 to 2500 µs (90° for 1000 to 2000 µs) |
| Body, L × W × H | 40.7 × 19.7 × 42.9 mm | 40 × 20 × 38.5 mm | 40 × 20 × 40.5 mm |
| Height with the spline | | 42.5 mm | 45.5 mm |
| Bottom of the case to the underside of the mounting tabs | | 24.8 mm | 27.8 mm |
| Mounting tab thickness | | 3.1 mm | 3.1 mm |
| Mounting holes | | 49.5 mm apart along the body, 10 mm across | 49.5 mm apart along the body, 10 mm across |
| Length over the tabs | | 54.5 mm | 54.5 mm |
| Spline | 25 teeth | 25 teeth | 25 teeth |
| Gears, case | metal gears, plastic case | stainless steel gears, aluminium case | stainless steel gears, aluminium middle case |
| Weight | 55 g | 60 g | |
| Lead | | 45 cm | brown −, red +, orange signal; JR 3-pin, 2.54 mm |

The MG996R column is the commonly published datasheet. An empty cell means the listing does not say.

**Telling the two DS3235 apart.** The blue-labelled one bought here is the coreless **DS3235** for
**5 to 7.4 V**. DSSERVO also sells a blue-labelled DS3235SG for 5 to 8.4 V, which is weak at 5.6 V; that
is a different part and is not what is on hand. Go by the voltage range printed on the label, not by the
color. The drawing on the blue listing shows a label reading "DS3245sg" on the servo's top, which does
not match the listing's title; read the label on the servo itself before fitting it.

## 2. At this bench's 5.6 V

Interpolated in a straight line between the listed voltages; not measured.

| | MG996R | DS3235 (blue, coreless) | DS3235SG (red) |
| --- | --- | --- | --- |
| Stall torque | about 10.5 kg·cm | about 31 kg·cm | about 36 kg·cm |
| Stall current | about 2.3 A | about 2.0 A | about 3.4 A |
| Against the shoulder's 8.1 kg·cm with the arm level | 1.3 times | 3.8 times | 4.4 times |

The shoulder's 8.1 kg·cm (0.79 N·m) is the gravity torque with the arm stretched out level, from the
arm's mass model. A servo held near its stall torque heats up and can let go: on 2026-12-08
Sir Pinch-a-lot's shoulder MG996R, hot after about 50 minutes of holding stretched poses, dropped the
arm onto the table three times. If your arm's shoulder gets hot or sags at full reach, this is why.

The supply (5.6 V, 20 A) covers either replacement at stall on several joints at once.

## 3. What a swap changes in `robot_config.h`

- **US0 (the pulse at 0°):** the horn goes onto whichever tooth is nearest, and one tooth is 14.4°, so
  the zero can move by up to about 7° (about 80 µs).
- **USPD (µs per degree):** 180° over 500 to 2500 µs is 11.11 µs per degree by the listing. The MG996R
  joints measured 10.6 to 11.0. Measure it with `servo_tester`; do not take the
  listing's figure (`docs/joint-mapping.md`).
- **MIN and MAX:** found again by stepping out slowly (`docs/joint-mapping.md`).
- **Direction:** check on the bench, before the horn goes on, that a rising pulse turns the new servo
  the same way as the old one.
- **Height:** the DS3235 cases are 2.4 mm (red) and 4.4 mm (blue) shorter than the MG996R's. Compare
  the tab-to-spline height of the old servo with the new one and shim with M3 washers if the horn
  would sit lower in the bracket.

## 4. Sources

- DS3235 (blue): the seller's listing, "DS3235 - 35KG Coreless Digital Servo (180°)", pack of 2 with
  25-tooth arms, read 2026-12-08.
- DS3235SG (red): the HiRCgo listing, "DSSERVO DS3235SG Servo DC4.8-6.8V", read 2026-12-08.
- MG996R: published datasheet values.
