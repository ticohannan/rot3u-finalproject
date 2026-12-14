# Servos: the models on the arms and the replacements on hand

**Version:** 1.2
**Status:** ACTIVE
**Updated:** 2026-12-09
**Changes in 1.2:** the DS3235 servos keep holding when their pulses stop: "limp" (`OFF`) frees only the MG996R joints (section 4).
**Changes in 1.1:** what the two 35 kg servos on hand have printed on them (photographed 2026-12-08): the blue one is labelled DS3235SG and has no voltage on it; the red one is labelled DS3235MG and has 4.8 to 6.8 V on it.
**Applies to:** Sir Pinch-a-lot (ROT3U arm A, Rev B); any ROT3U-type arm built with standard-size servos

Figures for the servo models this project uses, so a joint's servo can be chosen and its numbers in
`robot_config.h` set without going back to the sellers' pages. For the two 35 kg servos on hand, the first row is what
is printed on the servos themselves (photographed 2026-12-08); the rest is copied from the listings they
were bought from (read 2026-12-08). None of it has been measured here.

## 1. The three models

| | MG996R | Blue case, labelled DS3235SG | Red case, labelled DS3235MG |
| --- | --- | --- | --- |
| Printed on the servo | | top: "DS3235SG Coreless Digital Servo"; side: "35Kg WATERPROOF DSSERVO Coreless Digital Servo"; **no voltage** | top: "DS3235MG Digital Servo"; side: "35Kg Dc4.8~6.8v DSSERVO DIGITAL SERVO" |
| Listing it was bought from | | "DS3235 - 35KG Coreless Digital Servo (180°)" | HiRCgo, "DSSERVO DS3235SG Servo DC4.8-6.8V" |
| Where | all six joints of both arms as built | 2 on hand, not fitted | 2 on hand, not fitted |
| Operating voltage | 4.8 to 7.2 V | 5 to 7.4 V by its listing; not printed on the servo (see below) | **4.8 to 6.8 V**, printed on the case and in the listing |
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

The MG996R column is the commonly published datasheet. An empty cell means the listing does not say. Below the first two rows, the blue column is its listing's figures.

**The blue servo's rating is not certain.** Its listing says 5 to 7.4 V and 29 kg·cm at 5 V. Its label,
"DS3235SG Coreless", is also the name DSSERVO uses for its blue coreless model rated 5 to 8.4 V (23 kg·cm
at 5 V, 30 at 7.4 V, 35 at 8.4 V; stall current 2.2 A at 5 V), and nothing on the servo says which it is.
Either rating takes this bench's 5.6 V, and either gives about three times the shoulder's need (section 2).

**The red servo's name.** Its case says DS3235**MG**; its listing calls it DS3235SG. The voltage printed on
the case (4.8 to 6.8 V) matches the listing, so the listing's figures are used for it.

## 2. At this bench's 5.6 V

Interpolated in a straight line between the listed voltages; not measured.

| | MG996R | Blue, DS3235SG (by its listing / by the 5 to 8.4 V rating) | Red, DS3235MG |
| --- | --- | --- | --- |
| Stall torque | about 10.5 kg·cm | about 31 / 25 kg·cm | about 36 kg·cm |
| Stall current | about 2.3 A | about 2.0 A / over 2.2 A | about 3.4 A |
| Against the shoulder's 8.1 kg·cm with the arm level | 1.3 times | 3.8 / 3.1 times | 4.4 times |

The shoulder's 8.1 kg·cm (0.79 N·m) is the gravity torque with the arm stretched out level, from the
mass model in `studies/gravity-backlash`. A servo held near its stall torque heats up and can let go:
on 2026-12-08 Sir Pinch-a-lot's shoulder MG996R, hot after about 50 minutes of holding stretched poses,
dropped the arm onto the table three times (`studies/arm-precision/docs/observations.md`).

The supply (5.6 V, 20 A) covers either replacement at stall on several joints at once.

## 3. What a swap changes in `robot_config.h`

- **US0 (the pulse at 0°):** the horn goes onto whichever tooth is nearest, and one tooth is 14.4°, so
  the zero can move by up to about 7° (about 80 µs).
- **USPD (µs per degree):** 180° over 500 to 2500 µs is 11.11 µs per degree by the listing. The MG996R
  joints measured 10.6 to 11.0. Measure it; do not take the listing's figure
  (`bringup/stages/04-pulse-to-angle.md`).
- **MIN and MAX:** found again by stepping out slowly (`bringup/stages/03-first-motion-limits.md`).
- **Direction:** check on the bench, before the horn goes on, that a rising pulse turns the new servo
  the same way as the old one.
- **Height:** by the listings the cases are 2.4 mm (red) and 4.4 mm (blue) shorter than the MG996R's. Compare
  the tab-to-spline height of the old servo with the new one and shim with M3 washers if the horn
  would sit lower in the bracket.

## 4. Sources

- Labels on the two 35 kg servos: Tico's photographs, 2026-12-08.
- Blue (DS3235SG on its label): the seller's listing, "DS3235 - 35KG Coreless Digital Servo (180°)", pack of 2 with
  25-tooth arms, read 2026-12-08.
- Red (DS3235MG on its label): the HiRCgo listing, "DSSERVO DS3235SG Servo DC4.8-6.8V", read 2026-12-08.
- Blue DS3235SG rated 5 to 8.4 V: DSSERVO's figures as given by aifitlab (DS3235SG product page).
- MG996R: published datasheet values.

## 4. Going limp: the DS3235 servos keep holding

`OFF` (the servo bridge's limp, the tester's `OFF` and `!`) sets the PCA9685 channel to full off, so the
servo gets no pulses. An MG996R (analog) then stops driving its motor and the joint can be moved by hand.
The DS3235MG (shoulder) and DS3235SG (elbow) on Sir Pinch-a-lot are digital servos that keep driving to the
last position they were given when the pulses stop: on 2026-12-09 "limp" freed the base, wrist and
gripper and left the shoulder and elbow stiff (Tico). No pulse the board can send makes them let go;
only taking their power away does.

- To move the arm by hand: hold it, send limp, then switch off the 5.6 V servo supply.
- The arm does not drop at the shoulder and elbow when limp is sent; the wrist and gripper still do.
- A switch in the servo supply line that the host can turn off is the fix in hardware (not built).
