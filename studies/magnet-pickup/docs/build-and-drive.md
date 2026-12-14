# What to build, how to wire it, how to test it

**Status:** a proposal from the calculations in this study. The sketch below is NOT YET COMPILED and NOT
YET RUN ON HARDWARE; `servo_bridge` 0.5 has the same switch (`MAG`).

## 1. Configurations, in order of confidence

| # | Magnet | Screw in each checker | One checker | King by the top screw | Notes |
| --- | --- | --- | --- | --- | --- |
| A | 5 V holding magnet P20/15 (20 x 15 mm, 22.7 g, 0.25 A at 5.6 V) | M3x10 grub, top flush with the tip (tip flat widened to 4.2 mm) | 0.83 N nominal, 0.36 N low: 4.9 x the heaviest piece in the low case | No (2 mm between screws) | Grub screws are usually hardened: add one layer of tape on the pole so the piece lets go |
| B | the same | M2x10 grub (fits the S40 tip as it is) | 0.63 N nominal, 0.28 N low: 3.7 x | No | Same tape advice. Smallest change to the piece |
| C | the same | M3x8 pan head, zinc-plated (tip flat 5.6 mm, 0.6 mm lower) | 0.56 N nominal, 0.24 N low: 3.3 x | No (1.6 mm between screws) | Soft steel: lets go without tape. Widest target for the magnet. Costs 0.8 mm of stacking capture |
| D | the same | 12 mm of M3 steel from tip to socket roof, ends within 0.1 mm of the next piece's screw | as A or C | Yes on paper: lower piece 3-5 x its weight at 0.1 mm, under 1 x at 0.5 mm | The length has to be set per piece (section 3). Test before designing around it |
| E | 10 x 10 mm holding magnet, 6 V version (about 5 g, 0.31 A) | M3x8 pan head | 1.8 N nominal, 0.34 N low: 4.5 x | as D, weaker | Light, but 1.7 W in 5 g: on for seconds only. Its real strength is the least certain |
| F | coil and core from a 5 V relay, frame kept (about 7 g, 80 mA) | M3x10 grub | 0.06-0.39 N depending on how much the frame helps | No | Free and light; may lift a light piece. Try it on the bench first |
| - | earbud or speaker voice coil | any | No: about a thousand times too little | No | Not enough copper to carry the current |

Configuration A or B is the place to start. The Grove electromagnet module is the same P20/15 size with
its own switch on a small board (5 V, 0.4 A, one logic input), which removes the MOSFET from the list.

Do not use stainless screws (A2, A4): a magnet barely holds them. A plain zinc-plated machine screw is
the softest and releases best.

## 2. The pick-up head

* Hang the magnet pole-down under the closed jaws, on its two lead wires plus a thread, or better in a
  short printed sleeve that lets it slide 5-10 mm up and down but not sideways. The slack takes up the
  arm's height error: lower until the magnet rests on the tip, switch on, lift.
* A free tether swings: 5-11 mm at the end of a move, several seconds to settle (estimated). With a
  tether, set the piece down on the board (or on the piece below) before switching off, and wait for it
  to stop before lowering onto a stack.
* The magnet reaches under 1 mm (the pull equals the weight at 0.4-0.8 mm with M2 and M3 grub screws),
  so it must come down onto the tip; it will not fetch a piece from a distance. Sideways, the pole has
  to land on the screw: the center pole is 8 mm across on the P20/15 and 4 mm on the 10 mm magnet,
  against an arm placement error of several millimeters. A printed cone around the pole, matching the
  checker's 40 degree cone, would guide it the way one checker guides the next.
* Heat: at 5.6 V the P20/15 rises about 15 K if it is on a fifth of the time and about 70 K if left on;
  the 10 mm magnet about 60 K and 300 K. PLA softens near 55-60 C. Switch on only while carrying.

## 3. Checkers

* S40 with a 1.7 mm hole (M2) or 2.6 mm hole (M3) down the axis from the tip, to be tapped by the screw
  itself. Print one, check that the screw sits flush, and that two pieces still seat on the shoulder.
* The solid plastic on the axis is 11.5 mm; a screw longer than that comes out through the socket roof.
* For a king lifted by its top screw (configuration D) the steel must run to within about 0.1 mm of the
  screw of the piece below, that is 11.9-12.0 mm from the tip. One way to make that adjustable: a
  through-hole, a short pan head screw from the top and a grub screw from the socket side, butted
  together, the grub screw turned until it just touches the piece below. If it stands proud, the upper
  piece rides on the screw instead of the shoulder and rocks. Moving a king as two single pieces avoids
  all of this.

## 4. Wiring

The driver board, with schematic, perfboard layout, DigiKey parts list and a multimeter check before
power: [`../driver/README.md`](../driver/README.md). In short:

```
 V+ (5.6 V) ---+--------------+
               |              |
            magnet         D1 1N4007, stripe toward V+
               |              |
               +--------------+
               |
             drain
 PWM --R1 220--+-- gate   Q1 IRLB3813PBF (logic-level N-MOSFET)
               |         source
             R2 100 k      |
               |           |
 GND ----------+-----------+
```

* A spare channel's three pins give everything: PWM (the switch signal), V+ (5.6 V) and GND. The PWM
  pin itself cannot power the coil: the PCA9685 sources 10 mA and sinks 25 mA; the coils draw 80-400 mA.
* Use the channel fully on or fully off. All channels run at the 50 Hz servo frequency, and a coil with
  a time constant of 1-3 ms follows 50 Hz pulses completely, so a partial duty would let the piece go
  20 ms at a time.
* The 100 k resistor keeps the magnet off while the PCA9685 is unpowered. After power-up every PCA9685
  output is off until told otherwise. A channel left on stays on through an Arduino reset as long as the
  firmware adopts the running board instead of reconfiguring it, so the piece is not dropped when the
  serial port is opened.
* The diode is required: without it the MOSFET takes the coil's stored energy (up to 2 mJ) at every
  switch-off. A plain diode lets the pull collapse in under 3 ms.
* A ready-made "MOSFET trigger" board does the same job; so does one channel of a mechanical relay
  board (keep the diode across the magnet). The small blue solid-state relay boards (G3MB-202P) are for
  AC loads and will not switch a DC coil off.
* An Arduino pin works as well as a PCA9685 channel (same circuit, pin instead of PWM), but then the
  magnet drops its piece on every reset.

## 5. Test sketch

For the arm itself, `servo_bridge` 0.6 (`studies/arm-precision/firmware/servo_bridge`) switches the same channel with `MAG 1` / `MAG 0`, alongside the servos, and limits the magnet's heat: at most 60 s on, and no more than 50 % on in the long run (the magnet got hot to the touch after a few minutes on, Tico 2026-12-12). The sketch below is for the bench on its own and has no such limit: switch the magnet off between tries.

Switches channel 6 from the Serial Monitor (115200 baud): `1` on, `0` off. It writes single registers,
so it works whether or not another sketch has configured the board, and it leaves the servo channels
alone.

```cpp
// magnet_test - switch an electromagnet on a spare PCA9685 channel, fully on or fully off.
// Copyright (c) 2026, Tico Hannan. BSD-3-Clause.  NOT YET COMPILED, NOT YET RUN ON HARDWARE.
#include <Wire.h>

const uint8_t PCA_ADDR  = 0x40;
const uint8_t MAGNET_CH = 6;            // first free channel after the six servos
const uint8_t REG_MODE1 = 0x00;
const uint8_t REG_LED0  = 0x06;         // LED0_ON_L; four registers per channel

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int readReg(uint8_t reg) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return -1;
  Wire.requestFrom((int)PCA_ADDR, 1);
  return Wire.available() ? Wire.read() : -1;
}

void magnet(bool on) {
  uint8_t base = REG_LED0 + 4 * MAGNET_CH;
  writeReg(base + 3, 0x10);               // LEDn_OFF_H bit 4: full off (wins while both are set)
  writeReg(base + 0, 0x00);
  writeReg(base + 2, 0x00);
  writeReg(base + 1, on ? 0x10 : 0x00);   // LEDn_ON_H bit 4: full on
  if (on) writeReg(base + 3, 0x00);       // release full off last, so there is no partial pulse
  Serial.println(on ? F("magnet ON") : F("magnet OFF"));
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  int mode1 = readReg(REG_MODE1);
  if (mode1 < 0) { Serial.println(F("no PCA9685 at 0x40")); return; }
  if (mode1 & 0x10) writeReg(REG_MODE1, mode1 & ~0x10);   // wake the chip if it is asleep
  magnet(false);
  Serial.println(F("1 = on, 0 = off"));
}

void loop() {
  if (!Serial.available()) return;
  char ch = Serial.read();
  if (ch == '1') magnet(true);
  if (ch == '0') magnet(false);
}
```

## 6. Bench tests that replace the estimates

1. **Coil:** measure the resistance with a multimeter and the body with calipers; put them in the
   constraints file.
2. **Pull:** stand a checker with its screw on a kitchen scale, tare, lower the energized magnet onto the
   tip and lift slowly; the most negative reading is the holding force. Or stack coins on the checker
   until it drops. Compare with the tables: this fixes the ampere-turns.
3. **Margin:** the piece should carry three times its own weight. Repeat with the supply turned down to
   5.0 V.
4. **Release:** switch off twenty times; the piece must drop every time. If it hangs, add tape to the
   pole and repeat tests 2 and 3.
5. **Heat:** leave the magnet on for five minutes and feel it; then run a 10 s on, 40 s off cycle for
   ten minutes.
6. **Swing:** carry a piece through a normal move and time how long it takes to hang still.
7. **King:** two pieces with full-length steel; lift by the top; shake gently.
