# Magnet driver board

A small perfboard that lets a spare PCA9685 channel switch the P20/15 electromagnet (Adafruit 3872) on
and off. It plugs into the channel with an ordinary servo extension cable; only the two magnet wires run
up the arm. The channel gives the switch signal (PWM), the 5.6 V servo rail (V+) and ground; a
logic-level MOSFET switches the magnet's ground side, and a diode across the magnet takes its stored
energy at switch-off.

**Status:** layout checked against the schematic on the PC (`python drawings.py --check`). The procedure in
section 5 is the check for a built board. The same board, with its test, is kept in
[`ticohannan/rot3u-robots`](https://github.com/ticohannan/rot3u-robots) under `studies/magnet-pickup/driver`.

![schematic](schematic.svg)

## 1. How it works

- **Q1** is fully on with 5 V on its gate and fully off with 0 V. Use the channel only fully on or fully off:
  all PCA9685 channels run at the 50 Hz servo frequency, and the magnet (L/R about 2.5 ms) follows 50 Hz
  pulses, so a partial duty would let the piece go 20 ms at a time. `servo_bridge` 0.5 in
  `ticohannan/rot3u-robots` (`studies/arm-precision/firmware/servo_bridge`) does this on channel 6 with
  `MAG 1` / `MAG 0` (the `servo_bridge` 0.3 in this repository's `firmware/` has no magnet command); the
  bench sketch in `studies/magnet-pickup/docs/build-and-drive.md` section 5 there does the same on its own.
- **R2** holds the gate low while the PCA9685 is unpowered or starting, so the magnet stays off.
- **R1** limits the current into the gate's capacitance at each switch. Adafruit PCA9685 boards already
  have 220 ohm in series on every PWM pin; with one of those, a wire link in place of R1 is fine.
- **D1** must be there. Without it, the magnet's stored energy (about 1.7 mJ at 0.25 A) goes into Q1 at
  every switch-off. With it, the pull collapses in under 3 ms.
- The PWM pin itself cannot drive the magnet: a PCA9685 output sources 10 mA and sinks 25 mA; the magnet
  draws about 0.25 A at 5.6 V.

## 2. Parts

DigiKey, prices and stock as of 2026-11-30. Two of each active part, so there is a spare.

| Ref | Qty | DigiKey part number | Part | Unit price |
| --- | --- | --- | --- | --- |
| magnet | 2 | 1528-2688-ND | Adafruit 3872, 5 V electromagnet P20/15: 20 x 15 mm, 22.7 g, 0.22 A at 5 V | $7.50 |
| Q1 | 2 | IRLB3813PBF-ND | Infineon IRLB3813PBF, 30 V logic-level N-MOSFET, TO-220, Vgs(th) 2.35 V max | $2.81 |
| D1 | 10 | 1N4007-TPMSCT-ND | MCC 1N4007-TP, 1000 V 1 A, DO-41 | $0.22 (10 for $1.36) |
| R2 | 10 | CF14JT100KCT-ND | Stackpole CF14JT100K, 100 k 5 % 1/4 W | $0.10 (10 for $0.23) |
| R1 | 10 | CF14JT220RCT-ND | Stackpole CF14JT220R, 220 ohm 5 % 1/4 W | $0.10 (10 for $0.26) |

From the parts bin: 0.1 in perfboard (7 x 10 holes is enough), a 3-pin male header (J1), a 2-pin header or
nothing (J2), bare wire, a female-to-female 3-wire servo extension, and two thin wires (26-30 AWG) for the
magnet. At 0.25 A, 1.2 m of 28 AWG (out and back) loses about 0.07 V.

Substitutes: any logic-level N-MOSFET rated at Vgs = 4.5 V (IRLZ44N, IRL540N, FQP30N06L; the IRLB8721
used in earlier notes is obsolete). Any 1N400x, 1N4148 or 1N5817/5819 for D1; 10 k to 100 k for R2. Not
2N7000 or BS170 (about 1 V drop at this current), and not the small blue solid-state relay boards
(G3MB-202P: AC loads only, they do not switch a DC coil off).

## 3. Board layout

7 x 10 holes, columns 1-7 left to right and rows A-J top to bottom, seen from the component side. A hole
is named by column and row: 1B is column 1, row B.

![perfboard layout](layout.svg)

| Part | Holes | Notes |
| --- | --- | --- |
| J1, 3-pin header | 1B PWM, 2B V+, 3B GND | Same order as the PCA9685 channel header, so the servo extension's signal, red and black wires line up |
| R1, 220 ohm | 1C to 1G | Flat, 0.4 in span |
| R2, 100 k | 1H to 5H | Flat, 0.4 in span |
| Q1, IRLB3813PBF | 1I G, 2I D, 3I S | Upright; printed face toward row J (the bottom edge), metal tab toward J1. Leave about 5 mm of leg so the body clears R2 |
| D1, 1N4007 | 6D stripe (cathode), 6H | Flat, 0.4 in span. Stripe at the top, toward V+ |
| J2 | 7E M+, 7F M- | 2-pin header, or solder the magnet's leads in. Magnet polarity does not matter for pull; keep it the same so the release behaves the same |

Solder-side connections (bare wire or solder bridges, as drawn on the right of the layout):

1. **PWM:** 1B to 1C.
2. **Gate:** 1G, 1H, 1I.
3. **GND:** 3B, 3C, 4C, 5C, down column 5 to 5I (this takes R2's lead at 5H), then 4I and 3I.
4. **V+:** 2B up to 2A, along row A to 6A, down to 6D, then 7D and 7E.
5. **Drain:** 2I down to 2J, along row J to 6J, up to 6H, then 7H, 7G and 7F.

Neighbouring holes that carry different nets, where a stray solder bridge would make a short
(`python drawings.py` lists them): 6C/5C and 6D/5D (V+ and GND), 7E/7F (V+ and drain), 5I/5J, 5I/6I,
5H/6H, 4I/4J and 3I/3J (GND and drain), 3A/3B (V+ and GND), and the pins of J1 and Q1.

## 4. Connecting it

1. Servo power off.
2. Plug the servo extension into PCA9685 channel 6 the same way round as a servo (signal on the PWM pin,
   black or brown on GND) and into J1 with the same wires on PWM, V+ and GND.
3. Plug the magnet into J2.

## 5. Checks with a multimeter, before power

Board unplugged from the PCA9685 and the magnet out of J2, except where a step says otherwise. In diode
mode the red probe is positive; the meter shows the forward voltage of a diode between the probes, or OL.

**Look**

1. D1's stripe is at 6D (toward V+).
2. Q1's printed face points toward row J, so 1I, 2I, 3I are G, D, S.
3. With a magnifier, no solder between the neighbouring holes listed at the end of section 3.

**Connections that must be there**

| Step | Mode | Probes | Expect | If not |
| --- | --- | --- | --- | --- |
| 4 | beep | 3B (GND) and 3I (source) | beep | GND path open |
| 5 | beep | 2B (V+) and 7E (M+) | beep | V+ path open |
| 6 | beep | 2B (V+) and 6D (D1 stripe) | beep | V+ does not reach D1 |
| 7 | beep | 2I (drain) and 7F (M-) | beep | drain path open |
| 8 | beep | 2I (drain) and 6H (D1 plain end) | beep | drain does not reach D1 |
| 9 | ohm | 1B (PWM) and 1I (gate) | about 220 ohm (0 with a wire link for R1) | R1 missing or a joint open |
| 10 | ohm | 1I (gate) and 3B (GND) | about 100 k; it may creep for a second while the gate charges | about 0: gate shorted to GND; OL: R2 open |
| 11 | ohm | 1B (PWM) and 3B (GND) | about 100 k (R1 + R2) | |

**Shorts that must not be there, and part orientation**

| Step | Mode | Red probe | Black probe | Expect | A wrong reading means |
| --- | --- | --- | --- | --- | --- |
| 12 | ohm | 2B (V+) | 3B (GND) | OL or several megohm, both ways round | about 0: supply short; find it before going on |
| 13 | diode | 2I (drain) | 2B (V+) | about 0.5-0.7 V (D1 forward) | OL: D1 missing, open or reversed |
| 14 | diode | 2B (V+) | 2I (drain) | OL | about 0.6 V: **D1 is reversed**, and would short the supply through Q1 at the first switch-on |
| 15 | diode | 3I (source) | 2I (drain) | about 0.4-0.7 V (Q1's body diode) | OL: Q1 reversed, legs in the wrong holes, or a joint open |
| 16 | diode | 2I (drain) | 3I (source) | OL | about 0: Q1 on or damaged. Touch 1I to 3I with a wire to discharge the gate and repeat |
| 17 | ohm | 1I (gate) | 2I (drain) | OL, both ways round | gate and drain bridged, or Q1 damaged |
| 18 | ohm | 1B (PWM) | 2B (V+) | OL, both ways round | |
| 19 | ohm | 1B (PWM) | 2I (drain) | OL, both ways round | |

**With the magnet**

20. The magnet alone, across its leads: about 22 ohm (5 V / 0.22 A).
21. Magnet in J2: 2B (V+) to 2I (drain) about 22 ohm.
22. Magnet in J2: repeat step 12. Still OL or megohms both ways round, not 22 ohm and not 0.

**The cable (servo power still off)**

23. Plug the extension into channel 6 and J1 as in section 4.
24. Beep 3B to the PCA9685's GND screw terminal and 2B to its V+ screw terminal.
25. Beep 1B to channel 6's PWM pin. If step 24 does not beep, the cable is the wrong way round.

## 6. First power-up

5.6 V servo supply on, magnet in J2, `servo_bridge` 0.5 (`MAG`) or the bench sketch running.

1. Magnet off (`MAG 0`): drain (2I) to GND (3B) about 5.6 V; across the magnet about 0 V.
2. Magnet on (`MAG 1`): drain to GND a few millivolts; across the magnet about 5.6 V; it holds a screw.
3. After a minute on, touch Q1: it stays cold (well under a milliwatt at 0.25 A). If it is warm, the gate is
   not getting the full 5 V: recheck step 9 and the PCA9685's VCC.
4. The magnet itself warms: about 70 K above room if left on, about 15 K at one fifth of the time on
   (study estimate). Switch it on only while carrying a piece.

## 7. Files

| File | What |
| --- | --- |
| `drawings.py` | Netlist, layout and the drawing code. `python drawings.py` checks the layout against the schematic, lists neighbouring holes on different nets, and rewrites both SVGs; `--check` only checks |
| `schematic.svg`, `layout.svg` | The drawings, made by `drawings.py` |

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.

Prepared with assistance from AI.
