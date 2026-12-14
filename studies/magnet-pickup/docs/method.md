# Method, checks and limits

**Applies to:** `magpick` 0.1.0, reference run of 2026-11-16.

## 1. Weight

The S40 half-section (stackable-pieces study, chamfers left out) is integrated on a 0.05 mm grid. The
shell is every point within the wall thickness of the surface, measured in the section plane (exact for
a body of revolution); it is taken as solid PLA (1.24 g/cm^3) and the rest at the infill fraction. A
screw adds its steel (stress area x length, plus 85 % of the head's cylinder, 7.85 g/cm^3) and removes
the plastic it replaces. Volume without chamfers 5675 mm^3 against 5659.5 mm^3 with them (0.3 %).

## 2. Coils

For a winding of resistance R in a window with copper area A_cu and mean turn length l:

    turns = sqrt(R A_cu / (rho l))        ampere-turns = sqrt(P A_cu / (rho l)),  P = V^2 / R

so for a given window the ampere-turns depend on the power only. Where the turns are not known the
copper fill of the window is assumed (0.45-0.5 nominal, 0.35-0.6 as the range).

* Bare-coil heating rate: P / (copper mass x 0.385 J/g K), no heat loss.
* Long-term current of a bare coil: 80 K rise with 25 W/m^2 K on its own surface.

Voice-coil numbers. Earbud: 80 turns of 45 AWG (0.0508 mm) in a 1.0 x 0.2 mm section, about 16 ohm,
from a headphone-driver patent example (source 1); headphone voice-coil wire is 0.02-0.05 mm (source 2).
The 6 mm diameter is an estimate. Small 8 ohm speaker: an estimate (13.3 mm former, two layers of
0.09 mm wire, 62 turns, 7.2 ohm).

## 3. Field solver

Bodies of revolution about z. Unknown: psi = r A_phi.

    B_r = -(1/r) dpsi/dz      B_z = (1/r) dpsi/dr
    -d/dr( nu/r dpsi/dr ) - d/dz( nu/r dpsi/dz ) = J_phi

Finite volumes around each node of a tensor grid whose lines pass through every material edge; cells
carry the material. The grid step is smallest (0.0125-0.03 mm) at the contact and grows linearly with
distance (10-18 % per mm) up to 4 mm; psi = 0 on the axis and on a boundary 90 mm away. Sparse direct
solve (SciPy SuperLU).

Iron: nu(B) = min(nu0, k1 exp(k2 B^2) + k3) with k1 = 47.4 m/H, k2 = 1.472 /T^2 and k3 from the initial
permeability (2000 for cores and shells, 150 assumed for screws). That gives 1.5 T at about 2.6 kA/m and
2.0 T at about 35 kA/m, typical of low-carbon steel. The reluctivity is updated through the field
strength (H = nu_old B, then B(H) from the inverse curve), which is stable in saturation; iteration
stops when |B| in the iron changes by less than 0.1 % of its maximum.

Force: Maxwell stress on a closed cylinder in air around the body,

    F_z = integral of (B_z^2 - B_r^2)/(2 mu0) over the top, minus the same over the bottom,
          plus the integral of B_r B_z / mu0 over the side.

The surfaces run through the middle of an air gap where there is one, two cells from the body elsewhere.

## 4. Checks

| Check | Result |
| --- | --- |
| Axis field of an air-core coil against the closed form | within 0.5 % out to 8 mm from the centre of a 10 mm coil, 1.5 % at 15 mm |
| Maxwell-stress force against the change of stored energy with gap (linear iron) | within 0.3 % |
| Closed magnet on a plate against the ideal circuit (no leakage, no iron reluctance), 0.2 mm gaps | 94 % of the ideal value |
| Saturated case with relaxation 1.0 and 0.5 | same force within 1 % |
| Grid: quick, reference, and twice finer than reference | quick 2-5 % below the finest, reference 1-2 % below |
| Outer boundary at 90 mm and 180 mm | under 0.3 % difference |
| P20/15 on a thick plate, 5 V: seller 24.5 N (source 3) | model 38 N at 0.1 mm, 13.7 N at 0.2 mm |
| 10 x 10 mm magnet on a thick plate, 6 V: seller 3 N (source 4) | model 8.6 N at 0.1 mm, 3.6 N at 0.2 mm |

The last two say the model's ampere-turns may be high, or the sellers' figures cautious. Both readings
are carried: **nominal** is the coil-fill estimate; **low** is the smaller of the low-fill estimate and
the ampere-turns that reproduce the seller's force at a 0.1 mm gap (74 % of nominal for P20/15, 48 % for
the 10 mm magnet), at the sagged supply.

## 5. Holding force, stack, release

* Contact gap 0.05 mm (plating and roughness, assumed); shim gap 0.15 mm (one layer of tape).
* Margin = low-case pull at contact / weight. The study asks for 3 on the heaviest piece.
* Stack of two: the same screw in both pieces, tops flush with the tips; the lower screw's top is one
  stack pitch (12 mm) below the upper one's, so the gap between them is 12 mm minus the screw length.
  Pull on both, and on the lower piece alone, from two force surfaces.
* Release: the screw's remanence is replaced by a current sheet of (coercive force x length) around it,
  coil off. Coercive force: 400 A/m for zinc-plated low-carbon steel, 3000 A/m for hardened alloy steel
  (assumed typical values). An upper estimate: it takes the screw as fully magnetized.
* Screw permeability: with P20/15 and M3x10 grub the pull is 0.72, 0.82 and 0.94 N for 100, 150 and
  300, and 0.51 to 1.05 N over 50 to 1000.

## 6. Tether, heating, switching

* Pendulum: pivot at the gripper, mass at the centre of magnet + checker (tether + 20 mm, estimate),
  gripper ramping at 0.5 or 1.5 m/s^2 to 100 mm/s (estimates), damping ratio 0.02 (estimate). Each
  change of acceleration kicks the pendulum by about a L / g; the table gives the worst case over moves
  of 20-200 mm. Pull along the tether: m (g cos(theta) - a sin(theta) + L theta'^2).
* Heating: C dT/dt = P - h A T with C = mass x 0.45 J/g K, A the magnet's outer surface and
  h = 12 W/m^2 K (assumed for a part this size in still air).
* Switching: L = turns^2 x flux per ampere-turn from the linear field solution with the screw on the
  pole; decay with a clamp, L di/dt = -(R i + V_clamp); pull taken as proportional to current squared.

## 7. Limits

* No magnet has been opened or measured. Inner dimensions, coil fill and the relay coil's size are
  estimates; the pull scales with ampere-turns squared until the screw saturates.
* The solver is axisymmetric: the magnet is centered on the screw. A magnet that lands off center pulls
  less; a pot magnet also pulls a small part toward the gap between its pole and its shell.
* The relay's frame is one-sided; it is bounded by "no frame" and "full shell", a factor of 6-9 apart.
* The contact gap is assumed. Pull at contact falls by 30-65 % from 0.05 to 0.15 mm, most for the thin grub screws.
* Screw steel properties are assumed. Stainless (A2, A4) screws are close to non-magnetic and are not
  modelled.
* The checker's own motion (jumping to the magnet, rocking on the contact) is not modelled.

## 8. Sources

1. US patents 8,855,356 and 9,485,584, "Dual ring magnet apparatus": voice coil of four layers of 20
   turns, 45 AWG, about 16 ohm, 1.016 mm high, 0.2032 mm thick.
2. LP Winding Wire, "Enameled Wire for Audio Equipment": headphone driver wire 0.02-0.05 mm.
   https://www.lpwindingwire.com/enameled-wire-for-audio-equipment/
3. Adafruit product 3872, 5 V electromagnet P20/15: 0.22 A at 5 V, 2.5 kg holding force, 20 mm
   diameter, 8 mm center, 15 mm high, 22.7 g. https://www.adafruit.com/product/3872
4. HSMAG, mini electromagnet MK-P10/10: 10 x 10 mm, 2 W, 3 N, 6/12/24 V.
   https://www.hsmagnets.com/product/round-powerful-mini-electromagnet/
5. Songle SRD-05VDC-SL-C data sheet: 5 V, 71.4 mA, 70 ohm, about 0.36 W, maximum 120 % of rated
   voltage, about 10 g.
6. NXP PCA9685 data sheet rev. 4: outputs sink 25 mA and source 10 mA at 5 V; all outputs share one
   PWM frequency. https://nxp.com/docs/en/data-sheet/PCA9685.pdf
7. Seeed Studio, Grove - Electromagnet: 5 V, 400 mA, 1 kg peak, with its own switch.
   https://wiki.seeedstudio.com/Grove-Electromagnet/
8. Omron FAQ 02101: a solid-state relay for AC loads does not turn off a DC load.
   https://www.ia.omron.com/support/faq/answer/18/faq02101/index.html
