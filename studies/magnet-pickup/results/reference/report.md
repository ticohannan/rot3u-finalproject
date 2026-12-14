# Magnet pick-up of stackable checkers: results

`magpick` 0.1.0, grid `reference`, constraints `checkers_magnet`, supply 5.6 V (checked down to 5.0 V). Forces are computed, not measured; values that rest on estimated dimensions are marked in the constraints file.

## 1. Weight of a checker

S40 solid volume 5675 mm^3. Printed mass with a screw: **2.9 g** (2 walls, 15 % infill, M2x6 grub) to **7.6 g** (solid, M3x8 pan); design print (3 walls, 30 %, M3x8 pan) 4.9 g. A king is twice that.

| walls, mm | infill | screw | mass, g |
| --- | --- | --- | --- |
| 0.8 | 15 % | none | 2.86 |
| 0.8 | 15 % | M2x8 pan | 3.09 |
| 0.8 | 15 % | M3x8 pan | 3.48 |
| 0.8 | 100 % | none | 7.04 |
| 0.8 | 100 % | M2x8 pan | 7.25 |
| 0.8 | 100 % | M3x8 pan | 7.60 |
| 1.2 | 15 % | none | 3.63 |
| 1.2 | 15 % | M2x8 pan | 3.86 |
| 1.2 | 15 % | M3x8 pan | 4.26 |
| 1.2 | 100 % | none | 7.04 |
| 1.2 | 100 % | M2x8 pan | 7.25 |
| 1.2 | 100 % | M3x8 pan | 7.60 |

Holding force asked for: 3 x the heaviest piece = **0.22 N** for one checker, **0.45 N** for a king (and 0.22 N on the lower piece of a king).

## 2. Screws at the tip

| screw | mass, g | tip flat, mm | lower the tip by, mm | capture lost, mm | piece unchanged | length fits |
| --- | --- | --- | --- | --- | --- | --- |
| M2x6 grub | 0.10 | 4.0 | 0.0 | 0.0 | yes | yes |
| M2x10 grub | 0.16 | 4.0 | 0.0 | 0.0 | yes | yes |
| M3x6 grub | 0.24 | 4.2 | 0.0 | 0.1 | no | yes |
| M3x10 grub | 0.39 | 4.2 | 0.0 | 0.1 | no | yes |
| M2x6 pan | 0.23 | 4.0 | 0.0 | 0.0 | yes | yes |
| M2x8 pan | 0.26 | 4.0 | 0.0 | 0.0 | yes | yes |
| M3x6 pan | 0.63 | 5.6 | 0.6 | 0.8 | no | yes |
| M3x8 pan | 0.71 | 5.6 | 0.6 | 0.8 | no | yes |

## 3. Coils

| magnet | mass, g | ohm | turns | mA at 5.6 V | W | ampere-turns | copper heating, K/s | ampere-turns a bare coil can carry for long |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| earbud_coil | 0.05 | 16 | 80 | 350 | 1.96 | 28 | 179.9 | 6 |
| earbud_coil_on_pin | 3 | 16 | 80 | 350 | 1.96 | 28 | 179.9 | 6 |
| speaker_coil | 0.3 | 7.2 | 62 | 778 | 4.36 | 48 | 75.5 | 17 |
| speaker_coil_on_bolt | 18 | 7.2 | 62 | 778 | 4.36 | 48 | 75.5 | 17 |
| relay_coil_core | 5 | 70 | 1470 (est.) | 80 | 0.45 | 118 | 0.3 | 209 |
| relay_coil_framed | 7 | 70 | 1470 (est.) | 80 | 0.45 | 118 | 0.3 | 209 |
| mini_P10_10_6V | 5 | 18 | 500 (est.) | 311 | 1.74 | 156 | 5.4 | 97 |
| mini_P10_10_12V | 5 | 72 | 1000 (est.) | 78 | 0.44 | 78 | 1.4 | 97 |
| P20_15_5V | 22.7 | 22.7 | 772 (est.) | 247 | 1.38 | 191 | 0.5 | 250 |

### Check against catalog holding forces

| magnet | catalog, N | model ampere-turns | model force on a plate, N | ampere-turns that give the catalog force at 0.1 mm | scale used for the low case |
| --- | --- | --- | --- | --- | --- |
| P20_15_5V | 24.5 | 170 | 0.05 mm: 62.9, 0.1 mm: 38.1, 0.2 mm: 13.7 | 126 | 0.74 |
| mini_P10_10_6V | 3.0 | 167 | 0.05 mm: 14.1, 0.1 mm: 8.6, 0.2 mm: 3.6 | 79 | 0.48 |
| mini_P10_10_12V | 3.0 | 167 | 0.05 mm: 14.1, 0.1 mm: 8.6, 0.2 mm: 3.6 | 79 | 0.48 |

## 4. Holding force on one checker

Pole on the screw (0.05 mm gap) and with a tape shim (0.15 mm). Wound magnets: nominal ampere-turns at the supply voltage, and a low case (lower coil fill or the catalog-matched ampere-turns, at the sagged voltage). Voice coils: the current a bare coil carries for long, and the full supply (which burns the coil out within seconds). Margin = low-case force at contact / weight.

| magnet | screw | contact, mN | shim, mN | low: contact, mN | low: shim, mN | margin, heaviest | margin, design print | meets 3x |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| earbud_coil | M2x6 grub | 0.266 (burns) |  | 0.0127 | 0.0119 | 0.000 | 0.000 | no |
| earbud_coil | M2x10 grub | 0.327 (burns) |  | 0.0156 | 0.0146 | 0.000 | 0.000 | no |
| earbud_coil | M3x6 grub | 0.436 (burns) |  | 0.0208 | 0.0194 | 0.000 | 0.000 | no |
| earbud_coil | M3x10 grub | 0.521 (burns) |  | 0.0249 | 0.0232 | 0.000 | 0.001 | no |
| earbud_coil | M2x6 pan | 0.625 (burns) |  | 0.0298 | 0.0273 | 0.000 | 0.001 | no |
| earbud_coil | M2x8 pan | 0.671 (burns) |  | 0.032 | 0.0293 | 0.000 | 0.001 | no |
| earbud_coil | M3x6 pan | 1.29 (burns) |  | 0.0613 | 0.0519 | 0.001 | 0.001 | no |
| earbud_coil | M3x8 pan | 1.33 (burns) |  | 0.0635 | 0.0538 | 0.001 | 0.001 | no |
| earbud_coil_on_pin | M2x6 grub | 7.63 (burns) |  | 0.364 | 0.15 | 0.005 | 0.008 | no |
| earbud_coil_on_pin | M2x10 grub | 11.9 (burns) |  | 0.569 | 0.222 | 0.008 | 0.012 | no |
| earbud_coil_on_pin | M3x6 grub | 9.08 (burns) |  | 0.433 | 0.224 | 0.006 | 0.009 | no |
| earbud_coil_on_pin | M3x10 grub | 14.4 (burns) |  | 0.686 | 0.335 | 0.009 | 0.014 | no |
| earbud_coil_on_pin | M2x6 pan | 6.62 (burns) |  | 0.316 | 0.21 | 0.004 | 0.007 | no |
| earbud_coil_on_pin | M2x8 pan | 7.84 (burns) |  | 0.374 | 0.246 | 0.005 | 0.008 | no |
| earbud_coil_on_pin | M3x6 pan | 11.5 (burns) |  | 0.548 | 0.397 | 0.007 | 0.012 | no |
| earbud_coil_on_pin | M3x8 pan | 12.8 (burns) |  | 0.611 | 0.44 | 0.008 | 0.013 | no |
| speaker_coil | M2x6 grub | 0.162 (burns) |  | 0.0209 | 0.0204 | 0.000 | 0.000 | no |
| speaker_coil | M2x10 grub | 0.274 (burns) |  | 0.0352 | 0.0343 | 0.000 | 0.001 | no |
| speaker_coil | M3x6 grub | 0.254 (burns) |  | 0.0326 | 0.0319 | 0.000 | 0.001 | no |
| speaker_coil | M3x10 grub | 0.414 (burns) |  | 0.0532 | 0.0518 | 0.001 | 0.001 | no |
| speaker_coil | M2x6 pan | 0.329 (burns) |  | 0.0422 | 0.0412 | 0.001 | 0.001 | no |
| speaker_coil | M2x8 pan | 0.405 (burns) |  | 0.0521 | 0.0507 | 0.001 | 0.001 | no |
| speaker_coil | M3x6 pan | 0.579 (burns) |  | 0.0744 | 0.0724 | 0.001 | 0.002 | no |
| speaker_coil | M3x8 pan | 0.683 (burns) |  | 0.0878 | 0.0853 | 0.001 | 0.002 | no |
| speaker_coil_on_bolt | M2x6 grub | 7.79 (burns) |  | 1 | 0.388 | 0.013 | 0.021 | no |
| speaker_coil_on_bolt | M2x10 grub | 15.8 (burns) |  | 2.03 | 0.749 | 0.027 | 0.043 | no |
| speaker_coil_on_bolt | M3x6 grub | 9.49 (burns) |  | 1.22 | 0.589 | 0.016 | 0.026 | no |
| speaker_coil_on_bolt | M3x10 grub | 20.3 (burns) |  | 2.61 | 1.19 | 0.035 | 0.055 | no |
| speaker_coil_on_bolt | M2x6 pan | 6.03 (burns) |  | 0.776 | 0.485 | 0.010 | 0.016 | no |
| speaker_coil_on_bolt | M2x8 pan | 8.27 (burns) |  | 1.06 | 0.659 | 0.014 | 0.022 | no |
| speaker_coil_on_bolt | M3x6 pan | 8.85 (burns) |  | 1.14 | 0.789 | 0.015 | 0.024 | no |
| speaker_coil_on_bolt | M3x8 pan | 11.6 (burns) |  | 1.49 | 1.03 | 0.020 | 0.031 | no |
| relay_coil_core | M2x6 grub | 28.2 | 11.5 | 15.8 | 6.43 | 0.2 | 0.3 | no |
| relay_coil_core | M2x10 grub | 47.2 | 18.3 | 26.3 | 10.2 | 0.4 | 0.6 | no |
| relay_coil_core | M3x6 grub | 32.9 | 16.8 | 18.4 | 9.4 | 0.2 | 0.4 | no |
| relay_coil_core | M3x10 grub | 55.7 | 27.1 | 31.1 | 15.1 | 0.4 | 0.7 | no |
| relay_coil_core | M2x6 pan | 22.2 | 14.6 | 12.4 | 8.15 | 0.2 | 0.3 | no |
| relay_coil_core | M2x8 pan | 27.2 | 17.7 | 15.2 | 9.91 | 0.2 | 0.3 | no |
| relay_coil_core | M3x6 pan | 31.6 | 23.5 | 17.6 | 13.1 | 0.2 | 0.4 | no |
| relay_coil_core | M3x8 pan | 36.6 | 27.1 | 20.4 | 15.1 | 0.3 | 0.4 | no |
| relay_coil_framed | M2x6 grub | 182 | 73 | 102 | 40.8 | 1.4 | 2.1 | no |
| relay_coil_framed | M2x10 grub | 301 | 113 | 168 | 63.2 | 2.3 | 3.5 | no |
| relay_coil_framed | M3x6 grub | 228 | 113 | 127 | 63.3 | 1.7 | 2.7 | no |
| relay_coil_framed | M3x10 grub | 389 | 180 | 218 | 101 | 2.9 | 4.6 | no |
| relay_coil_framed | M2x6 pan | 159 | 102 | 89.1 | 57.3 | 1.2 | 1.9 | no |
| relay_coil_framed | M2x8 pan | 195 | 124 | 109 | 69.2 | 1.5 | 2.3 | no |
| relay_coil_framed | M3x6 pan | 272 | 194 | 152 | 108 | 2.0 | 3.2 | no |
| relay_coil_framed | M3x8 pan | 317 | 223 | 178 | 125 | 2.4 | 3.7 | no |
| mini_P10_10_6V | M2x6 grub | 512 | 210 | 93.2 | 38.1 | 1.2 | 2.0 | no |
| mini_P10_10_6V | M2x10 grub | 742 | 285 | 136 | 51.8 | 1.8 | 2.8 | no |
| mini_P10_10_6V | M3x6 grub | 659 | 336 | 120 | 61 | 1.6 | 2.5 | no |
| mini_P10_10_6V | M3x10 grub | 968 | 462 | 177 | 83.9 | 2.4 | 3.7 | no |
| mini_P10_10_6V | M2x6 pan | 640 | 400 | 117 | 72.7 | 1.6 | 2.4 | no |
| mini_P10_10_6V | M2x8 pan | 722 | 445 | 132 | 81 | 1.8 | 2.8 | no |
| mini_P10_10_6V | M3x6 pan | 1.72e+03 | 862 | 316 | 157 | 4.2 | 6.6 | yes |
| mini_P10_10_6V | M3x8 pan | 1.84e+03 | 912 | 338 | 167 | 4.5 | 7.1 | yes |
| mini_P10_10_12V | M2x6 grub | 129 | 52.8 | 23.3 | 9.53 | 0.3 | 0.5 | no |
| mini_P10_10_12V | M2x10 grub | 188 | 71.7 | 34 | 13 | 0.5 | 0.7 | no |
| mini_P10_10_12V | M3x6 grub | 166 | 84.5 | 30 | 15.3 | 0.4 | 0.6 | no |
| mini_P10_10_12V | M3x10 grub | 244 | 116 | 44.2 | 21 | 0.6 | 0.9 | no |
| mini_P10_10_12V | M2x6 pan | 161 | 101 | 29.2 | 18.2 | 0.4 | 0.6 | no |
| mini_P10_10_12V | M2x8 pan | 182 | 112 | 33 | 20.3 | 0.4 | 0.7 | no |
| mini_P10_10_12V | M3x6 pan | 437 | 217 | 79.1 | 39.3 | 1.1 | 1.7 | no |
| mini_P10_10_12V | M3x8 pan | 468 | 230 | 84.7 | 41.7 | 1.1 | 1.8 | no |
| P20_15_5V | M2x6 grub | 346 | 137 | 151 | 59.4 | 2.0 | 3.2 | no |
| P20_15_5V | M2x10 grub | 630 | 235 | 276 | 102 | 3.7 | 5.8 | yes |
| P20_15_5V | M3x6 grub | 432 | 211 | 188 | 91.9 | 2.5 | 3.9 | no |
| P20_15_5V | M3x10 grub | 831 | 380 | 362 | 165 | 4.9 | 7.6 | yes |
| P20_15_5V | M2x6 pan | 284 | 181 | 124 | 78.6 | 1.7 | 2.6 | no |
| P20_15_5V | M2x8 pan | 367 | 231 | 161 | 101 | 2.2 | 3.4 | no |
| P20_15_5V | M3x6 pan | 451 | 316 | 196 | 137 | 2.6 | 4.1 | no |
| P20_15_5V | M3x8 pan | 561 | 388 | 244 | 169 | 3.3 | 5.1 | yes |

## 5. Reach

Largest gap at which the pull still equals the weight of the heaviest piece (nominal ampere-turns).

| magnet | screw | reach, mm |
| --- | --- | --- |
| relay_coil_core | M2x10 grub | 0.00 |
| relay_coil_core | M3x10 grub | 0.00 |
| relay_coil_framed | M2x10 grub | 0.22 |
| relay_coil_framed | M3x10 grub | 0.38 |
| mini_P10_10_6V | M2x10 grub | 0.53 |
| mini_P10_10_6V | M3x10 grub | 0.81 |
| mini_P10_10_12V | M2x10 grub | 0.14 |
| mini_P10_10_12V | M3x10 grub | 0.24 |
| P20_15_5V | M2x10 grub | 0.45 |
| P20_15_5V | M3x10 grub | 0.79 |

## 6. Stack of two (king) lifted by the top screw

Both pieces carry the same screw, top flush with the tip; pole on the upper screw (0.05 mm). The lower piece hangs on the pull between the two screws, so the gap between them decides. Margins are against the heaviest pieces.

| magnet | screw | steel length, mm | gap between screws, mm | pull on both, mN | pull on the lower, mN | margin, both | margin, lower | result |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| relay_coil_core | M2 grub | 11.5 | 0.50 | 56.6 | 1.37 | 0.4 | 0.02 | no |
| relay_coil_core | M2 grub | 11.9 | 0.10 | 63.3 | 7.76 | 0.4 | 0.10 | no |
| relay_coil_core | M3 grub | 11.5 | 0.50 | 71.3 | 3.12 | 0.5 | 0.04 | no |
| relay_coil_core | M3 grub | 11.9 | 0.10 | 82.8 | 13.6 | 0.6 | 0.18 | no |
| relay_coil_core | M2 pan | 11.5 | 0.50 | 34.4 | 1.93 | 0.2 | 0.03 | no |
| relay_coil_core | M2 pan | 11.9 | 0.10 | 38.5 | 10.9 | 0.3 | 0.15 | no |
| relay_coil_core | M3 pan | 11.5 | 0.50 | 44.4 | 3.89 | 0.3 | 0.05 | no |
| relay_coil_core | M3 pan | 11.9 | 0.10 | 50.7 | 18.7 | 0.3 | 0.25 | no |
| relay_coil_framed | M2 grub | 11.5 | 0.50 | 356 | 5.99 | 2.4 | 0.08 | no |
| relay_coil_framed | M2 grub | 11.9 | 0.10 | 395 | 34.4 | 2.7 | 0.46 | no |
| relay_coil_framed | M3 grub | 11.5 | 0.50 | 497 | 15.6 | 3.3 | 0.21 | no |
| relay_coil_framed | M3 grub | 11.9 | 0.10 | 578 | 69.6 | 3.9 | 0.93 | no |
| relay_coil_framed | M2 pan | 11.5 | 0.50 | 244 | 9.5 | 1.6 | 0.13 | no |
| relay_coil_framed | M2 pan | 11.9 | 0.10 | 273 | 55.3 | 1.8 | 0.74 | no |
| relay_coil_framed | M3 pan | 11.5 | 0.50 | 385 | 22 | 2.6 | 0.30 | no |
| relay_coil_framed | M3 pan | 11.9 | 0.10 | 444 | 110 | 3.0 | 1.48 | lifts, no margin |
| mini_P10_10_6V | M2 grub | 6.0 | 6.00 | 519 | 0.0642 | 3.5 | 0.00 | no |
| mini_P10_10_6V | M2 grub | 8.0 | 4.00 | 654 | 0.225 | 4.4 | 0.00 | no |
| mini_P10_10_6V | M2 grub | 10.0 | 2.00 | 756 | 1 | 5.1 | 0.01 | no |
| mini_P10_10_6V | M2 grub | 11.0 | 1.00 | 805 | 3.16 | 5.4 | 0.04 | no |
| mini_P10_10_6V | M2 grub | 11.5 | 0.50 | 838 | 8.36 | 5.6 | 0.11 | no |
| mini_P10_10_6V | M2 grub | 11.9 | 0.10 | 903 | 47.6 | 6.1 | 0.64 | no |
| mini_P10_10_6V | M3 grub | 6.0 | 6.00 | 668 | 0.179 | 4.5 | 0.00 | no |
| mini_P10_10_6V | M3 grub | 8.0 | 4.00 | 846 | 0.656 | 5.7 | 0.01 | no |
| mini_P10_10_6V | M3 grub | 10.0 | 2.00 | 999 | 2.93 | 6.7 | 0.04 | no |
| mini_P10_10_6V | M3 grub | 11.0 | 1.00 | 1.09e+03 | 8.84 | 7.3 | 0.12 | no |
| mini_P10_10_6V | M3 grub | 11.5 | 0.50 | 1.15e+03 | 21.9 | 7.7 | 0.29 | no |
| mini_P10_10_6V | M3 grub | 11.9 | 0.10 | 1.29e+03 | 96.4 | 8.6 | 1.29 | lifts, no margin |
| mini_P10_10_6V | M2 pan | 6.0 | 6.00 | 562 | 0.136 | 3.8 | 0.00 | no |
| mini_P10_10_6V | M2 pan | 8.0 | 4.00 | 667 | 0.47 | 4.5 | 0.01 | no |
| mini_P10_10_6V | M2 pan | 10.0 | 2.00 | 752 | 1.95 | 5.0 | 0.03 | no |
| mini_P10_10_6V | M2 pan | 11.0 | 1.00 | 795 | 5.55 | 5.3 | 0.07 | no |
| mini_P10_10_6V | M2 pan | 11.5 | 0.50 | 824 | 13.5 | 5.5 | 0.18 | no |
| mini_P10_10_6V | M2 pan | 11.9 | 0.10 | 880 | 77.9 | 5.9 | 1.04 | lifts, no margin |
| mini_P10_10_6V | M3 pan | 6.0 | 6.00 | 1.55e+03 | 0.292 | 10.4 | 0.00 | no |
| mini_P10_10_6V | M3 pan | 8.0 | 4.00 | 1.71e+03 | 0.935 | 11.5 | 0.01 | no |
| mini_P10_10_6V | M3 pan | 10.0 | 2.00 | 1.85e+03 | 3.71 | 12.4 | 0.05 | no |
| mini_P10_10_6V | M3 pan | 11.0 | 1.00 | 1.94e+03 | 10.3 | 13.0 | 0.14 | no |
| mini_P10_10_6V | M3 pan | 11.5 | 0.50 | 2e+03 | 24.6 | 13.4 | 0.33 | no |
| mini_P10_10_6V | M3 pan | 11.9 | 0.10 | 2.14e+03 | 120 | 14.3 | 1.61 | lifts, no margin |
| mini_P10_10_12V | M2 grub | 11.5 | 0.50 | 213 | 2.12 | 1.4 | 0.03 | no |
| mini_P10_10_12V | M2 grub | 11.9 | 0.10 | 230 | 12.1 | 1.5 | 0.16 | no |
| mini_P10_10_12V | M3 grub | 11.5 | 0.50 | 291 | 5.53 | 2.0 | 0.07 | no |
| mini_P10_10_12V | M3 grub | 11.9 | 0.10 | 325 | 24.4 | 2.2 | 0.33 | no |
| mini_P10_10_12V | M2 pan | 11.5 | 0.50 | 209 | 3.46 | 1.4 | 0.05 | no |
| mini_P10_10_12V | M2 pan | 11.9 | 0.10 | 224 | 20.1 | 1.5 | 0.27 | no |
| mini_P10_10_12V | M3 pan | 11.5 | 0.50 | 512 | 6.29 | 3.4 | 0.08 | no |
| mini_P10_10_12V | M3 pan | 11.9 | 0.10 | 548 | 30.8 | 3.7 | 0.41 | no |
| P20_15_5V | M2 grub | 6.0 | 6.00 | 354 | 0.226 | 2.4 | 0.00 | no |
| P20_15_5V | M2 grub | 8.0 | 4.00 | 513 | 0.636 | 3.4 | 0.01 | no |
| P20_15_5V | M2 grub | 10.0 | 2.00 | 652 | 2.45 | 4.4 | 0.03 | no |
| P20_15_5V | M2 grub | 11.0 | 1.00 | 724 | 7.37 | 4.9 | 0.10 | no |
| P20_15_5V | M2 grub | 11.5 | 0.50 | 775 | 19.3 | 5.2 | 0.26 | no |
| P20_15_5V | M2 grub | 11.9 | 0.10 | 878 | 110 | 5.9 | 1.47 | lifts, no margin |
| P20_15_5V | M3 grub | 6.0 | 6.00 | 442 | 0.51 | 3.0 | 0.01 | no |
| P20_15_5V | M3 grub | 8.0 | 4.00 | 660 | 1.61 | 4.4 | 0.02 | no |
| P20_15_5V | M3 grub | 10.0 | 2.00 | 881 | 6.73 | 5.9 | 0.09 | no |
| P20_15_5V | M3 grub | 11.0 | 1.00 | 1.02e+03 | 20.1 | 6.8 | 0.27 | no |
| P20_15_5V | M3 grub | 11.5 | 0.50 | 1.13e+03 | 50.1 | 7.6 | 0.67 | no |
| P20_15_5V | M3 grub | 11.9 | 0.10 | 1.37e+03 | 226 | 9.2 | 3.03 | yes |
| P20_15_5V | M2 pan | 6.0 | 6.00 | 215 | 0.409 | 1.4 | 0.01 | no |
| P20_15_5V | M2 pan | 8.0 | 4.00 | 311 | 1.19 | 2.1 | 0.02 | no |
| P20_15_5V | M2 pan | 10.0 | 2.00 | 401 | 4.4 | 2.7 | 0.06 | no |
| P20_15_5V | M2 pan | 11.0 | 1.00 | 449 | 12 | 3.0 | 0.16 | no |
| P20_15_5V | M2 pan | 11.5 | 0.50 | 483 | 28.7 | 3.2 | 0.38 | no |
| P20_15_5V | M2 pan | 11.9 | 0.10 | 547 | 162 | 3.7 | 2.17 | lifts, no margin |
| P20_15_5V | M3 pan | 6.0 | 6.00 | 321 | 0.908 | 2.2 | 0.01 | no |
| P20_15_5V | M3 pan | 8.0 | 4.00 | 444 | 2.73 | 3.0 | 0.04 | no |
| P20_15_5V | M3 pan | 10.0 | 2.00 | 579 | 10.6 | 3.9 | 0.14 | no |
| P20_15_5V | M3 pan | 11.0 | 1.00 | 667 | 29.5 | 4.5 | 0.39 | no |
| P20_15_5V | M3 pan | 11.5 | 0.50 | 742 | 71.1 | 5.0 | 0.95 | no |
| P20_15_5V | M3 pan | 11.9 | 0.10 | 904 | 360 | 6.1 | 4.83 | yes |

## 7. Release

Pull left with the coil off if the screw stays magnetized (upper estimate). Compare with the weight of the lightest piece, 28.1 mN.

| magnet | screw | steel | contact | left-over pull, mN |
| --- | --- | --- | --- | --- |
| relay_coil_core | M2x10 grub | zinc-plated carbon steel (class 4.8) | bare | 0.152 |
| relay_coil_core | M2x10 grub | zinc-plated carbon steel (class 4.8) | shim | 0.0527 |
| relay_coil_core | M3x8 pan | zinc-plated carbon steel (class 4.8) | bare | 0.243 |
| relay_coil_core | M3x8 pan | zinc-plated carbon steel (class 4.8) | shim | 0.0593 |
| relay_coil_core | M2x10 grub | hardened alloy steel (grub screws, class 12.9 / 45H) | bare | 8.57 |
| relay_coil_core | M2x10 grub | hardened alloy steel (grub screws, class 12.9 / 45H) | shim | 2.96 |
| relay_coil_core | M3x8 pan | hardened alloy steel (grub screws, class 12.9 / 45H) | bare | 13.6 |
| relay_coil_core | M3x8 pan | hardened alloy steel (grub screws, class 12.9 / 45H) | shim | 3.34 |
| relay_coil_framed | M2x10 grub | zinc-plated carbon steel (class 4.8) | bare | 0.184 |
| relay_coil_framed | M2x10 grub | zinc-plated carbon steel (class 4.8) | shim | 0.0618 |
| relay_coil_framed | M3x8 pan | zinc-plated carbon steel (class 4.8) | bare | 0.273 |
| relay_coil_framed | M3x8 pan | zinc-plated carbon steel (class 4.8) | shim | 0.0752 |
| relay_coil_framed | M2x10 grub | hardened alloy steel (grub screws, class 12.9 / 45H) | bare | 10.3 |
| relay_coil_framed | M2x10 grub | hardened alloy steel (grub screws, class 12.9 / 45H) | shim | 3.48 |
| relay_coil_framed | M3x8 pan | hardened alloy steel (grub screws, class 12.9 / 45H) | bare | 15.4 |
| relay_coil_framed | M3x8 pan | hardened alloy steel (grub screws, class 12.9 / 45H) | shim | 4.23 |
| mini_P10_10_6V | M2x10 grub | zinc-plated carbon steel (class 4.8) | bare | 0.171 |
| mini_P10_10_6V | M2x10 grub | zinc-plated carbon steel (class 4.8) | shim | 0.0585 |
| mini_P10_10_6V | M3x8 pan | zinc-plated carbon steel (class 4.8) | bare | 0.245 |
| mini_P10_10_6V | M3x8 pan | zinc-plated carbon steel (class 4.8) | shim | 0.0736 |
| mini_P10_10_6V | M2x10 grub | hardened alloy steel (grub screws, class 12.9 / 45H) | bare | 9.64 |
| mini_P10_10_6V | M2x10 grub | hardened alloy steel (grub screws, class 12.9 / 45H) | shim | 3.29 |
| mini_P10_10_6V | M3x8 pan | hardened alloy steel (grub screws, class 12.9 / 45H) | bare | 13.8 |
| mini_P10_10_6V | M3x8 pan | hardened alloy steel (grub screws, class 12.9 / 45H) | shim | 4.14 |
| mini_P10_10_12V | M2x10 grub | zinc-plated carbon steel (class 4.8) | bare | 0.171 |
| mini_P10_10_12V | M2x10 grub | zinc-plated carbon steel (class 4.8) | shim | 0.0585 |
| mini_P10_10_12V | M3x8 pan | zinc-plated carbon steel (class 4.8) | bare | 0.245 |
| mini_P10_10_12V | M3x8 pan | zinc-plated carbon steel (class 4.8) | shim | 0.0736 |
| mini_P10_10_12V | M2x10 grub | hardened alloy steel (grub screws, class 12.9 / 45H) | bare | 9.64 |
| mini_P10_10_12V | M2x10 grub | hardened alloy steel (grub screws, class 12.9 / 45H) | shim | 3.29 |
| mini_P10_10_12V | M3x8 pan | hardened alloy steel (grub screws, class 12.9 / 45H) | bare | 13.8 |
| mini_P10_10_12V | M3x8 pan | hardened alloy steel (grub screws, class 12.9 / 45H) | shim | 4.14 |
| P20_15_5V | M2x10 grub | zinc-plated carbon steel (class 4.8) | bare | 0.192 |
| P20_15_5V | M2x10 grub | zinc-plated carbon steel (class 4.8) | shim | 0.0642 |
| P20_15_5V | M3x8 pan | zinc-plated carbon steel (class 4.8) | bare | 0.283 |
| P20_15_5V | M3x8 pan | zinc-plated carbon steel (class 4.8) | shim | 0.0798 |
| P20_15_5V | M2x10 grub | hardened alloy steel (grub screws, class 12.9 / 45H) | bare | 10.8 |
| P20_15_5V | M2x10 grub | hardened alloy steel (grub screws, class 12.9 / 45H) | shim | 3.61 |
| P20_15_5V | M3x8 pan | hardened alloy steel (grub screws, class 12.9 / 45H) | bare | 15.9 |
| P20_15_5V | M3x8 pan | hardened alloy steel (grub screws, class 12.9 / 45H) | shim | 4.49 |

## 8. Switching and heating

| magnet | inductance, mH | L/R, ms | current, mA | stored energy, mJ | time to let go with a diode, ms |
| --- | --- | --- | --- | --- | --- |
| relay_coil_core | 42 | 0.6 | 80 | 0.14 | 0.1 |
| relay_coil_framed | 187 | 2.7 | 80 | 0.60 | 2.6 |
| mini_P10_10_6V | 17 | 1.0 | 311 | 0.84 | 1.5 |
| mini_P10_10_12V | 70 | 1.0 | 78 | 0.21 | 1.1 |
| P20_15_5V | 54 | 2.4 | 247 | 1.65 | 2.8 |

| magnet | W | rise if left on, K | rise at 20 % on-time, K | rise per 10 s pick, K | time constant, min |
| --- | --- | --- | --- | --- | --- |
| relay_coil_core | 0.45 | 57 | 11 | 2.0 | 5 |
| relay_coil_framed | 0.45 | 42 | 8 | 1.4 | 5 |
| mini_P10_10_6V | 1.74 | 308 | 62 | 7.7 | 7 |
| mini_P10_10_12V | 0.44 | 77 | 15 | 1.9 | 7 |
| P20_15_5V | 1.38 | 73 | 15 | 1.4 | 9 |

## 9. Tether swing

Worst case over straight moves of 20-200 mm at the constraints' speed. Arm acceleration and damping are estimates.

| arm acceleration, m/s^2 | tether, mm | period, s | swing at the stop, mm | seconds until under 1 mm | peak load / weight |
| --- | --- | --- | --- | --- | --- |
| 0.5 | 5 | 0.32 | 3.8 | 3.5 | 1.02 |
| 0.5 | 10 | 0.35 | 5.1 | 4.5 | 1.03 |
| 0.5 | 15 | 0.38 | 6.5 | 5.6 | 1.03 |
| 0.5 | 20 | 0.40 | 7.6 | 6.4 | 1.03 |
| 0.5 | 40 | 0.49 | 10.5 | 9.2 | 1.03 |
| 1.5 | 5 | 0.32 | 8.0 | 5.3 | 1.10 |
| 1.5 | 10 | 0.35 | 9.4 | 6.2 | 1.09 |
| 1.5 | 15 | 0.38 | 10.5 | 7.0 | 1.09 |
| 1.5 | 20 | 0.40 | 11.4 | 7.7 | 1.08 |
| 1.5 | 40 | 0.49 | 13.6 | 10.2 | 1.06 |

![pull against gap](force_vs_gap.png)

![king](stack_lower_piece.png)
