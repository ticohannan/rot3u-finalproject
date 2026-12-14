# Section 5 with the camera position held, Sir Pinch-a-lot, 2026-11-28

`20261128_143145_raw.json`: section 5 of `notebooks/precision_stage0.ipynb` (armprec 0.5.4), ELP camera, board
on 9.25 mm plexiglass at about (311, -16) mm, `MOUNT_FIXED` with pos_5 = (34.1, -0.8, -52.0) mm. 40 poses,
each approached from below in pulse. Pulses were computed with the 11-27 config (commit 1551172).

The fit printed in the notebook: 11.4 mm rms, worst 47.9 mm. The shoulder, elbow and wrist rows now in
`configs/rot3u_sir_pinch_a_lot_revB/robot_config.h` (2026-11-28) come from a refit of this file without the
pose x168_y-40_z50_p-40 (elbow -144 deg, wrist -4 deg; 31 to 36 mm off under every model tried). Details:
`docs/observations.md`, "Section 5 with the camera position held".

`20261128_205847_raw.json`: the same section with the 2026-11-28 config (commit 2d60dbd), board at about
(299, -16) mm. Notebook fit: 8.0 mm rms, worst 22.4 mm. Section 6 the same evening: same-direction scatter
1.1 mm, gap between arrival directions 9.0 mm, error against the model 7.6 mm.

`20261128_221035_raw.json`: the same 40 poses and pulses as `20261128_205847`, with armprec 0.5.5 (slower last
leg, wait for the sway to die down), board at about (301, -15) mm. Notebook fit: 6.7 mm rms, worst 15.8 mm.
