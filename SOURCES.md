# Sources

This repository is the project's single public copy. Since 2026-12-14 the folders that came from
rot3u-robots are developed here and copied back to rot3u-robots after each change (its commit message
names the commit here it was copied from). The other folders are copied from the repositories where
their work is done; later work there is copied here again when it is ready. Each row gives the source
and the commit the copy was made from.

| Folders here | Source | Commit |
| --- | --- | --- |
| `bringup/`, `configs/`, `docs/design/`, `docs/guides/`, `docs/robots/`, `docs/README.md`, `firmware/common/`, `firmware/ik_demo/`, `firmware/servo_tester/`, `host/`, `notebooks/`, `studies/`, `tests/`, `tools/` (except `tools/origin_check.py`), `CHANGELOG.md`, `CONTRIBUTING.md`, `LICENSE` | rot3u-robots (Tico's development repository until 2026-12-14; now developed here and copied back) | f5adcfe, 2026-12-14 |
| `parts/` (STEP, STL, 3MF made from the specs), `solidworks/parts/` | sw-parts (Tico's CAD workspace): `specs/`, `drafts/`, `results/` | 15a8594, 2026-12-14 |
| `tools/origin_check.py` | Tico's CAD tooling | 9c77071, 2026-12-06 |
| `vision/camera-color-picker/` | [ticohannan/camera-color-picker](https://github.com/ticohannan/camera-color-picker) | 049873f, 2026-11-15 |
| `voice/vosk-voice-command-tester/` (without the model archives) | [ticohannan/vosk-voice-command-tester](https://github.com/ticohannan/vosk-voice-command-tester) | fbc7a15, 2026-11-12 |
| `demo4/runs/`, the five 2026-11-15 captures from 22:04 to 22:14 in `demo4/captures/` | rot3u-demo4 (Demo 4 working repository) | 0773dc1, 2026-11-25 |
| `team/justin-solver/` | [JutLat/Checkers-Robot-Solver-One-Step-with-FEN-notation-](https://github.com/JutLat/Checkers-Robot-Solver-One-Step-with-FEN-notation-) | 76bfc92, 2026-11-11 |
| `team/omar-vision/` | [fresh4/checkers-bot](https://github.com/fresh4/checkers-bot) | bd349e5, 2026-11-10 |
| `team/tyrece-world-state/`, `voice/noise-tests/` | files Tyrece sent to Tico | November and December 2026 |
| `checkers-game/`, `demo4/` (the rest), `firmware/servo_bridge/`, `robots/`, `docs/GETTING-STARTED.md`, `docs/joint-mapping.md`, `docs/rot3u-conventions.md`, `docs/servos.md` | written here | |

## Moved on 2026-12-14

| Was | Now |
| --- | --- |
| `magnet-driver/` | `studies/magnet-pickup/driver/` |
| `magnet-hanger/` | `studies/magnet-pickup/hanger/` (newer: cone cup, T40 rev B, 3D views) |
| `stackable-checkers/` | `studies/stackable-pieces/` (same study, newer export); its `REPRODUCE.md` moved with it |
| `stackable-checkers/cad/checker_s40/` | SOLIDWORKS files: `solidworks/parts/checker_s40/`; open copies: `parts/checkers/checker_s40/` |

`firmware/servo_bridge/` is the Demo 4 version (0.3). The magnet version (0.6, with `MAG` and the heat
limit) is in `studies/arm-precision/firmware/servo_bridge/`.
