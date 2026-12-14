# Licensing

The folder a file is in decides its license.

| Where | License | What |
| --- | --- | --- |
| everything not listed below | BSD-3-Clause, copyright Tico Hannan ([`LICENSE`](LICENSE)) | firmware, Python packages, notebooks, studies, tools, the play mat, open CAD copies in `parts/`, documents |
| [`solidworks/`](solidworks) | CC BY-NC 4.0, copyright Tico Hannan ([`solidworks/LICENSE`](solidworks/LICENSE)) | files SOLIDWORKS saved, exported, rendered or computed, and reports that quote its numbers |
| [`team/justin-solver/`](team/justin-solver) | copyright Justin; copied here with his permission | Justin's checkers solver |
| [`team/omar-vision/`](team/omar-vision) | copyright Omar; copied here with his permission | Omar's board and piece reader |
| [`team/tyrece-world-state/`](team/tyrece-world-state), [`voice/noise-tests/`](voice/noise-tests) | copyright Tyrece; copied here with his permission | Tyrece's board-to-robot coordinate converter and voice noise tests |
| [`checkers-game/justin/`](checkers-game/justin), [`checkers-game/omar/`](checkers-game/omar) | the same terms as the code they change | suggested changes to Justin's and Omar's code |
| [`tools/calibrate-camera/sample/`](tools/calibrate-camera/sample) | BSD-style, Aaron T. Becker's Robot Swarm Lab ([`LICENSE-original.txt`](tools/calibrate-camera/sample/LICENSE-original.txt)) | the sample photo and points from the course's MATLAB calibration package |

The SOLIDWORKS files were made on an education seat, which is licensed for non-commercial use;
that is why they are under a non-commercial license and why they keep that seat's marks.
Every part in `solidworks/` also exists in `parts/`, made from its spec without SOLIDWORKS,
under BSD-3-Clause.

The aluminum arm the ROT3U kits are built from was modeled by Addison Sears-Collins (6-DOF
robotic arm, 2020, automaticaddison.com). That model states no license, so none of its geometry
is in this repository; the studies use only box sizes and placements derived from it, with credit.

## Rules for adding files

1. Anything SOLIDWORKS saved, exported, rendered or computed goes under `solidworks/` and
   nowhere else: native files, its STEP / STL / 3MF exports, drawing PDFs, screenshots,
   and any table that holds its numbers.
2. A file derived from one of those is the same (a mesh from a SOLIDWORKS part, a cropped
   screenshot). A spec-made file opened and saved again in SOLIDWORKS is too.
3. Education marks on those files stay as they are.
4. Before committing: `python tools/origin_check.py --strict` (0 errors, 0 warnings). As a
   hook: `printf '#!/bin/sh\npython tools/origin_check.py --staged\n' > .git/hooks/pre-commit`.
