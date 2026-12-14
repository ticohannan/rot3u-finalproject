# SOLIDWORKS parts

Files in this folder were created with SOLIDWORKS Student Edition for educational purposes.
They carry that seat's education marks and are provided for non-commercial, educational use
only (CC BY-NC 4.0, see [`LICENSE`](LICENSE) in this folder). For any other use, take the
equivalent files outside this folder: they were produced without SOLIDWORKS and are
BSD-3-Clause. SOLIDWORKS is a trademark of Dassault Systèmes SolidWorks Corp.; this project
is not affiliated with or endorsed by it.

## What is here

One folder per part in [`parts/`](parts). Each holds what SOLIDWORKS saved or exported for that
part, plus the build report:

| File | What it is |
| --- | --- |
| `<part>.SLDPRT` | Native part (SOLIDWORKS 2025 or newer). Every size is a Global Variable (Tools > Equations), so the part can be edited like a hand-drawn one |
| `<part>.step` | STEP exported by SOLIDWORKS |
| `<part>.3mf`, `*_print.json` | Print file meshed from the SOLIDWORKS part, and its checks (orientation, extents, bed contact) |
| `preview.png` | Picture of the part |
| `report.md` | Requirement-by-requirement build report: what was asked, how it was met, the measured value; assumptions; open questions |

| Part | Open copy (BSD-3-Clause) |
| --- | --- |
| `gripper_camera_bracket` (HBVCAM, upright) | [`parts/camera-brackets/gripper_camera_bracket`](../parts/camera-brackets/gripper_camera_bracket) |
| `gripper_camera_bracket_45` (HBVCAM, 45°) | [`parts/camera-brackets/gripper_camera_bracket_45`](../parts/camera-brackets/gripper_camera_bracket_45) |
| `elp_camera_bracket` (ELP, upright) | [`parts/camera-brackets/elp_camera_bracket`](../parts/camera-brackets/elp_camera_bracket) |
| `elp_camera_bracket_20` (ELP, 20°; 15° and 25° print files too) | [`parts/camera-brackets/elp_camera_bracket_20`](../parts/camera-brackets/elp_camera_bracket_20) |
| `pinch_bracket_frame`, `pinch_bracket_clip`, `pinch_bracket_fit_coupon` (Mega and PCA9685 mount) | [`parts/controller-mount/`](../parts/controller-mount) |
| `checker_s40` (stackable checker; printing notes in its `README.md`) | [`parts/checkers/checker_s40`](../parts/checkers/checker_s40) |

What each part is for, and why it changed between versions: [`../parts/README.md`](../parts/README.md).
