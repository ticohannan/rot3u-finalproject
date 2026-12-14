# Vision

Where the camera code for the checkers robot is. The camera is a USB board on the gripper (the
ELP-USBFHD01M-L21 on [`elp_camera_bracket_20`](../parts/camera-brackets/elp_camera_bracket_20); earlier
the HBVCAM 3M1917 V22, see [`../parts/README.md`](../parts/README.md) for why it was replaced).

| What | Where |
| --- | --- |
| Camera and color picker (Jupyter): lists the cameras and their modes, measures the real frame rate, and reads colors under a draggable crosshair in RGB and HSV with ready-made OpenCV `inRange` limits, to set the color thresholds for blocks and pieces | [`camera-color-picker/`](camera-color-picker/README.md) (copied from [ticohannan/camera-color-picker](https://github.com/ticohannan/camera-color-picker), commit 049873f) |
| Camera calibration from one photo of a checkerboard: camera position, focal length, lens distortion, pixel-to-table map; MATLAB and Python export | [`../tools/calibrate-camera/`](../tools/calibrate-camera/README.md) |
| Lens calibration of the ELP camera on the arm, mat search, piece finding with the camera on the gripper | [`../studies/arm-precision/`](../studies/arm-precision/README.md) (`armprec`, notebooks) |
| Board reader from a fixed camera (AprilTags at the corners, piece colors) | [`../team/omar-vision/`](../team/omar-vision) (Omar) and [`../checkers-game/omar/`](../checkers-game/omar/README.md) (occupancy string) |
| Block tracking with the gripper camera (Robot Demo 4), camera diagnostics | [`../demo4/`](../demo4/README.md) |
| Play mat with AprilTags, square and row numbers | [`../tools/apriltag-checkerboard/`](../tools/apriltag-checkerboard/README.md) |
