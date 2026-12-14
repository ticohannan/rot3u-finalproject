"""Arm precision study (DD-PREC): how exactly a ROT3U arm can put its gripper somewhere, measured with
its own gripper camera looking at a printed AprilTag board.

    targets     printable AprilTag board and chessboard; camera pose from one frame (PoseMeter)
    intrinsics  camera calibration from a printed chessboard
    kinecal     camera mount on the gripper, board position and joint offsets from many arm poses
    ik          inverse kinematics for choosing measurement poses
    trials      measurement runs: kinematic-calibration poses, repeatability with arrival directions; statistics
    simcam      simulated gripper camera seeing the board (tests, PORT = "SIM")
    session     the notebook's camera, serial link and named poses, safe to switch on and off; button panel
    playmat     the checkers play mat as the camera's target, placed where the game expects it
    follow      block and ball following; followpanel: its start / pause / stop panel; colorcal: object color
    gripper     the jaws as numbers: gap against pulse, where the tips are, their lowest point
    piecevision where a checkers piece is, on the mat or in the jaws, from one picture
    pickplace   picking up, carrying and releasing pieces on the play mat, measured at every step
    simpiece    checkers pieces for the simulated arm

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
__version__ = "0.9.23"
