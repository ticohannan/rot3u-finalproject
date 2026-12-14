"""Gravity torque and backlash-flip model for ROT3U arms (DD-GRAV).

Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
from .model import ArmModel
from .backlash import predict_error, loaded_face, corrected_command

__version__ = "0.1.0"
__all__ = ["ArmModel", "predict_error", "loaded_face", "corrected_command", "__version__"]
