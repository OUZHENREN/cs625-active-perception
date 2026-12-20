"""Unified Web Industrial HMI for CS625 Active Perception & Optical Assembly Cell."""

import os

# Force software OSMesa for headless MuJoCo offscreen rendering before mujoco is ever imported
# so background demo threads never hit WSL2/EGL cross-thread context crashes (EGLDisplay_pointer).
os.environ["MUJOCO_GL"] = "osmesa"
