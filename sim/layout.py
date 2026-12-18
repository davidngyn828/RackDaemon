"""Digital-twin layout: the geometry the robot is assumed to know a priori.

Shared by the scene generator (sim/scenes/build_aisle.py) and perception, so the
scene and the robot's model of it cannot drift apart.
"""
from __future__ import annotations

import numpy as np

U_HEIGHT = 0.04445          # 1U in metres
FLOOR = 0.1                 # z of the rack's lowest slot edge
NUM_U = 42
RACK_Y = {1: -0.6, 2: 0.0, 3: 0.6, 4: 1.2}   # rack centre y (aisle runs along y)
FACE_X = 1.0                # rack front plane (x)
LED_DY = 0.19               # status LED offset from rack centre line
SLED_SLOT = (2, 18)         # (rack, U) of the interactive sled
AMBIENT_C = 28.0            # matches dcim_mock.rack_state.AMBIENT_C


def slot_z(u: int) -> float:
    return FLOOR + (u - 0.5) * U_HEIGHT


def face_point(rack: int, u: int) -> np.ndarray:
    return np.array([FACE_X, RACK_Y[rack], slot_z(u)])


def led_point(rack: int, u: int) -> np.ndarray:
    return np.array([FACE_X, RACK_Y[rack] + LED_DY, slot_z(u)])


def all_slots():
    return [(r, u) for r in RACK_Y for u in range(1, NUM_U + 1)]
