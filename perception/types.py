from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field

import numpy as np


@dataclass
class Frame:
    """One synchronised RGB + thermal capture with the camera pose (from odometry)."""
    rgb: np.ndarray            # (H, W, 3) uint8
    thermal: np.ndarray        # (H, W) float32, deg C
    cam_pos: np.ndarray        # (3,) world
    cam_mat: np.ndarray        # (3, 3) camera->world rotation, MuJoCo convention (x right, y up, looks -z)
    fovy_deg: float


@dataclass
class SlotObservation:
    rack: int
    u_slot: int
    led: str | None            # "green" | "amber" | "red" | None if no LED seen
    led_area_px: int
    temp_c: float | None       # hottest thermal pixel attributed to this slot


@dataclass
class FaultReport:
    rack: int
    u_slot: int
    fault: str
    recommended_action: str
    confidence: float
    evidence: dict = field(default_factory=dict)

    def to_json(self) -> str:
        return json.dumps(asdict(self))
