"""Map image pixels to (rack, U-slot) using the digital twin and the camera pose.

The robot knows the aisle layout a priori (sim/layout.py) and its camera pose from
odometry, so we project every slot's LED/face into the image and assign detections to
the nearest projection. (A real deployment would refine the pose with rack fiducials.)
"""
from __future__ import annotations

import numpy as np

from sim import layout

from .types import Frame


class SlotLocator:
    def __init__(self):
        self.slots = layout.all_slots()
        self._led = np.array([layout.led_point(*s) for s in self.slots])
        self._face = np.array([layout.face_point(*s) for s in self.slots])

    @staticmethod
    def _project(frame: Frame, pts: np.ndarray):
        h, w = frame.rgb.shape[:2]
        f = (h / 2) / np.tan(np.radians(frame.fovy_deg) / 2)
        pc = (pts - frame.cam_pos) @ frame.cam_mat          # rows: points in camera frame
        depth = -pc[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            px = w / 2 + f * pc[:, 0] / depth
            py = h / 2 - f * pc[:, 1] / depth
        ok = (depth > 0.05) & (px >= 0) & (px < w) & (py >= 0) & (py < h)
        return px, py, ok

    def project(self, frame: Frame, world_pt) -> tuple[float, float] | None:
        px, py, ok = self._project(frame, np.asarray(world_pt, float)[None])
        return (float(px[0]), float(py[0])) if ok[0] else None

    def nearest_slot(self, frame: Frame, x: float, y: float, kind: str = "led",
                     max_px: float = 14.0) -> tuple[int, int] | None:
        pts = self._led if kind == "led" else self._face
        px, py, ok = self._project(frame, pts)
        d = np.where(ok, np.hypot(px - x, py - y), np.inf)
        i = int(np.argmin(d))
        return self.slots[i] if d[i] <= max_px else None

    def visible_slots(self, frame: Frame) -> list[tuple[int, int]]:
        _, _, ok = self._project(frame, self._led)
        return [s for s, k in zip(self.slots, ok) if k]
