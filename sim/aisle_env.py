"""MuJoCo aisle environment: model + data + controller + convenience readouts."""
from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np

from control.impedance_arm import ImpedanceController

SCENE = Path(__file__).parent / "scenes" / "aisle.xml"

LED_RGBA = {
    "off": (0.1, 0.1, 0.1, 1),
    "green": (0, 1, 0, 1),
    "amber": (1, 0.65, 0, 1),
    "red": (1, 0, 0, 1),
}


class AisleEnv:
    def __init__(self, scene: Path = SCENE):
        self.m = mujoco.MjModel.from_xml_path(str(scene))
        self.d = mujoco.MjData(self.m)
        self.ctrl = ImpedanceController(self.m, self.d)
        self._led_site = self.m.site("sled_led").id
        self.t0_wall = None
        self.viewer = None
        self.reset()

    # -- lifecycle ----------------------------------------------------------
    def reset(self, mast_z: float = 0.6) -> None:
        mujoco.mj_resetData(self.m, self.d)
        # Initial pose only (the one place qpos is set directly): mast raised.
        self.d.qpos[self.m.joint("mast_z").qposadr[0]] = mast_z
        mujoco.mj_forward(self.m, self.d)
        self.ctrl = ImpedanceController(self.m, self.d)
        self.set_led("green")

    def step(self, n: int = 1) -> None:
        for _ in range(n):
            self.ctrl.command()
            mujoco.mj_step(self.m, self.d)
        if self.viewer is not None:
            self.viewer.sync()

    def run_until(self, cond, timeout: float = 10.0, check_every: int = 5) -> bool:
        """Step until cond() is true; returns False on sim-time timeout."""
        t_end = self.d.time + timeout
        while self.d.time < t_end:
            self.step(check_every)
            if cond():
                return True
        return False

    # -- LED ----------------------------------------------------------------
    def set_led(self, color: str) -> None:
        self.m.site_rgba[self._led_site] = LED_RGBA[color]

    def led_color(self) -> str:
        rgba = self.m.site_rgba[self._led_site]
        return min(LED_RGBA, key=lambda k: float(np.sum((np.array(LED_RGBA[k]) - rgba) ** 2)))

    # -- readouts (ground truth; perception will replace these later) -------
    @property
    def sled_extension(self) -> float:
        return float(self.d.qpos[self.m.joint("sled_slide").qposadr[0]])

    def site(self, name: str) -> np.ndarray:
        return self.d.site(name).xpos.copy()

    def locate_handle(self) -> np.ndarray:
        return self.site("handle_site")

    def hand_pos(self) -> np.ndarray:
        return self.site("hand_site")

    def launch_viewer(self):
        import mujoco.viewer  # on macOS run under `mjpython`
        self.viewer = mujoco.viewer.launch_passive(self.m, self.d)
        return self.viewer
