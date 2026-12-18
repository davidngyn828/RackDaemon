"""Force-limited joint impedance control.

Every joint is driven by a motor whose force is  F = clip(kp*(q* - q) - kd*qd, ±fmax).
The clip is the zero-damage limit: a misaligned connector or a latch that will
not yield can never be loaded beyond `fmax`. Fingers can also be driven in pure
force mode (constant squeeze).
"""
from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass
class Gains:
    kp: float
    kd: float
    fmax: float
    ki: float = 0.0        # optional integral gain (N/(m*s)); removes static payload sag
    imax: float = 100.0    # integral clamp (N)


DEFAULT_GAINS: dict[str, Gains] = {
    "base_x": Gains(5000, 500, 400),
    "base_y": Gains(5000, 500, 400),
    "mast_z": Gains(20000, 1500, 400, ki=60000),   # stiff + integral: carries the spare + trays
    "arm_y": Gains(3000, 300, 200),
    "arm_x": Gains(1000, 80, 70),      # 70 N hard cap on arm push/pull
    "finger_l": Gains(200, 5, 40),
    "finger_r": Gains(200, 5, 40),
}


class ImpedanceController:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData,
                 gains: dict[str, Gains] | None = None):
        self.m, self.d = model, data
        self.gains = {k: Gains(**vars(v)) for k, v in (gains or DEFAULT_GAINS).items()}
        self.joints = list(self.gains)
        self._qadr = {j: model.joint(j).qposadr[0] for j in self.joints}
        self._vadr = {j: model.joint(j).dofadr[0] for j in self.joints}
        self._act = {j: model.actuator(f"a_{j}").id for j in self.joints}
        self.target = {j: float(data.qpos[self._qadr[j]]) for j in self.joints}
        self.force_cmd: dict[str, float] = {}   # joint -> constant force (N), overrides PD
        self.last_force = {j: 0.0 for j in self.joints}
        self._int = {j: 0.0 for j in self.joints}

    def q(self, j: str) -> float:
        return float(self.d.qpos[self._qadr[j]])

    def qd(self, j: str) -> float:
        return float(self.d.qvel[self._vadr[j]])

    def hold_here(self) -> None:
        """Retarget every PD joint to where it is now (used after an abort)."""
        for j in self.joints:
            self.target[j] = self.q(j)

    def command(self) -> None:
        """Write motor forces for this step. Call once before each mj_step."""
        for j, g in self.gains.items():
            if j in self.force_cmd:
                f = self.force_cmd[j]
            else:
                err = self.target[j] - self.q(j)
                if g.ki:
                    self._int[j] = float(np.clip(self._int[j] + g.ki * err * self.m.opt.timestep,
                                                 -g.imax, g.imax))
                f = g.kp * err - g.kd * self.qd(j) + self._int[j]
            f = float(np.clip(f, -g.fmax, g.fmax))
            self.last_force[j] = f
            self.d.ctrl[self._act[j]] = f
