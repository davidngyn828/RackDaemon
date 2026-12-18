"""Smooth, acceleration-limited multi-joint moves (so payload on the trays never slides)."""
from __future__ import annotations

import numpy as np


def move_smooth(env, goals: dict[str, float], vmax: float = 0.25, tol: float = 0.002,
                min_duration: float = 1.0, timeout: float = 20.0) -> None:
    """Smoothstep every joint target from its current value to its goal, then wait to settle.
    Peak acceleration stays well under mu*g of the tray friction (0.5)."""
    c = env.ctrl
    start = {j: c.target[j] for j in goals}
    delta = max(abs(goals[j] - start[j]) for j in goals)
    dur = max(1.5 * delta / vmax, min_duration if delta > 1e-6 else 0.0)
    n = int(dur / env.m.opt.timestep)
    for i in range(1, n + 1):
        s = i / n
        s = s * s * (3 - 2 * s)
        for j, g in goals.items():
            c.target[j] = start[j] + (g - start[j]) * s
        env.step()
    for j, g in goals.items():
        c.target[j] = g
    ok = env.run_until(lambda: all(abs(c.q(j) - goals[j]) < tol and abs(c.qd(j)) < 0.005
                                   for j in goals), timeout)
    if not ok:
        err = {j: round(c.q(j) - goals[j], 4) for j in goals}
        raise TimeoutError(f"move did not settle: error {err}")
