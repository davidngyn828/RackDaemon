"""Aisle navigation: drive the planar base to a position in front of a target."""
from __future__ import annotations


def drive_base_to(env, x: float | None = None, y: float | None = None,
                  tol: float = 0.003, timeout: float = 15.0) -> None:
    """Move base to world (x, y) of the base *body origin* offset (None = keep)."""
    c = env.ctrl
    x0 = env.m.body("base").pos[0]
    y0 = env.m.body("base").pos[1]
    if x is not None:
        c.target["base_x"] = x - x0
    if y is not None:
        c.target["base_y"] = y - y0

    def arrived():
        return (abs(c.q("base_x") - c.target["base_x"]) < tol
                and abs(c.q("base_y") - c.target["base_y"]) < tol
                and abs(c.qd("base_x")) < 0.01 and abs(c.qd("base_y")) < 0.01)

    if not env.run_until(arrived, timeout):
        raise TimeoutError("base did not reach target")
