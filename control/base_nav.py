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


def aim_camera(env, y: float, cam_z: float, timeout: float = 30.0) -> None:
    """Position the mast camera at world lateral position `y` and height `cam_z` (smoothly: the
    payload on the trays must not slide). The arm must be retracted and the base at standoff.
    The shuttle goes to the middle so the camera view is symmetric."""
    from .motion import move_smooth

    c = env.ctrl
    cam_dz = float(env.d.cam("mast_cam").xpos[2]) - c.q("mast_z")
    move_smooth(env, {"base_y": y - env.m.body("base").pos[1], "mast_z": cam_z - cam_dz},
                vmax=0.4, timeout=timeout)
