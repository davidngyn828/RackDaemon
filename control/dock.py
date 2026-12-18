"""Docking a payload tray to the sled bay, and withdrawing with a grasped module.

Geometry (carriage frame): tray A (empty) centre y=-0.23, tray B (spare) y=+0.23, each 0.6 m long,
front end 0.67 m ahead of the carriage. Docked, the front end is 5 mm from the rack face and the
tray top is ~1 mm below the shelf, so a sled can slide shelf <-> tray.
"""
from __future__ import annotations

from sim import layout

from .motion import move_smooth

TRAY_Y = {"A": -0.23, "B": 0.23}
STANDOFF_XC = 0.25       # carriage x when backed off: tray fronts at 0.92 m, clear of the rack face (1.0)
                         # and of any protruding sled handle (0.96). Patrol/travel only from here.
DOCK_XC = 0.325          # carriage x when docked
CARRIAGE_DX = 0.2        # carriage x offset from the base body origin


def _carriage_z_target(u: int) -> float:
    return layout.slot_z(u) + 0.0005


def dock(env, tray: str, rack: int = 2, u: int = 18) -> None:
    c = env.ctrl
    base = env.m.body("base").pos
    # 1. Safe arm: gripper open, arm retracted (never travel with the arm over the rack).
    c.force_cmd.clear()
    move_smooth(env, {"finger_l": 0.0, "finger_r": 0.0, "arm_x": 0.0})
    # 2. Back off from the rack face if we're closer than the standoff.
    standoff_q = STANDOFF_XC - CARRIAGE_DX - base[0]
    if c.q("base_x") > standoff_q:
        move_smooth(env, {"base_x": standoff_q}, vmax=0.15)
    # 3. Line the chosen tray up with the bay: lateral, shuttle, height (twice: payload sag).
    goals = {"base_y": layout.RACK_Y[rack] - TRAY_Y[tray] - base[1], "arm_y": TRAY_Y[tray],
             "mast_z": _carriage_z_target(u) - base[2]}
    move_smooth(env, goals)
    err = _carriage_z_target(u) - float(env.d.body("carriage").xpos[2])
    if abs(err) > 3e-4:
        move_smooth(env, {"mast_z": c.q("mast_z") + err}, tol=0.0005)
    # 4. Creep forward until docked.
    move_smooth(env, {"base_x": DOCK_XC - CARRIAGE_DX - base[0]}, vmax=0.1)


def withdraw(env, distance: float, force_cap: float = 70.0) -> None:
    """Back the base off by `distance` while holding a grasped module. Force-capped."""
    c = env.ctrl
    g = c.gains["base_x"]
    old = g.fmax
    g.fmax = force_cap
    try:
        move_smooth(env, {"base_x": c.q("base_x") - distance}, vmax=0.06, tol=0.004)
    finally:
        g.fmax = old
