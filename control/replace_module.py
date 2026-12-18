"""Skill: physically hot-swap the module in a sled slot.

  dock tray A -> grasp handle -> pull (force-limited, through the detent) -> back the base off so
  the faulty sled rides fully onto tray A -> release -> dock tray B (spare) -> grasp the spare ->
  push it into the bay (through the detent, onto the stop) -> release -> back off.

Every module movement is contact physics. The faulty sled stays on tray A (stowed on the robot).
"""
from __future__ import annotations

from dataclasses import dataclass

from .dock import CARRIAGE_DX, STANDOFF_XC, dock, withdraw
from .extract_sled import ExtractResult, ForceLimitExceeded, extract_sled, grasp, release
from .motion import move_smooth

CLEAR_EXTENSION = 0.58      # sled rear is this far out => clear of the rack face (0.5 m sled + margin)


class SwapError(RuntimeError):
    """The swap finished but the physical end state is wrong (e.g. spare not seated)."""


SEATED_TOL = 0.004          # |extension| below this = seated against the stop


@dataclass
class ReplaceResult:
    extract: ExtractResult
    insert_peak_force: float
    removed_extension: float     # how far the faulty sled ended up from its seat
    installed_extension: float   # how far the spare ended up from its seat (0 = seated)


def insert_sled(env, module: str = "spare", push_speed: float = 0.04, seated_tol: float = 0.002) -> float:
    """Push the grasped module home. Returns peak push force. Raises on a jam."""
    c = env.ctrl
    cap = c.gains["arm_x"].fmax
    lead_cap = 1.5 * cap / c.gains["arm_x"].kp
    dt = env.m.opt.timestep
    peak, sat, ext_at_sat = 0.0, 0, env.extension(module)
    while env.extension(module) > seated_tol:
        c.target["arm_x"] = min(c.target["arm_x"] + push_speed * dt, c.q("arm_x") + lead_cap)
        env.step()
        f = abs(c.last_force["arm_x"])
        peak = max(peak, f)
        sat = sat + 1 if f >= 0.98 * cap else 0
        if sat == 1:
            ext_at_sat = env.extension(module)
        if sat * dt > 0.5:
            if ext_at_sat - env.extension(module) >= 0.0005:
                sat = 0
                continue
            c.force_cmd.clear()
            c.hold_here()
            c.target["finger_l"] = c.target["finger_r"] = 0.0
            env.step(250)
            raise ForceLimitExceeded(f"insert jammed at {cap:.0f} N, {env.extension(module)*100:.1f} cm from seat")
        if env.d.time > 900:
            raise TimeoutError("insert took too long")
    c.target["arm_x"] = c.q("arm_x")
    env.step(100)
    return peak


def replace_module(env, rack: int, u: int, **extract_kw) -> ReplaceResult:
    c = env.ctrl
    # --- remove the faulty module onto tray A ---
    ext = extract_sled(env, release=False, **extract_kw)
    withdraw(env, CLEAR_EXTENSION - env.extension("sled") + 0.02)
    removed = env.extension("sled")
    release(env)
    # --- install the spare from tray B ---
    dock(env, "B", rack, u)
    grasp(env, "spare")
    peak = insert_sled(env, "spare")
    release(env)
    # --- back off so the camera has a clear view ---
    move_smooth(env, {"base_x": STANDOFF_XC - CARRIAGE_DX - env.m.body("base").pos[0]}, vmax=0.15)
    installed = env.extension("spare")
    if abs(installed) > SEATED_TOL:
        raise SwapError(f"spare not seated: {installed*100:.1f} cm from seat")
    if removed < CLEAR_EXTENSION - 0.05:
        raise SwapError(f"faulty module not clear of the rack ({removed*100:.0f} cm)")
    return ReplaceResult(ext, peak, removed, installed)
