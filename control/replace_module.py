"""Skill: hot-swap the module in a sled slot.

extract (force-limited) -> swap module (abstracted, see AisleEnv.swap_module)
-> push the sled back in until the detent latches -> release and retract.
"""
from __future__ import annotations

from dataclasses import dataclass

from .extract_sled import ExtractResult, ForceLimitExceeded, _move, extract_sled


@dataclass
class ReplaceResult:
    extract: ExtractResult
    insert_peak_force: float
    final_extension: float


def insert_sled(env, push_speed: float = 0.04, seated_tol: float = 0.002) -> float:
    """Push the grasped sled home. Returns peak push force. Raises on a jam."""
    c = env.ctrl
    cap = c.gains["arm_x"].fmax
    lead_cap = 1.5 * cap / c.gains["arm_x"].kp
    dt = env.m.opt.timestep
    peak, sat, ext_at_sat = 0.0, 0, env.sled_extension
    while env.sled_extension > seated_tol:
        c.target["arm_x"] = min(c.target["arm_x"] + push_speed * dt, c.q("arm_x") + lead_cap)
        env.step()
        f = abs(c.last_force["arm_x"])
        peak = max(peak, f)
        sat = sat + 1 if f >= 0.98 * cap else 0
        if sat == 1:
            ext_at_sat = env.sled_extension
        if sat * dt > 0.5:
            if ext_at_sat - env.sled_extension >= 0.0005:
                sat = 0
                continue
            c.force_cmd.clear()
            c.hold_here()
            c.target["finger_l"] = c.target["finger_r"] = 0.0
            env.step(250)
            raise ForceLimitExceeded(f"insert jammed at {cap:.0f} N, sled {env.sled_extension*100:.1f} cm out")
        if env.d.time > 120:
            raise TimeoutError("insert took too long")
    c.target["arm_x"] = c.q("arm_x")
    env.step(100)
    return peak


def replace_module(env, rack: int, u: int, **extract_kw) -> ReplaceResult:
    c = env.ctrl
    ext = extract_sled(env, release=False, **extract_kw)
    env.swap_module(rack, u)           # bench-side swap: abstracted, nothing is teleported
    env.step(250)
    peak = insert_sled(env)
    # Release: open fingers, then retract the arm clear of the rack.
    c.force_cmd.clear()
    _move(env, "finger_l", 0.0)
    _move(env, "finger_r", 0.0)
    _move(env, "arm_x", 0.0)
    return ReplaceResult(ext, peak, env.sled_extension)
