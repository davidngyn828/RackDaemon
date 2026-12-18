"""Skill: dock a tray, grasp a sled handle, and pull the sled out, force-limited."""
from __future__ import annotations

from dataclasses import dataclass

from sim import layout

from .dock import dock


class ForceLimitExceeded(RuntimeError):
    """The pull hit the force cap without the sled moving; the robot backed off."""


@dataclass
class ExtractResult:
    final_extension: float
    peak_pull_force: float
    latch_release_force: float  # peak pull force while the detent yields (first 5 cm)


def _move(env, joint: str, value: float, tol: float = 0.002, timeout: float = 10.0):
    env.ctrl.target[joint] = value
    ok = env.run_until(lambda: abs(env.ctrl.q(joint) - value) < tol
                       and abs(env.ctrl.qd(joint)) < 0.005, timeout)
    if not ok:
        raise TimeoutError(f"{joint} did not reach {value:.3f}")


def grasp(env, module: str, grip_force: float = 30.0) -> None:
    """Reach the (docked, aligned) hand over `module`'s handle and squeeze it."""
    c = env.ctrl
    handle = env.locate_handle(module)
    hand = env.hand_pos()
    assert abs(handle[1] - hand[1]) < 0.01 and abs(handle[2] - hand[2]) < 0.006, \
        f"hand not aligned with {module} handle: dy={handle[1]-hand[1]:.3f} dz={handle[2]-hand[2]:.3f}"
    # Reach: slide the open fingers over the handle (fingers span hand .. hand+0.06).
    _move(env, "arm_x", c.q("arm_x") + (handle[0] - 0.02 - hand[0]))
    # Ramp the squeeze so the fingers close gently (no tunnelling through the handle).
    ramp_steps = 150
    for i in range(1, ramp_steps + 1):
        c.force_cmd["finger_l"] = c.force_cmd["finger_r"] = grip_force * i / ramp_steps
        env.step()
    env.step(150)


def release(env) -> None:
    """Open the gripper and pull the arm back clear."""
    env.ctrl.force_cmd.clear()
    _move(env, "finger_l", 0.0)
    _move(env, "finger_r", 0.0)
    _move(env, "arm_x", 0.0)


def extract_sled(env, extension_goal: float = 0.35, pull_speed: float = 0.04,
                 grip_force: float = 30.0, force_cap: float | None = None,
                 release: bool = True, module: str = "sled") -> ExtractResult:
    c = env.ctrl
    if force_cap is not None:
        c.gains["arm_x"].fmax = force_cap
    cap = c.gains["arm_x"].fmax

    handle = env.locate_handle(module)

    # 1. Dock tray A (the empty one) to the bay; this also opens the gripper and retracts the arm.
    dock(env, "A", *layout.SLED_SLOT)
    grasp(env, module, grip_force)

    # 4. Pull: ramp the arm target back; force is clipped at `cap` by the controller.
    kp = c.gains["arm_x"].kp
    lead_cap = 1.5 * cap / kp
    x_start = env.extension(module)
    peak = latch_release = 0.0
    saturated_steps = 0
    ext_at_sat = x_start
    dt = env.m.opt.timestep
    while env.extension(module) < extension_goal:
        c.target["arm_x"] = max(c.target["arm_x"] - pull_speed * dt, c.q("arm_x") - lead_cap)
        env.step()
        f = abs(c.last_force["arm_x"])
        peak = max(peak, f)
        if env.extension(module) - x_start < 0.05:
            latch_release = peak
        saturated_steps = saturated_steps + 1 if f >= 0.98 * cap else 0
        if saturated_steps == 1:
            ext_at_sat = env.extension(module)
        if saturated_steps * dt > 0.5:
            if env.extension(module) - ext_at_sat >= 0.0005:
                saturated_steps = 0   # still progressing: not a stall
                continue
            # Latch won't yield below the cap: release and hold position.
            c.force_cmd.clear()
            c.hold_here()
            c.target["finger_l"] = c.target["finger_r"] = 0.0   # open the gripper
            env.step(250)
            raise ForceLimitExceeded(f"pull saturated at {cap:.0f} N; sled still latched")
        if env.d.time > 60:
            raise TimeoutError("pull took too long")
    # Hold the sled at the goal; release the grip unless the caller continues (e.g. to re-insert).
    c.target["arm_x"] = c.q("arm_x")
    env.step(200)
    if release:
        c.force_cmd.clear()
        env.step(100)
    return ExtractResult(env.extension(module), peak, latch_release)
