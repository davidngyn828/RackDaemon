"""Milestone 3: the module swap is physical (no abstraction, no teleporting)."""
import numpy as np
import pytest

from control.dock import STANDOFF_XC
from control.extract_sled import ForceLimitExceeded
from control.replace_module import replace_module


@pytest.fixture()
def env():
    from sim.aisle_env import AisleEnv
    e = AisleEnv()
    yield e
    e.close()


class StepWatch:
    """Records the largest single-step displacement of each module (teleport detector)."""
    def __init__(self, env):
        self.env, self.max_step = env, {"sled": 0.0, "spare": 0.0}
        self._orig, self._last = env.step, {n: env.module_pos(n) for n in self.max_step}
        env.step = self._step

    def _step(self, n=1):
        for _ in range(n):
            self._orig(1)
            for k in self.max_step:
                p = self.env.module_pos(k)
                self.max_step[k] = max(self.max_step[k], float(np.linalg.norm(p - self._last[k])))
                self._last[k] = p


def test_initial_state_is_physically_stable(env):
    env.step(1000)
    assert abs(env.extension("sled")) < 1e-3                  # latched in the bay
    car = env.d.body("carriage").xpos
    sp = env.module_pos("spare")
    assert abs(sp[1] - (car[1] + 0.23)) < 0.01                # resting on tray B
    assert abs(sp[2] - (car[2] - 0.0015)) < 0.003


def test_swap_is_physical_and_leaves_spare_latched(env):
    env.set_led("red", 2, 18)
    w = StepWatch(env)
    res = replace_module(env, 2, 18)
    # No teleporting: a module never moves more than ~1 cm in a 2 ms step (5 m/s).
    assert max(w.max_step.values()) < 0.01, w.max_step
    # Spare seated in the bay, green, and stays put (detent + stop).
    assert abs(res.installed_extension) < 0.004
    env.step(1500)
    assert abs(env.extension("spare")) < 0.004
    assert env.led_color(module="spare") == "green"
    # Faulty module is stowed on tray A, riding on the robot.
    car = env.d.body("carriage").xpos
    sled = env.module_pos("sled")
    assert abs(sled[1] - (car[1] - 0.23)) < 0.02
    assert abs(sled[2] - (car[2] - 0.0015)) < 0.004
    assert 0.07 < sled[0] - car[0] < 0.67
    assert env.led_color(2, 18) == "red"


def test_swap_has_real_latch_forces(env):
    res = replace_module(env, 2, 18)
    assert 20 < res.extract.latch_release_force < 70          # detent yielded on removal
    assert res.insert_peak_force < 70                         # and on insertion


def test_low_force_cap_aborts_before_anything_is_swapped(env):
    with pytest.raises(ForceLimitExceeded):
        replace_module(env, 2, 18, force_cap=15.0)
    assert env.extension("sled") < 0.03                        # faulty module still latched in bay
    car = env.d.body("carriage").xpos
    assert abs(env.module_pos("spare")[1] - (car[1] + 0.23)) < 0.02   # spare never left tray B
    assert env.ctrl.gains["arm_x"].fmax == 15.0


def test_robot_ends_at_standoff_clear_of_rack(env):
    replace_module(env, 2, 18)
    assert abs(env.d.body("carriage").xpos[0] - STANDOFF_XC) < 0.01
