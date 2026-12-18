import pytest
from fastapi.testclient import TestClient

from control.extract_sled import ForceLimitExceeded
from dcim_mock.main import app, state
from sim.aisle_env import AisleEnv
from sim.run_milestone1 import RACK, U, run


@pytest.fixture()
def http():
    state.reset()
    return TestClient(app)


def test_led_follows_dcim_fault(http):
    env = AisleEnv()
    assert env.led_color() == "green"
    http.post("/faults", json={"rack": RACK, "u_slot": U, "led": "red"})
    env.set_led(http.get(f"/racks/{RACK}/slots/{U}").json()["led"])
    assert env.led_color() == "red"


def test_sled_stays_latched_without_robot():
    env = AisleEnv()
    env.step(1500)  # 3 s of sim
    assert env.sled_extension < 1e-3


def test_robot_extracts_sled_within_force_limit(http):
    env = AisleEnv()
    res = run(http, env)
    assert env.led_color() == "red"
    assert res.final_extension >= 0.35
    assert 20 < res.latch_release_force < 70   # a real detent had to be overcome
    assert res.peak_pull_force <= 70.0 + 1e-6  # never exceeds the arm force cap


def test_low_force_cap_backs_off_and_sled_stays_latched(http):
    env = AisleEnv()
    with pytest.raises(ForceLimitExceeded):
        run(http, env, force_cap=15.0)
    assert env.sled_extension < 0.03           # still latched
    assert abs(env.ctrl.last_force["arm_x"]) < 15.0 + 1e-6
