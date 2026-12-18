import json

import numpy as np
import pytest

from control.base_nav import aim_camera
from dcim_mock.main import app, state
from fastapi.testclient import TestClient
from perception.anomaly_detector import ClassicalDetector
from perception.pose_estimator import SlotLocator
from sim import layout
from sim.aisle_env import AisleEnv
from sim.fault_injector import inject_fault


@pytest.fixture(scope="module")
def env():
    return AisleEnv()


@pytest.fixture()
def http():
    state.reset()
    return TestClient(app)


def test_locator_projection_matches_rendered_led(env):
    env.reset()
    env.set_led("red", 2, 18)
    aim_camera(env, layout.RACK_Y[2], layout.slot_z(18))
    f = env.camera_frame()
    ys, xs = np.where((f.rgb[..., 0] > 170) & (f.rgb[..., 1] < 70) & (f.rgb[..., 2] < 70))
    px, py = SlotLocator().project(f, layout.led_point(2, 18))
    assert abs(xs.mean() - px) < 3 and abs(ys.mean() - py) < 3


def test_clean_aisle_has_no_faults(env, http):
    env.reset()
    det = ClassicalDetector()
    for z in (0.45, 0.95, 1.45, 1.9):
        aim_camera(env, layout.RACK_Y[2], z)
        assert det.detect(env.camera_frame()) == []


def test_detects_fault_as_structured_json(env, http):
    env.reset()
    inject_fault(http, env, 2, 18, led="red")
    aim_camera(env, layout.RACK_Y[2], layout.slot_z(18))
    reports = ClassicalDetector().detect(env.camera_frame())
    assert len(reports) == 1
    j = json.loads(reports[0].to_json())
    assert (j["rack"], j["u_slot"]) == (2, 18)
    assert j["fault"] == "amber_led_module_failure"
    assert j["recommended_action"] == "extract_and_replace_module"
    assert j["confidence"] > 0.85


def test_led_without_heat_is_lower_confidence(env, http):
    env.reset()
    inject_fault(http, env, 2, 18, led="amber")
    env.set_slot_temp(2, 18, layout.AMBIENT_C)      # no thermal corroboration
    aim_camera(env, layout.RACK_Y[2], layout.slot_z(18))
    (r,) = ClassicalDetector().detect(env.camera_frame())
    assert r.confidence <= 0.85


def test_fault_in_neighbour_rack_is_attributed_correctly(env, http):
    env.reset()
    inject_fault(http, env, 3, 30, led="red")
    aim_camera(env, layout.RACK_Y[3], layout.slot_z(30))
    reports = ClassicalDetector().detect(env.camera_frame())
    assert [(r.rack, r.u_slot) for r in reports] == [(3, 30)]


def test_healthy_check(env, http):
    env.reset()
    det = ClassicalDetector()
    aim_camera(env, layout.RACK_Y[2], layout.slot_z(18))
    assert det.slot_is_healthy(env.camera_frame(), 2, 18)[0]
    env.set_led("amber", 2, 18)
    assert not det.slot_is_healthy(env.camera_frame(), 2, 18)[0]
