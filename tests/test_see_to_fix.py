import pytest
from fastapi.testclient import TestClient

from dcim_mock.main import app, state
from planner.safety_gate import CONFIDENCE_THRESHOLD, DenyAllApprover, ScriptedApprover, needs_hitl
from planner.see_to_fix_bt import Context, run_see_to_fix
from sim import layout
from sim.aisle_env import AisleEnv
from sim.fault_injector import inject_fault


@pytest.fixture()
def http():
    state.reset()
    return TestClient(app)


@pytest.fixture()
def env():
    e = AisleEnv()
    yield e
    e.close()


def test_needs_hitl_rules():
    assert needs_hitl(0.99, "extract_and_replace_module") is None
    assert needs_hitl(CONFIDENCE_THRESHOLD, "extract_and_replace_module")   # must be strictly above
    assert needs_hitl(0.2, "extract_and_replace_module")
    assert needs_hitl(0.99, "toggle_breaker")                               # high risk: always


def test_clean_aisle_patrol_finds_nothing(env, http):
    out = run_see_to_fix(Context(env, http))
    assert out.status == "clean"
    assert env.sled_extension < 1e-3


def test_end_to_end_repair(env, http):
    inject_fault(http, env, 2, 18, led="red")
    out = run_see_to_fix(Context(env, http))
    assert out.status == "repaired", out.log
    assert (out.fault.rack, out.fault.u_slot) == (2, 18)
    assert abs(env.extension("spare")) < 0.004                             # spare seated in the bay
    assert env.led_color(module="spare") == "green"
    car = env.d.body("carriage").xpos                                      # faulty one is stowed on tray A
    assert env.led_color(2, 18) == "red" and abs(env.module_pos("sled")[1] - (car[1] - 0.23)) < 0.02
    assert http.get("/racks/2/slots/18/status").json()["status"] == "healthy"
    assert http.get("/tickets").json() == []                               # ticket closed


def test_low_confidence_pauses_for_operator_who_denies(env, http):
    inject_fault(http, env, 2, 18, led="amber")
    env.set_slot_temp(2, 18, layout.AMBIENT_C)                             # LED only -> conf 0.6
    ap = ScriptedApprover(approve=False, delay_polls=2)
    out = run_see_to_fix(Context(env, http, approver=ap))
    assert out.status == "aborted" and out.reason == "hitl_denied"
    assert len(ap.requests) == 1 and ap.requests[0].confidence <= CONFIDENCE_THRESHOLD
    assert env.sled_extension < 1e-3                                       # robot never touched it
    assert env.led_color(2, 18) == "amber"
    assert http.get("/racks/2/slots/18").json()["drained"] is False       # not even drained


def test_low_confidence_proceeds_when_operator_approves(env, http):
    inject_fault(http, env, 2, 18, led="amber")
    env.set_slot_temp(2, 18, layout.AMBIENT_C)
    ap = ScriptedApprover(approve=True, delay_polls=1)
    out = run_see_to_fix(Context(env, http, approver=ap))
    assert out.status == "repaired", out.log
    assert len(ap.requests) == 1


def test_fault_unknown_to_dcim_is_not_trusted(env, http):
    # Physically visible fault, but DCIM has no ticket -> penalised -> HITL -> default denies.
    env.set_led("red", 2, 18)
    env.set_slot_temp(2, 18, 55.0)
    out = run_see_to_fix(Context(env, http, approver=DenyAllApprover()))
    assert out.status == "aborted" and out.reason == "hitl_denied"
    assert env.sled_extension < 1e-3


def test_no_actuation_if_node_not_drained(env, http):
    inject_fault(http, env, 2, 18, led="red")
    out = run_see_to_fix(Context(env, http, request_drain=False))
    assert out.status == "aborted" and "not safe to service" in out.reason
    assert env.sled_extension < 1e-3
    assert env.led_color(2, 18) == "red"


def test_never_acts_on_a_different_slot_than_diagnosed(env, http):
    inject_fault(http, env, 3, 30, led="red")                              # no sled there
    out = run_see_to_fix(Context(env, http))
    assert out.status == "aborted" and "no manipulable module" in out.reason
    assert (out.fault.rack, out.fault.u_slot) == (3, 30)
    assert env.sled_extension < 1e-3                                       # rack-2 sled untouched
    assert http.get("/racks/3/slots/30").json()["drained"] is False       # no drain for an unfixable job
