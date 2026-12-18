"""Milestone 1 end-to-end: DCIM fault -> red LED in sim -> robot extracts sled.

Headless:   python -m sim.run_milestone1
Viewer:     mjpython -m sim.run_milestone1 --viewer     (macOS needs mjpython)
Live DCIM:  python -m sim.run_milestone1 --dcim-url http://127.0.0.1:8000
"""
from __future__ import annotations

import argparse

from control.extract_sled import ExtractResult, extract_sled
from sim.aisle_env import AisleEnv

RACK, U = 2, 18


def make_http(url: str | None):
    if url:
        import httpx
        return httpx.Client(base_url=url)
    from fastapi.testclient import TestClient
    from dcim_mock.main import app
    return TestClient(app)


def run(http, env: AisleEnv, force_cap: float | None = None) -> ExtractResult:
    http.post("/reset")
    # 1. Fault injected in DCIM (red LED + thermal spike) and mirrored into the sim.
    t = http.post("/faults", json={"rack": RACK, "u_slot": U,
                                   "fault": "amber_led_module_failure", "led": "red"}).json()
    slot = http.get(f"/racks/{RACK}/slots/{U}").json()
    env.set_led(slot["led"])
    print(f"ticket #{t['id']}: {t['fault']} @ rack {RACK} U{U}; led={env.led_color()} temp={slot['temp_c']}C")
    # 2. Safety gate: must not touch a node that isn't drained.
    assert not http.get(f"/racks/{RACK}/slots/{U}/safe_to_service").json()["safe"]
    http.post(f"/racks/{RACK}/slots/{U}/drain")
    safe = http.get(f"/racks/{RACK}/slots/{U}/safe_to_service").json()
    print("DCIM:", safe["reason"])
    assert safe["safe"]
    # 3. Physical actuation.
    res = extract_sled(env, force_cap=force_cap)
    print(f"extracted: {res.final_extension*100:.1f} cm, latch released at {res.latch_release_force:.0f} N, "
          f"peak {res.peak_pull_force:.0f} N")
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--dcim-url")
    a = ap.parse_args()
    env = AisleEnv()
    if a.viewer:
        env.launch_viewer()
    run(make_http(a.dcim_url), env)
