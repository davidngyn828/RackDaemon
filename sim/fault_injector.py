"""Fault injection: raise a fault in the DCIM and make the physical world match it."""
from __future__ import annotations

from sim.aisle_env import AisleEnv


def inject_fault(http, env: AisleEnv, rack: int, u: int,
                 fault: str = "amber_led_module_failure", led: str | None = None,
                 mirror_to_sim: bool = True) -> dict:
    """POST the fault to the DCIM, then set the sim LED/temperature from the DCIM's slot
    state. mirror_to_sim=False leaves the world untouched (a DCIM alert with nothing visible)."""
    body = {"rack": rack, "u_slot": u, "fault": fault}
    if led:
        body["led"] = led
    ticket = http.post("/faults", json=body).json()
    if mirror_to_sim:
        slot = http.get(f"/racks/{rack}/slots/{u}").json()
        env.set_led(slot["led"], rack, u)
        env.set_slot_temp(rack, u, slot["temp_c"])
    return ticket
