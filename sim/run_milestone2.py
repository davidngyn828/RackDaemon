"""Milestone 2: autonomous patrol -> detect -> diagnose -> gate -> fix -> verify.

  python -m sim.run_milestone2 [--rack 2 --u 18] [--dcim-url URL]
"""
from __future__ import annotations

import argparse

from planner.safety_gate import ScriptedApprover
from planner.see_to_fix_bt import Context, run_see_to_fix
from sim.aisle_env import AisleEnv
from sim.fault_injector import inject_fault
from sim.run_milestone1 import make_http

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--rack", type=int, default=2)
    ap.add_argument("--u", type=int, default=18)
    ap.add_argument("--dcim-url")
    a = ap.parse_args()
    http, env = make_http(a.dcim_url), AisleEnv()
    http.post("/reset")
    inject_fault(http, env, a.rack, a.u, led="red")
    ctx = Context(env, http, approver=ScriptedApprover(approve=True), verbose=True)
    out = run_see_to_fix(ctx)
    print(f"\nOUTCOME: {out.status} {out.reason}")
