"""See-to-fix behavior tree (py_trees):

  Patrol&Detect -> Diagnose(DCIM) -> Plan -> SafetyGate -> ConfirmNodeDrained -> Actuate -> Verify

Behaviours share a Context. Sim stepping happens inside update() (blocking per tick);
PatrolAndDetect and SafetyGate return RUNNING across ticks.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import py_trees
from py_trees.common import Status

from control.base_nav import aim_camera
from control.extract_sled import ForceLimitExceeded
from control.replace_module import SwapError, replace_module
from perception.anomaly_detector import ClassicalDetector
from perception.types import FaultReport
from sim import layout

from .safety_gate import Approver, ApprovalRequest, DenyAllApprover, needs_hitl

PATROL_CAM_Z = (0.45, 0.95, 1.45, 1.9)       # camera heights that cover U1-U42
UNCORROBORATED_PENALTY = 0.6                 # no DCIM ticket for what the camera sees
SKILLS = {"extract_and_replace_module": "replace_module"}


@dataclass
class Context:
    env: object
    http: object                              # httpx-like client for the DCIM
    detector: object = field(default_factory=ClassicalDetector)
    approver: Approver = field(default_factory=DenyAllApprover)
    request_drain: bool = True                # ask the scheduler to drain before servicing
    hitl_timeout_ticks: int = 50
    verbose: bool = False
    # filled in as the tree runs
    fault: FaultReport | None = None
    confidence: float = 0.0
    diagnosis: dict = field(default_factory=dict)
    plan: str | None = None
    reason: str = ""
    log: list[str] = field(default_factory=list)

    def note(self, who: str, msg: str):
        line = f"[{who}] {msg}"
        self.log.append(line)
        if self.verbose:
            print(line)


class Node(py_trees.behaviour.Behaviour):
    def __init__(self, name: str, ctx: Context):
        super().__init__(name)
        self.ctx = ctx

    def fail(self, reason: str) -> Status:
        self.ctx.reason = reason
        self.ctx.note(self.name, f"FAILURE: {reason}")
        return Status.FAILURE


class PatrolAndDetect(Node):
    def initialise(self):
        self._wps = [(r, z) for r in layout.RACK_Y for z in PATROL_CAM_Z]
        self._i = 0

    def update(self):
        c = self.ctx
        if self._i >= len(self._wps):
            return self.fail("patrol_clean")
        rack, z = self._wps[self._i]
        self._i += 1
        aim_camera(c.env, layout.RACK_Y[rack], z)
        reports = c.detector.detect(c.env.camera_frame())
        if not reports:
            return Status.RUNNING
        cand = max(reports, key=lambda r: r.confidence)
        # Closer look: face the candidate slot and re-detect before committing to it.
        aim_camera(c.env, layout.RACK_Y[cand.rack], layout.slot_z(cand.u_slot))
        again = [r for r in c.detector.detect(c.env.camera_frame())
                 if (r.rack, r.u_slot) == (cand.rack, cand.u_slot)]
        if not again:
            c.note(self.name, f"candidate rack {cand.rack} U{cand.u_slot} not confirmed on close look")
            return Status.RUNNING
        c.fault = again[0]
        c.note(self.name, f"detected {c.fault.to_json()}")
        return Status.SUCCESS


class Diagnose(Node):
    """Correlate the visual/thermal finding with DCIM telemetry."""
    def update(self):
        c, f = self.ctx, self.ctx.fault
        slot = c.http.get(f"/racks/{f.rack}/slots/{f.u_slot}").json()
        tickets = [t for t in c.http.get("/tickets").json()
                   if (t["rack"], t["u_slot"]) == (f.rack, f.u_slot)]
        corroborated = bool(tickets) and slot["health"] != "healthy"
        c.confidence = f.confidence * (1.0 if corroborated else UNCORROBORATED_PENALTY)
        c.diagnosis = {"corroborated": corroborated, "ticket": tickets[0]["id"] if tickets else None,
                       "dcim_led": slot["led"], "dcim_temp_c": slot["temp_c"]}
        c.note(self.name, f"corroborated={corroborated} confidence {f.confidence:.2f} -> {c.confidence:.2f}")
        return Status.SUCCESS


class SafetyGate(Node):
    def initialise(self):
        self._rid, self._ticks = None, 0

    def update(self):
        c, f = self.ctx, self.ctx.fault
        if self._rid is None:
            why = needs_hitl(c.confidence, f.recommended_action)
            if why is None:
                c.note(self.name, "confidence OK, no approval needed")
                return Status.SUCCESS
            self._rid = c.approver.request(ApprovalRequest(
                f.rack, f.u_slot, f.fault, f.recommended_action, c.confidence, why))
            c.note(self.name, f"HITL pause: {why}")
            return Status.RUNNING
        self._ticks += 1
        ans = c.approver.poll(self._rid)
        if ans is None:
            if self._ticks > c.hitl_timeout_ticks:
                return self.fail("hitl_timeout")
            return Status.RUNNING
        if not ans:
            return self.fail("hitl_denied")
        c.note(self.name, "operator approved")
        return Status.SUCCESS


class ConfirmNodeDrained(Node):
    def update(self):
        c, f = self.ctx, self.ctx.fault
        path = f"/racks/{f.rack}/slots/{f.u_slot}"
        safe = c.http.get(path + "/safe_to_service").json()
        if not safe["safe"] and c.request_drain:
            c.http.post(path + "/drain")           # scheduler drains the node (instant in the mock)
            safe = c.http.get(path + "/safe_to_service").json()
        if not safe["safe"]:
            return self.fail(f"not safe to service: {safe['reason']}")
        c.note(self.name, safe["reason"])
        return Status.SUCCESS


class Plan(Node):
    def update(self):
        c, f = self.ctx, self.ctx.fault
        skill = SKILLS.get(f.recommended_action)
        if skill is None:
            return self.fail(f"no autonomous skill for '{f.recommended_action}'; escalate to operator")
        if (f.rack, f.u_slot) != layout.SLED_SLOT:
            # Never act on a different slot than the one diagnosed (the scene models one sled).
            return self.fail(f"rack {f.rack} U{f.u_slot} has no manipulable module in this scene; "
                             f"escalate to operator")
        c.plan = skill
        c.note(self.name, f"plan: {skill} @ rack {f.rack} U{f.u_slot}")
        return Status.SUCCESS


class Actuate(Node):
    def update(self):
        c, f = self.ctx, self.ctx.fault
        try:
            res = replace_module(c.env, f.rack, f.u_slot)
        except ForceLimitExceeded as e:
            return self.fail(f"force limit: {e}")
        except SwapError as e:
            return self.fail(f"swap failed: {e}")
        c.http.post(f"/racks/{f.rack}/slots/{f.u_slot}/replaced")
        c.note(self.name, f"module swapped: faulty sled stowed on tray A (latch released at "
                          f"{res.extract.latch_release_force:.0f} N); spare seated (insert peak "
                          f"{res.insert_peak_force:.0f} N, {res.installed_extension*1000:.1f} mm from seat)")
        return Status.SUCCESS


class Verify(Node):
    def update(self):
        c, f = self.ctx, self.ctx.fault
        aim_camera(c.env, layout.RACK_Y[f.rack], layout.slot_z(f.u_slot))
        seen_ok, why = c.detector.slot_is_healthy(c.env.camera_frame(), f.rack, f.u_slot)
        status = c.http.get(f"/racks/{f.rack}/slots/{f.u_slot}/status").json()["status"]
        if not seen_ok or status != "healthy":
            return self.fail(f"verification failed: camera: {why}; DCIM status: {status}")
        c.note(self.name, f"verified: {why}; DCIM status: {status}")
        return Status.SUCCESS


def build_tree(ctx: Context) -> py_trees.trees.BehaviourTree:
    root = py_trees.composites.Sequence(name="SeeToFix", memory=True, children=[
        PatrolAndDetect("PatrolAndDetect", ctx), Diagnose("Diagnose", ctx),
        Plan("Plan", ctx), SafetyGate("SafetyGate", ctx),
        ConfirmNodeDrained("ConfirmNodeDrained", ctx),
        Actuate("Actuate", ctx), Verify("Verify", ctx)])
    return py_trees.trees.BehaviourTree(root)


@dataclass
class Outcome:
    status: str               # repaired | clean | aborted
    reason: str
    fault: FaultReport | None
    log: list[str]


def run_see_to_fix(ctx: Context, max_ticks: int = 500) -> Outcome:
    tree = build_tree(ctx)
    for _ in range(max_ticks):
        tree.tick()
        if tree.root.status in (Status.SUCCESS, Status.FAILURE):
            break
    else:
        return Outcome("aborted", "tick budget exhausted", ctx.fault, ctx.log)
    if tree.root.status == Status.SUCCESS:
        return Outcome("repaired", "", ctx.fault, ctx.log)
    return Outcome("clean" if ctx.reason == "patrol_clean" else "aborted", ctx.reason, ctx.fault, ctx.log)
