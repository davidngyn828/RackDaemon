"""Safety gate: confidence threshold + human-in-the-loop (HITL) approval hook.

Rule (CLAUDE.md #3): physical actuation needs DCIM safe-to-service AND diagnosis
confidence > 0.85; otherwise pause and ask a remote operator. High-risk actions
always need approval regardless of confidence. Force limits live in
control/impedance_arm.py (the hard 70 N arm cap).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

CONFIDENCE_THRESHOLD = 0.85
HIGH_RISK_ACTIONS = {"toggle_breaker", "shut_isolation_valve", "touch_busbar"}


@dataclass
class ApprovalRequest:
    rack: int
    u_slot: int
    fault: str
    action: str
    confidence: float
    reason: str


class Approver(Protocol):
    def request(self, req: ApprovalRequest) -> int: ...
    def poll(self, request_id: int) -> bool | None:
        """None = still waiting; True = approved; False = denied."""


class DenyAllApprover:
    """Default when no operator is connected: fail safe."""
    def request(self, req): return 0
    def poll(self, request_id): return False


@dataclass
class ScriptedApprover:
    """Test/demo operator: answers `approve` after `delay_polls` polls."""
    approve: bool = True
    delay_polls: int = 0
    requests: list[ApprovalRequest] = field(default_factory=list)
    _polls: dict[int, int] = field(default_factory=dict)

    def request(self, req):
        self.requests.append(req)
        rid = len(self.requests)
        self._polls[rid] = 0
        return rid

    def poll(self, request_id):
        self._polls[request_id] += 1
        return self.approve if self._polls[request_id] > self.delay_polls else None


def needs_hitl(confidence: float, action: str) -> str | None:
    """Return the reason approval is required, or None if the robot may proceed alone."""
    if action in HIGH_RISK_ACTIONS:
        return f"high-risk action '{action}' always requires operator approval"
    if confidence <= CONFIDENCE_THRESHOLD:
        return f"confidence {confidence:.2f} <= {CONFIDENCE_THRESHOLD}"
    return None
