"""In-memory rack state for the mock DCIM.

Tracks per-U-slot LED status, temperature, power state, drain state and the
active fault tickets. Pure Python (no FastAPI) so the sim and tests can use it
directly.
"""
from __future__ import annotations

import itertools
import threading
import time
from enum import Enum

from pydantic import BaseModel, Field

NUM_RACKS = 4
NUM_U = 42
AMBIENT_C = 28.0


class Led(str, Enum):
    OFF = "off"
    GREEN = "green"
    AMBER = "amber"
    RED = "red"


class Power(str, Enum):
    ON = "on"
    OFF = "off"


class FaultType(str, Enum):
    AMBER_LED_MODULE_FAILURE = "amber_led_module_failure"
    THERMAL_HOTSPOT = "thermal_hotspot"
    BREAKER_TRIPPED = "breaker_tripped"
    CABLE_UNSEATED = "cable_unseated"
    COOLANT_LEAK = "coolant_leak"


class Health(str, Enum):
    HEALTHY = "healthy"
    FAULTED = "faulted"


class Slot(BaseModel):
    u: int
    occupied: bool = True
    led: Led = Led.GREEN
    temp_c: float = AMBIENT_C
    power: Power = Power.ON
    drained: bool = False
    health: Health = Health.HEALTHY


class Ticket(BaseModel):
    id: int
    rack: int
    u_slot: int
    fault: FaultType
    status: str = "open"  # open | in_progress | closed
    created_at: float = Field(default_factory=time.time)
    closed_at: float | None = None
    notes: list[str] = Field(default_factory=list)


class DcimError(Exception):
    """Raised for invalid rack/slot addressing or illegal state transitions."""

    def __init__(self, message: str, status: int = 400):
        super().__init__(message)
        self.status = status


class DcimState:
    def __init__(self, num_racks: int = NUM_RACKS, num_u: int = NUM_U):
        self._lock = threading.RLock()
        self.num_racks = num_racks
        self.num_u = num_u
        self._ids = itertools.count(1)
        self.reset()

    def reset(self) -> None:
        with self._lock:
            self.racks: dict[int, list[Slot]] = {
                r: [Slot(u=u) for u in range(1, self.num_u + 1)]
                for r in range(1, self.num_racks + 1)
            }
            self.tickets: dict[int, Ticket] = {}
            self._ids = itertools.count(1)

    # -- addressing ---------------------------------------------------------
    def slot(self, rack: int, u: int) -> Slot:
        if rack not in self.racks:
            raise DcimError(f"rack {rack} not found", 404)
        if not 1 <= u <= self.num_u:
            raise DcimError(f"u_slot {u} out of range 1-{self.num_u}", 404)
        return self.racks[rack][u - 1]

    # -- faults & tickets ---------------------------------------------------
    def inject_fault(self, rack: int, u: int, fault: FaultType, led: Led | None = None) -> Ticket:
        with self._lock:
            s = self.slot(rack, u)
            s.health = Health.FAULTED
            if fault == FaultType.AMBER_LED_MODULE_FAILURE:
                s.led, s.temp_c = Led.AMBER, 55.0
            elif fault == FaultType.THERMAL_HOTSPOT:
                s.led, s.temp_c = Led.RED, 85.0
            elif fault == FaultType.BREAKER_TRIPPED:
                s.led, s.power, s.temp_c = Led.OFF, Power.OFF, AMBIENT_C
            else:
                s.led, s.temp_c = Led.AMBER, 40.0
            if led is not None:
                s.led = led
            t = Ticket(id=next(self._ids), rack=rack, u_slot=u, fault=fault)
            self.tickets[t.id] = t
            return t

    def active_tickets(self) -> list[Ticket]:
        return [t for t in self.tickets.values() if t.status != "closed"]

    def ticket(self, ticket_id: int) -> Ticket:
        if ticket_id not in self.tickets:
            raise DcimError(f"ticket {ticket_id} not found", 404)
        return self.tickets[ticket_id]

    # -- service workflow ---------------------------------------------------
    def set_drained(self, rack: int, u: int, drained: bool) -> Slot:
        with self._lock:
            s = self.slot(rack, u)
            s.drained = drained
            return s

    def is_safe_to_service(self, rack: int, u: int) -> tuple[bool, str]:
        """The `confirm_node_drained` check the planner must pass before actuation."""
        s = self.slot(rack, u)
        if not s.occupied:
            return False, "slot is empty"
        if not s.drained:
            return False, "node not drained"
        return True, "node drained; safe to service"

    def report_replaced(self, rack: int, u: int) -> Slot:
        """Robot reports the module was swapped: slot becomes healthy, tickets close."""
        with self._lock:
            ok, why = self.is_safe_to_service(rack, u)
            if not ok:
                raise DcimError(f"refusing replace: {why}", 409)
            s = self.slot(rack, u)
            s.led, s.temp_c, s.power = Led.GREEN, AMBIENT_C, Power.ON
            s.health, s.drained, s.occupied = Health.HEALTHY, False, True
            for t in self.active_tickets():
                if t.rack == rack and t.u_slot == u:
                    t.status, t.closed_at = "closed", time.time()
                    t.notes.append("module replaced by RackDaemon")
            return s

    def update_led(self, rack: int, u: int, led: Led) -> Slot:
        """Sim/vision sync: let the sim push observed LED color back to DCIM."""
        with self._lock:
            s = self.slot(rack, u)
            s.led = led
            return s
