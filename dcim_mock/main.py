"""Mock DCIM API (FastAPI). Run: uvicorn dcim_mock.main:app --reload"""
from __future__ import annotations

from fastapi import FastAPI, Request
from fastapi.responses import JSONResponse
from pydantic import BaseModel, Field

from .rack_state import (
    DcimError,
    DcimState,
    FaultType,
    Health,
    Led,
    Slot,
    Ticket,
)

app = FastAPI(title="RackDaemon Mock DCIM", version="0.1.0")
state = DcimState()


@app.exception_handler(DcimError)
async def _dcim_error(_: Request, exc: DcimError):
    return JSONResponse({"detail": str(exc)}, status_code=exc.status)


class FaultRequest(BaseModel):
    rack: int
    u_slot: int
    fault: FaultType = FaultType.AMBER_LED_MODULE_FAILURE
    led: Led | None = None  # optional override of the fault's default LED color


class LedUpdate(BaseModel):
    led: Led


class DrainRequest(BaseModel):
    drained: bool = True


class SafetyResponse(BaseModel):
    rack: int
    u_slot: int
    safe: bool
    reason: str


class StatusResponse(BaseModel):
    rack: int
    u_slot: int
    status: Health
    led: Led
    temp_c: float


@app.get("/health")
def health():
    return {"ok": True, "active_tickets": len(state.active_tickets())}


@app.post("/reset")
def reset():
    state.reset()
    return {"ok": True}


@app.get("/racks")
def list_racks():
    """Summary: per-rack count of non-healthy slots."""
    return {
        r: {"slots": len(slots), "faulted": [s.u for s in slots if s.health != Health.HEALTHY]}
        for r, slots in state.racks.items()
    }


@app.get("/racks/{rack}", response_model=list[Slot])
def get_rack(rack: int):
    state.slot(rack, 1)  # validates rack
    return state.racks[rack]


@app.get("/racks/{rack}/slots/{u}", response_model=Slot)
def get_slot(rack: int, u: int):
    return state.slot(rack, u)


@app.get("/racks/{rack}/slots/{u}/status", response_model=StatusResponse)
def slot_status(rack: int, u: int):
    """Verify step: `status: healthy` once the module is replaced."""
    s = state.slot(rack, u)
    return StatusResponse(rack=rack, u_slot=u, status=s.health, led=s.led, temp_c=s.temp_c)


@app.get("/racks/{rack}/slots/{u}/safe_to_service", response_model=SafetyResponse)
def safe_to_service(rack: int, u: int):
    """`confirm_node_drained` — planner gate before any physical actuation."""
    ok, why = state.is_safe_to_service(rack, u)
    return SafetyResponse(rack=rack, u_slot=u, safe=ok, reason=why)


@app.post("/racks/{rack}/slots/{u}/drain", response_model=Slot)
def drain(rack: int, u: int, req: DrainRequest = DrainRequest()):
    return state.set_drained(rack, u, req.drained)


@app.post("/racks/{rack}/slots/{u}/led", response_model=Slot)
def set_led(rack: int, u: int, req: LedUpdate):
    return state.update_led(rack, u, req.led)


@app.post("/racks/{rack}/slots/{u}/replaced", response_model=Slot)
def replaced(rack: int, u: int):
    return state.report_replaced(rack, u)


@app.post("/faults", response_model=Ticket, status_code=201)
def inject_fault(req: FaultRequest):
    return state.inject_fault(req.rack, req.u_slot, req.fault, req.led)


@app.get("/tickets", response_model=list[Ticket])
def tickets(active_only: bool = True):
    return state.active_tickets() if active_only else list(state.tickets.values())


@app.get("/tickets/{ticket_id}", response_model=Ticket)
def get_ticket(ticket_id: int):
    return state.ticket(ticket_id)
