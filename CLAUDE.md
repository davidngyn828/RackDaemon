# Project: RackDaemon — Physical AI for AI Data Center Buildout & Maintenance

## Mission
Autonomous robotic software stack (simulation-first): a dual-arm wheeled mobile manipulator patrols an AI data center aisle, spots hardware faults visually/thermally, verifies safety via a DCIM API, and physically remediates (reseat cables, toggle breakers, hot-swap modules).

## Core Architectural Rules
1. **End-to-End Loop:** Every feature maps to `Patrol -> Detect -> Diagnose -> Confirm_DCIM -> Plan -> Actuate (Force-Limited) -> Verify`.
2. **Physics Realism:** Pulling/inserting sleds and flipping breakers must go through contact physics and force/torque thresholds. Never teleport objects in simulation.
3. **Safety First:** Actuation requires (a) DCIM confirmation the target node/port is safe to service and (b) confidence > 0.85, otherwise trigger a HITL pause.
4. **Tech Stack:** Python 3.11+, MuJoCo, FastAPI (mock DCIM), py_trees, modular VLM/CV interfaces.

## Layout
- `dcim_mock/` FastAPI mock DCIM (`uvicorn dcim_mock.main:app`)
- `sim/` MuJoCo scenes, robot, fault injector
- `perception/`, `planner/`, `control/` — see spec

## Dev
```
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"
pytest
```
On macOS, MuJoCo's interactive viewer needs `mjpython` instead of `python`.

## Milestone 1 status
1. Scaffold + deps — done
2. `dcim_mock` — done
3. `sim/scenes/aisle.xml` (rack, sliding sled + LED, mobile arm) — next
4. Test script: inject fault, LED red in MuJoCo, robot extracts sled — next
