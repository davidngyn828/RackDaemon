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

## Milestone 1 status — complete
1. Scaffold + deps; 2. `dcim_mock`; 3. `sim/scenes/aisle.xml`; 4. `python -m sim.run_milestone1`
(fault -> red LED -> drain gate -> force-limited sled extraction). Tests: `pytest`.

## Sim notes
- Sled latch is a spring detent (yields ~30 N), not a release lever yet. Arm force cap: 70 N (`control/impedance_arm.py`).
- Scene uses an elliptic friction cone (creep-free grip). Do NOT enable `noslip_iterations`: it makes the detent pin stick.
- Handle pose currently comes from sim ground truth (`AisleEnv.locate_handle`); `perception/` replaces it later.
- Viewer path (`--viewer`, needs `mjpython`) is untested.
