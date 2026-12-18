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
- `sim/` MuJoCo env (`aisle_env.py`), digital-twin `layout.py`, `fault_injector.py`; scene is generated: edit `sim/scenes/build_aisle.py`, run `python -m sim.scenes.build_aisle`
- `perception/` classical CV (`ClassicalDetector`, swappable via `AnomalyDetector` protocol), `SlotLocator` pixel->(rack,U)
- `planner/` `see_to_fix_bt.py` (py_trees), `safety_gate.py` (0.85 confidence + async HITL `Approver`)
- `control/` impedance controller, nav, `extract_sled`, `replace_module`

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

## Milestone 2 status — complete
`python -m sim.run_milestone2`: patrol 4 racks x 4 mast heights -> detect (RGB+thermal) -> close look -> diagnose vs DCIM
-> plan -> safety gate (HITL if conf <= 0.85 or uncorroborated by a DCIM ticket) -> drain check -> replace module -> verify (camera + DCIM).
Tree order: Patrol, Diagnose, Plan, SafetyGate, ConfirmNodeDrained, Actuate, Verify. Plan refuses any slot but rack 2 U18 (only sled in the scene).

## Sim notes
- Sled latch is a spring detent (yields ~30 N), not a release lever. Arm force cap: 70 N (`control/impedance_arm.py`).
- Scene uses an elliptic friction cone (creep-free grip). Do NOT enable `noslip_iterations`: it makes the detent pin stick.
- ABSTRACTION: the bench-side module swap is `AisleEnv.swap_module` (LED -> green, temp -> ambient while the sled is fully out). Extract and re-insert are physical.
- Thermal image is synthesised from per-slot temps via a segmentation render. Camera pose comes from sim state (odometry stand-in).
- Handle pose for grasping still comes from sim ground truth (`AisleEnv.locate_handle`).
- Viewer path (`--viewer`, needs `mjpython`) is untested.
