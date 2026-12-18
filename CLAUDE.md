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
-> plan -> safety gate (HITL if conf <= 0.85 or uncorroborated by a DCIM ticket) -> drain check -> physical module swap -> verify (camera + DCIM).
Tree order: Patrol, Diagnose, Plan, SafetyGate, ConfirmNodeDrained, Actuate, Verify. Plan refuses any slot but rack 2 U18 (only sled in the scene).

## Milestone 3 status — complete: physical module swap
`replace_module` (control/replace_module.py): dock tray A -> grasp handle -> pull through the detent (<=70 N) -> back the
base off so the faulty sled rides onto tray A -> dock tray B (carries the spare) -> grasp -> push the spare through the
detent onto the stop -> release -> back off to standoff. No abstraction: both sleds are free bodies (gravity + contact);
`tests/test_milestone3.py` checks no module ever moves >1 cm per 2 ms step. The faulty module stays stowed on tray A.

## Sim notes
- Robot: planar base, mast, `arm_y` shuttle (picks tray A/B, y=-0.23/+0.23 from carriage), `arm_x`, 2-finger gripper.
  Trays are on the carriage; docked, tray top is ~1 mm under the shelf, bridged by a lead-in ramp (`shelf_ramp`).
- ALWAYS travel/patrol from standoff (carriage x=0.25): at dock x (0.325) tray fronts are 5 mm from the rack face and
  lateral/vertical moves there will hit the sled. `dock()` handles the approach; `aim_camera` assumes standoff.
- All base/mast/shuttle moves go through `control/motion.move_smooth` (accel-limited) so payload never slides on the trays.
  Mast has an integral term to cancel payload sag.
- Sled latch is a spring detent (yields ~30-35 N): plunger rests on a stop just above the sled's top, a 45-degree bump on
  the sled forces it up. Not a release lever. Arm force cap: 70 N (`control/impedance_arm.py`).
- Elliptic friction cone (creep-free grip). Do NOT enable `noslip_iterations`: it makes the detent pin stick.
- `AisleEnv.set_led/led_color(rack, u)` at (2,18) address the faulty sled's LED; `module="spare"` the spare's. Thermal is
  per-module (heat travels with the sled). Thermal image is synthesised from a segmentation render.
- Camera pose and handle positions still come from sim ground truth (`locate_handle`, camera xpos).
- Viewer path (`--viewer`, needs `mjpython`) is untested.
