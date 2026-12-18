# RackDaemon

Autonomous physical AI for AI data center buildout and maintenance, built simulation-first.

A wheeled mobile manipulator patrols a data hall aisle, spots faulty hardware with RGB and thermal cameras, checks a DCIM before touching anything, and physically swaps the faulty module for a spare it carries. Everything runs in a MuJoCo simulation with contact physics. Nothing is teleported.

## What works today (Milestones 1-3)

The end-to-end "see-to-fix" loop for one fault type, a failed server sled:

```
Patrol -> Detect -> Diagnose (DCIM) -> Plan -> Safety gate -> Confirm drained -> Swap module -> Verify
```

- **Patrol and detect:** the robot scans 4 racks at 4 mast heights. A classical CV pipeline turns RGB and thermal frames into structured fault JSON. It then takes a closer look before committing to a finding.
- **Diagnose:** the finding is cross-checked against DCIM tickets. A fault the DCIM doesn't know about has its confidence cut.
- **Safety gate:** if confidence is 0.85 or below, or the action is high-risk, the robot pauses and asks a human operator (asynchronous approval hook). The default approver denies everything.
- **Confirm drained:** the robot never touches a node the DCIM hasn't marked safe to service.
- **Swap module:** the faulty sled is pulled out through a spring detent (force-capped at 70 N) onto an empty tray on the robot. The robot then moves to its second tray, which holds the spare, and pushes the spare into the bay until it latches.
- **Verify:** the camera must see a green LED on the slot and the DCIM must report it healthy.

Example detector output:

```json
{"rack": 2, "u_slot": 18, "fault": "amber_led_module_failure",
 "recommended_action": "extract_and_replace_module", "confidence": 1.0,
 "evidence": {"led": "red", "led_area_px": 80, "temp_c": 56.2}}
```

## Quick start

Requires Python 3.11+. Developed on macOS (Apple Silicon); MuJoCo's offscreen renderer is used for the cameras.

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"

pytest                              # 28 tests, ~20 s

python -m sim.run_milestone1        # fault -> red LED -> drain gate -> force-limited sled extraction
python -m sim.run_milestone2        # the full autonomous loop, with a log of each step
```

The demos use an in-process mock DCIM. To use a live one instead:

```bash
uvicorn dcim_mock.main:app          # in one terminal
python -m sim.run_milestone2 --dcim-url http://127.0.0.1:8000
```

The `--viewer` flag on the milestone 1 script opens the MuJoCo viewer. On macOS it needs `mjpython`. It is untested.

## Repository layout

| Path | What it is |
|---|---|
| `dcim_mock/` | FastAPI mock DCIM: rack/slot state, fault tickets, `safe_to_service` gate, replace/verify endpoints |
| `sim/` | MuJoCo environment (`aisle_env.py`), shared digital-twin geometry (`layout.py`), fault injector, demo runners |
| `sim/scenes/` | `aisle.xml` is generated. Edit `build_aisle.py`, then run `python -m sim.scenes.build_aisle` |
| `perception/` | `ClassicalDetector` (RGB + thermal -> fault JSON), `SlotLocator` (pixel -> rack/U), swappable `AnomalyDetector` protocol |
| `planner/` | `see_to_fix_bt.py` (py_trees behavior tree), `safety_gate.py` (confidence threshold and human approval hook) |
| `control/` | Force-limited impedance controller, docking, smooth motion, `extract_sled` and `replace_module` skills |
| `tests/` | DCIM API, perception, behavior tree, and physical swap tests |
| `CLAUDE.md` | Architecture rules and detailed simulation notes |

## The simulated robot and rack

- **Robot:** planar base, telescoping mast, a lateral arm shuttle, an extending arm, and a two-finger gripper. A payload bay on the mast carries two trays: tray A is empty, tray B holds the spare module.
- **Rack:** four 42U racks, each U-slot with a status LED. Rack 2 U18 holds an interactive sled sitting on a shelf with guides and a rear stop.
- **Latch:** a spring-loaded plunger and a ridge on the sled form a snap latch that yields at about 30-35 N. It is not a release lever.
- **Cameras:** RGB from the MuJoCo renderer. The thermal image is synthesised from per-module temperatures using a segmentation render, and heat travels with the module it belongs to.

## Safety rules (enforced in code and tests)

1. Actuation needs DCIM confirmation that the node is drained **and** diagnosis confidence above 0.85. Otherwise the robot pauses for a human.
2. Arm force is hard-capped at 70 N. If the cap is hit with no progress, the robot opens the gripper and backs off.
3. The robot only acts on the slot it diagnosed, and only where the scene has a manipulable module.
4. Modules move only through contact physics. A test checks that no module moves more than 1 cm in a single 2 ms step.

## Known limits

- Only one slot (rack 2, U18) has a manipulable module, and only one fault type has a repair skill. Other faults are detected but escalated to an operator.
- Camera pose and grasp targets come from simulator ground truth, not from perception.
- Perception is classical CV. There is a clean interface for a VLM detector, but none is implemented.
- The faulty module stays stowed on the robot. There is no depot to hand it to.
- The robot stops at the first fault it confirms.

## Roadmap ideas

Further fault types and skills (breaker toggle, cable reseat), a VLM detector with rack fiducials, a fleet backend with real human-in-the-loop approval and telemetry, and learned policies for deformable tasks such as fibre routing.
