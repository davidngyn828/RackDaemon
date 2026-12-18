"""MuJoCo aisle environment: model + data + controller + convenience readouts."""
from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np

from control.impedance_arm import ImpedanceController
from perception.types import Frame
from sim import layout

SCENE = Path(__file__).parent / "scenes" / "aisle.xml"

LED_RGBA = {
    "off": (0.1, 0.1, 0.1, 1),
    "green": (0, 1, 0, 1),
    "amber": (1, 0.65, 0, 1),
    "red": (1, 0, 0, 1),
}


class AisleEnv:
    def __init__(self, scene: Path = SCENE):
        self.m = mujoco.MjModel.from_xml_path(str(scene))
        self.d = mujoco.MjData(self.m)
        self.ctrl = ImpedanceController(self.m, self.d)
        self._led_geom = {}
        self._geom_slot = np.full(self.m.ngeom, -1, dtype=int)   # geom -> index into self.slots
        self.slots = layout.all_slots()
        slot_idx = {s: i for i, s in enumerate(self.slots)}
        for r, u in self.slots:
            self._led_geom[(r, u)] = self.m.geom(f"r{r}_u{u}_led").id
            for kind in ("face", "led"):
                try:
                    self._geom_slot[self.m.geom(f"r{r}_u{u}_{kind}").id] = slot_idx[(r, u)]
                except KeyError:
                    pass  # sled slot has no faceplate
        # Modules (sleds) are physical bodies that can move: their temperature follows the body,
        # not the slot. Group index = len(slots) + module index.
        self.modules = ("sled", "spare")
        for k, name in enumerate(self.modules):
            body = self.m.body(name).id
            for g in range(self.m.ngeom):
                if self.m.geom_bodyid[g] == body:
                    self._geom_slot[g] = len(self.slots) + k
        # Both modules share one seat: the sled bay (spare starts on the robot, not in the bay).
        self._home_x = {n: float(self.m.body("sled").pos[0]) for n in self.modules}
        self._renderer = None
        self._rng = np.random.default_rng(0)
        self.viewer = None
        self.reset()

    # -- lifecycle ----------------------------------------------------------
    def reset(self, mast_z: float = 0.6) -> None:
        mujoco.mj_resetData(self.m, self.d)
        # Initial pose only (the one place qpos is set directly): mast raised.
        self.d.qpos[self.m.joint("mast_z").qposadr[0]] = mast_z
        mujoco.mj_forward(self.m, self.d)
        self.ctrl = ImpedanceController(self.m, self.d)
        for slot in self.slots:
            self.set_led("green", *slot)
        self.set_led("green", module="spare")
        self.slot_temp = {slot: layout.AMBIENT_C for slot in self.slots}
        self.module_temp = {n: layout.AMBIENT_C for n in self.modules}
        self._place_spare_on_tray_b()
        self.step(500)   # let everything settle under gravity

    def _place_spare_on_tray_b(self) -> None:
        """Initial pose only: the spare starts resting on tray B, rear near the tray's front end."""
        car = self.d.body("carriage").xpos
        adr = self.m.joint("spare_free").qposadr[0]
        self.d.qpos[adr:adr + 7] = [car[0] + 0.41, car[1] + 0.23, car[2] - 0.0015 + 0.0005, 1, 0, 0, 0]
        mujoco.mj_forward(self.m, self.d)

    def step(self, n: int = 1) -> None:
        for _ in range(n):
            self.ctrl.command()
            mujoco.mj_step(self.m, self.d)
        if self.viewer is not None:
            self.viewer.sync()

    def run_until(self, cond, timeout: float = 10.0, check_every: int = 5) -> bool:
        """Step until cond() is true; returns False on sim-time timeout."""
        t_end = self.d.time + timeout
        while self.d.time < t_end:
            self.step(check_every)
            if cond():
                return True
        return False

    # -- LED / thermal state of the world ----------------------------------
    def set_led(self, color: str, rack: int = 2, u: int = 18, module: str | None = None) -> None:
        """Set a status LED. (rack, u) addresses a slot; for (2, 18) that is the faulty sled's LED.
        `module="spare"` addresses the spare module's own LED."""
        gid = self.m.geom("spare_led").id if module == "spare" else self._led_geom[(rack, u)]
        self.m.geom_rgba[gid] = LED_RGBA[color]

    def led_color(self, rack: int = 2, u: int = 18, module: str | None = None) -> str:
        gid = self.m.geom("spare_led").id if module == "spare" else self._led_geom[(rack, u)]
        rgba = self.m.geom_rgba[gid]
        return min(LED_RGBA, key=lambda k: float(np.sum((np.array(LED_RGBA[k]) - rgba) ** 2)))

    def set_slot_temp(self, rack: int, u: int, temp_c: float) -> None:
        """Set a slot's temperature. The sled slot's heat belongs to the module sitting in it
        (it travels with that module if it is removed)."""
        if (rack, u) == layout.SLED_SLOT:
            self.module_temp["sled"] = temp_c
        else:
            self.slot_temp[(rack, u)] = temp_c

    # -- sensors ------------------------------------------------------------
    def camera_frame(self, width: int = 640, height: int = 480, noise_c: float = 0.3) -> Frame:
        """RGB + radiometric thermal image from the mast camera.

        Thermal is synthesised: a segmentation render identifies which slot each pixel
        belongs to; its temperature is looked up and sensor noise added."""
        if self._renderer is None or (self._renderer.width, self._renderer.height) != (width, height):
            self._renderer = mujoco.Renderer(self.m, height, width)
        r = self._renderer
        r.disable_segmentation_rendering()
        r.update_scene(self.d, camera="mast_cam")
        rgb = r.render().copy()
        r.enable_segmentation_rendering()
        r.update_scene(self.d, camera="mast_cam")
        seg = r.render()
        r.disable_segmentation_rendering()
        geom_id = np.where(seg[..., 1] == mujoco.mjtObj.mjOBJ_GEOM, seg[..., 0], -1)
        slot_t = np.array([self.slot_temp[s] for s in self.slots]
                          + [self.module_temp[n] for n in self.modules] + [layout.AMBIENT_C])
        thermal = slot_t[np.where(geom_id >= 0, self._geom_slot[np.clip(geom_id, 0, None)], -1)]
        thermal = thermal + self._rng.normal(0, noise_c, thermal.shape)
        cam = self.d.cam("mast_cam")
        return Frame(rgb=rgb, thermal=thermal.astype(np.float32), cam_pos=cam.xpos.copy(),
                     cam_mat=cam.xmat.reshape(3, 3).copy(),
                     fovy_deg=float(self.m.cam_fovy[self.m.camera("mast_cam").id]))

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None

    # -- readouts (ground truth; perception will replace these later) -------
    def module_pos(self, name: str = "sled") -> np.ndarray:
        return self.d.body(name).xpos.copy()

    def extension(self, name: str = "sled") -> float:
        """How far a module is pulled out of its seat along -x (m); 0 when seated."""
        return self._home_x[name] - float(self.d.body(name).xpos[0])

    @property
    def sled_extension(self) -> float:
        return self.extension("sled")

    def site(self, name: str) -> np.ndarray:
        return self.d.site(name).xpos.copy()

    def locate_handle(self, module: str = "sled") -> np.ndarray:
        return self.site("handle_site" if module == "sled" else "spare_handle_site")

    def hand_pos(self) -> np.ndarray:
        return self.site("hand_site")

    def launch_viewer(self):
        import mujoco.viewer  # on macOS run under `mjpython`
        self.viewer = mujoco.viewer.launch_passive(self.m, self.d)
        return self.viewer
