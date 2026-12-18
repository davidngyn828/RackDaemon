"""RGB + thermal -> structured fault JSON.

`AnomalyDetector` is the swap point: the classical CV pipeline below is the baseline;
a multimodal VLM detector can implement the same two methods later.
"""
from __future__ import annotations

from typing import Protocol

import numpy as np
from scipy import ndimage

from sim.layout import AMBIENT_C

from .pose_estimator import SlotLocator
from .types import FaultReport, Frame, SlotObservation

HOT_DELTA_C = 10.0       # thermal pixel is "hot" above ambient + this
CRITICAL_C = 70.0        # beyond this it's a thermal event, not a failed module
LED_REF_AREA_PX = 40     # LED blob area at which the LED evidence saturates
THERMAL_REF_DELTA_C = 20.0
MIN_LED_PX = 6


class AnomalyDetector(Protocol):
    def observe(self, frame: Frame) -> list[SlotObservation]: ...
    def detect(self, frame: Frame) -> list[FaultReport]: ...


def _led_masks(rgb: np.ndarray) -> dict[str, np.ndarray]:
    r, g, b = (rgb[..., i].astype(int) for i in range(3))
    return {
        "red": (r > 170) & (g < 70) & (b < 70),
        "amber": (r > 170) & (g > 100) & (g < 210) & (b < 70),
        "green": (g > 150) & (r < 100) & (b < 100),
    }


class ClassicalDetector:
    def __init__(self, locator: SlotLocator | None = None):
        self.loc = locator or SlotLocator()

    # -- per-slot observations ---------------------------------------------
    def observe(self, frame: Frame) -> list[SlotObservation]:
        leds: dict[tuple[int, int], tuple[str, int]] = {}
        for color, mask in _led_masks(frame.rgb).items():
            lab, n = ndimage.label(mask)
            if n == 0:
                continue
            idx = np.arange(1, n + 1)
            areas = ndimage.sum(mask, lab, idx)
            cents = ndimage.center_of_mass(mask, lab, idx)
            for area, (cy, cx) in zip(areas, cents):
                if area < MIN_LED_PX:
                    continue
                slot = self.loc.nearest_slot(frame, cx, cy, "led")
                if slot and area > leds.get(slot, ("", 0))[1]:
                    leds[slot] = (color, int(area))

        temps: dict[tuple[int, int], float] = {}
        hot = frame.thermal > AMBIENT_C + HOT_DELTA_C
        lab, n = ndimage.label(hot)
        if n:
            idx = np.arange(1, n + 1)
            tmax = ndimage.maximum(frame.thermal, lab, idx)
            cents = ndimage.center_of_mass(hot, lab, idx)
            areas = ndimage.sum(hot, lab, idx)
            for t, a, (cy, cx) in zip(tmax, areas, cents):
                if a < MIN_LED_PX:
                    continue
                slot = self.loc.nearest_slot(frame, cx, cy, "face", max_px=24)
                if slot:
                    temps[slot] = max(temps.get(slot, -1e9), float(t))

        return [SlotObservation(r, u, *(leds.get((r, u), (None, 0))), temps.get((r, u)))
                for (r, u) in sorted(set(leds) | set(temps))]

    # -- faults -------------------------------------------------------------
    def detect(self, frame: Frame) -> list[FaultReport]:
        reports = []
        for ob in self.observe(frame):
            hot = ob.temp_c is not None and ob.temp_c > AMBIENT_C + HOT_DELTA_C
            lit = ob.led in ("amber", "red")
            if not (hot or lit):
                continue
            led_s = min(1.0, ob.led_area_px / LED_REF_AREA_PX) if lit else 0.0
            th_s = min(1.0, (ob.temp_c - AMBIENT_C) / THERMAL_REF_DELTA_C) if hot else 0.0
            # Fault needs both modalities to agree for high confidence.
            conf = round(0.6 * led_s + 0.4 * th_s, 3)
            if ob.temp_c is not None and ob.temp_c >= CRITICAL_C:
                fault, action = "thermal_hotspot", "escalate_to_operator"
            elif lit:
                fault, action = "amber_led_module_failure", "extract_and_replace_module"
            else:
                fault, action = "thermal_hotspot", "escalate_to_operator"
            reports.append(FaultReport(ob.rack, ob.u_slot, fault, action, conf,
                                       {"led": ob.led, "led_area_px": ob.led_area_px,
                                        "temp_c": None if ob.temp_c is None else round(ob.temp_c, 1)}))
        return reports

    # -- verification -------------------------------------------------------
    def slot_is_healthy(self, frame: Frame, rack: int, u: int) -> tuple[bool, str]:
        """True only if the slot's LED is seen green and nothing hot is attributed to it."""
        obs = {(o.rack, o.u_slot): o for o in self.observe(frame)}
        o = obs.get((rack, u))
        if o is None or o.led is None:
            return False, "LED not seen (slot not in view?)"
        if o.led != "green":
            return False, f"LED is {o.led}"
        if o.temp_c is not None and o.temp_c > AMBIENT_C + HOT_DELTA_C:
            return False, f"still hot ({o.temp_c:.0f}C)"
        return True, "LED green, thermal nominal"
