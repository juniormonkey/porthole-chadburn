"""Persistent configuration store for Porthole Stepper & Bell Debugger."""

from __future__ import annotations

import copy
import json
import os
import tempfile
import threading
from typing import Any, Dict, List

MAX_SOLENOID_PULSE_MS = 500
MIN_SOLENOID_PULSE_MS = 5
MIN_SOLENOID_COOLDOWN_MS = 100

VALID_STEP_MODES = ("SINGLE", "DOUBLE", "INTERLEAVE", "MICROSTEP", "X27_NATIVE")
VALID_MOVE_MODES = ("direct", "home_first")
VALID_SOLENOID_IDLE_MODES = ("hiz", "brake")
VALID_POLARITIES = ("+", "-")

DEFAULT_ZONES: List[Dict[str, Any]] = [
    {"id": "full_astern", "name": "Bring Rum", "step": 40},
    {"id": "half_astern", "name": "Bring Garnish", "step": 90},
    {"id": "slow_astern", "name": "Bring Ice", "step": 140},
    {"id": "dead_slow_astern", "name": "Bring Glasses", "step": 190},
    {"id": "stop", "name": "Bring Guests", "step": 240},
    {"id": "stand_by", "name": "Stand By", "step": 290},
    {"id": "dead_slow_ahead", "name": "Take Guests", "step": 340},
    {"id": "slow_ahead", "name": "Take Dishes", "step": 390},
    {"id": "half_ahead", "name": "Take Ice", "step": 440},
    {"id": "full_ahead", "name": "Take Empties", "step": 490},
    {"id": "take_trash_10", "name": "Take Trash", "step": 540},
]

DEFAULT_CONFIG: Dict[str, Any] = {
    # Coordinate System, Homing & Calibration
    "dial_min": 30,
    "dial_max": 550,
    "full_sweep_steps": 600,
    "homing_steps": 630,
    "auto_move_to_dial_min": False,
    "invert_direction": True,
    "auto_home_on_startup": True,
    # Stepper Motor Controls & Tuning
    "step_mode": "DOUBLE",
    "step_delay_ms": 4.0,
    "ramp_enabled": True,
    "start_delay_ms": 14.0,
    "ramp_steps": 25,
    "auto_release": False,
    # Solenoid (Bell) Controls & Safety
    "bell_pulse_ms": 8,
    "bell_cooldown_ms": 250,
    "bell_throttle": 1.0,
    "bell_polarity": "+",
    "bell_idle_mode": "hiz",  # "hiz" (throttle=None) or "brake" (throttle=0.0)
    "bell_muted": False,
    # Named Telegraph Zones & Choreography
    "move_mode": "direct",  # "direct" or "home_first"
    "zones": copy.deepcopy(DEFAULT_ZONES),
    # MQTT Persistent Service Settings
    "mqtt_enabled": True,
    "mqtt_host": "localhost",
    "mqtt_port": 1883,
    "mqtt_username": "",
    "mqtt_password": "",
    "mqtt_topic_prefix": "chadburn/porthole",
}


def sanitize_config(raw: Dict[str, Any], base: Dict[str, Any] | None = None) -> Dict[str, Any]:
    """Validate, coerce, and clamp configuration parameters within safe hardware bounds."""
    cfg = copy.deepcopy(base if base is not None else DEFAULT_CONFIG)

    if "dial_min" in raw:
        cfg["dial_min"] = max(0, int(raw["dial_min"]))
    if "dial_max" in raw:
        cfg["dial_max"] = max(cfg["dial_min"], int(raw["dial_max"]))
    if "full_sweep_steps" in raw:
        cfg["full_sweep_steps"] = max(1, int(raw["full_sweep_steps"]))
    if "homing_steps" in raw:
        cfg["homing_steps"] = max(1, int(raw["homing_steps"]))
    if "auto_move_to_dial_min" in raw:
        cfg["auto_move_to_dial_min"] = bool(raw["auto_move_to_dial_min"])
    if "invert_direction" in raw:
        cfg["invert_direction"] = bool(raw["invert_direction"])
    if "auto_home_on_startup" in raw:
        cfg["auto_home_on_startup"] = bool(raw["auto_home_on_startup"])

    if "step_mode" in raw:
        mode = str(raw["step_mode"]).upper()
        if mode in VALID_STEP_MODES:
            cfg["step_mode"] = mode
        else:
            raise ValueError(f"Unsupported step_mode: {raw['step_mode']!r}")

    if "step_delay_ms" in raw:
        cfg["step_delay_ms"] = max(0.0, float(raw["step_delay_ms"]))
    if "ramp_enabled" in raw:
        cfg["ramp_enabled"] = bool(raw["ramp_enabled"])
    if "start_delay_ms" in raw:
        cfg["start_delay_ms"] = max(0.0, float(raw["start_delay_ms"]))
    if "ramp_steps" in raw:
        cfg["ramp_steps"] = max(0, int(raw["ramp_steps"]))
    if "auto_release" in raw:
        cfg["auto_release"] = bool(raw["auto_release"])

    if "bell_pulse_ms" in raw:
        pulse_val = int(raw["bell_pulse_ms"])
        cfg["bell_pulse_ms"] = min(max(pulse_val, 1), MAX_SOLENOID_PULSE_MS)
    if "bell_cooldown_ms" in raw:
        cooldown_val = int(raw["bell_cooldown_ms"])
        cfg["bell_cooldown_ms"] = max(MIN_SOLENOID_COOLDOWN_MS, cooldown_val)
    if "bell_throttle" in raw:
        throttle_val = float(raw["bell_throttle"])
        cfg["bell_throttle"] = min(max(throttle_val, 0.0), 1.0)
    if "bell_polarity" in raw:
        pol = str(raw["bell_polarity"]).strip()
        if pol in VALID_POLARITIES:
            cfg["bell_polarity"] = pol
        else:
            raise ValueError(f"Invalid bell_polarity: {pol!r}")
    if "bell_idle_mode" in raw:
        idle = str(raw["bell_idle_mode"]).strip().lower()
        if idle in VALID_SOLENOID_IDLE_MODES:
            cfg["bell_idle_mode"] = idle
        else:
            raise ValueError(f"Invalid bell_idle_mode: {idle!r}")
    if "bell_muted" in raw:
        cfg["bell_muted"] = bool(raw["bell_muted"])

    if "move_mode" in raw:
        mm = str(raw["move_mode"]).strip().lower()
        if mm in VALID_MOVE_MODES:
            cfg["move_mode"] = mm
        else:
            raise ValueError(f"Invalid move_mode: {mm!r}")

    if "zones" in raw and isinstance(raw["zones"], list):
        cleaned_zones: List[Dict[str, Any]] = []
        for idx, z in enumerate(raw["zones"]):
            if not isinstance(z, dict):
                continue
            name = str(z.get("name", f"Zone {idx + 1}")).strip() or f"Zone {idx + 1}"
            zid = str(z.get("id", "")).strip()
            if not zid:
                zid = name.lower().replace(" ", "_") + f"_{idx}"
            step = int(z.get("step", 0))
            cleaned_zones.append({"id": zid, "name": name, "step": step})
        cfg["zones"] = cleaned_zones

    if "mqtt_enabled" in raw:
        cfg["mqtt_enabled"] = bool(raw["mqtt_enabled"])
    if "mqtt_host" in raw:
        cfg["mqtt_host"] = str(raw["mqtt_host"]).strip() or "localhost"
    if "mqtt_port" in raw:
        cfg["mqtt_port"] = max(1, min(65535, int(raw["mqtt_port"])))
    if "mqtt_username" in raw:
        cfg["mqtt_username"] = str(raw["mqtt_username"])
    if "mqtt_password" in raw:
        cfg["mqtt_password"] = str(raw["mqtt_password"])
    if "mqtt_topic_prefix" in raw:
        prefix = str(raw["mqtt_topic_prefix"]).strip().strip("/")
        cfg["mqtt_topic_prefix"] = prefix or "chadburn/porthole"

    return cfg


class ConfigStore:
    """Thread-safe JSON file store for config.json."""

    def __init__(self, path: str = "config.json") -> None:
        self.path = os.path.abspath(path)
        self._lock = threading.RLock()
        self._config: Dict[str, Any] = copy.deepcopy(DEFAULT_CONFIG)
        self.load()

    def load(self) -> Dict[str, Any]:
        with self._lock:
            if os.path.exists(self.path):
                try:
                    with open(self.path, "r", encoding="utf-8") as f:
                        loaded = json.load(f)
                    if isinstance(loaded, dict):
                        self._config = sanitize_config(loaded, DEFAULT_CONFIG)
                except Exception:
                    self._config = copy.deepcopy(DEFAULT_CONFIG)
            else:
                self._config = copy.deepcopy(DEFAULT_CONFIG)
                self.save()
            return copy.deepcopy(self._config)

    def save(self) -> None:
        with self._lock:
            parent = os.path.dirname(self.path) or "."
            os.makedirs(parent, exist_ok=True)
            fd, tmp_path = tempfile.mkstemp(prefix=".config_", suffix=".json", dir=parent)
            try:
                with os.fdopen(fd, "w", encoding="utf-8") as f:
                    json.dump(self._config, f, indent=2, sort_keys=False)
                    f.write("\n")
                os.replace(tmp_path, self.path)
            except Exception:
                if os.path.exists(tmp_path):
                    try:
                        os.unlink(tmp_path)
                    except OSError:
                        pass
                raise

    def get(self) -> Dict[str, Any]:
        with self._lock:
            return copy.deepcopy(self._config)

    def update(self, patch: Dict[str, Any]) -> Dict[str, Any]:
        with self._lock:
            self._config = sanitize_config(patch, self._config)
            self.save()
            return copy.deepcopy(self._config)

    def set_zones(self, zones: List[Dict[str, Any]]) -> Dict[str, Any]:
        return self.update({"zones": zones})
