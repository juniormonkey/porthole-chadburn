"""Persistent configuration store for the Chadburn Input Lever & MQTT Service."""

from __future__ import annotations

import copy
import json
import os
import tempfile
import threading
from typing import Any, Dict, List

VALID_ENCODER_MODES = ("quad_4x", "quad_1x")

DEFAULT_ZONES: List[Dict[str, Any]] = [
    {"id": "full_astern", "name": "Bring Rum"},
    {"id": "half_astern", "name": "Bring Garnish"},
    {"id": "slow_astern", "name": "Bring Ice"},
    {"id": "dead_slow_astern", "name": "Bring Glasses"},
    {"id": "stop", "name": "Bring Guests"},
    {"id": "stand_by", "name": "Stand By"},
    {"id": "dead_slow_ahead", "name": "Take Guests"},
    {"id": "slow_ahead", "name": "Take Dishes"},
    {"id": "half_ahead", "name": "Take Ice"},
    {"id": "full_ahead", "name": "Take Empties"},
    {"id": "take_trash_10", "name": "Take Trash"},
]

DEFAULT_CONFIG: Dict[str, Any] = {
    # Encoder Hardware & Decoding
    "pin_a": 12,
    "pin_b": 13,
    "encoder_mode": "quad_4x",  # "quad_4x" (4 counts/slot) or "quad_1x" (1 count/slot)
    "invert_direction": False,
    # Auto-Calibration ("both ends and then the middle")
    "min_calibration_span": 34,
    "middle_tolerance_fraction": 0.12,
    "calibration_settle_ms": 600,
    "use_3point_center": True,
    "center_ratio": 0.5,
    "publish_on_calibration_complete": True,
    # Two-End Sweep Command Gesture & Dynamic Recalibration
    "require_two_end_sweep": True,
    "recalibrate_on_each_sweep": True,
    "end_threshold_fraction": 0.08,
    "command_settle_ms": 700,
    "gesture_timeout_ms": 6000,
    "lever_settle_ms": 350,
    "zone_hysteresis_fraction": 0.15,
    "zones": copy.deepcopy(DEFAULT_ZONES),
    # MQTT Broker & Topics
    "mqtt_enabled": True,
    "mqtt_host": "localhost",
    "mqtt_port": 1883,
    "mqtt_username": "",
    "mqtt_password": "",
    "porthole_set_topic": "chadburn/porthole/set",
    "lever_topic_prefix": "chadburn/lever",
}


def sanitize_config(raw: Dict[str, Any], base: Dict[str, Any] | None = None) -> Dict[str, Any]:
    """Validate and clamp Chadburn lever configuration parameters."""
    cfg = copy.deepcopy(base if base is not None else DEFAULT_CONFIG)

    if "pin_a" in raw:
        cfg["pin_a"] = max(0, min(27, int(raw["pin_a"])))
    if "pin_b" in raw:
        cfg["pin_b"] = max(0, min(27, int(raw["pin_b"])))
    if "encoder_mode" in raw:
        mode = str(raw["encoder_mode"]).strip().lower()
        if mode in VALID_ENCODER_MODES:
            cfg["encoder_mode"] = mode
        else:
            raise ValueError(f"Invalid encoder_mode: {raw['encoder_mode']!r}")
    if "invert_direction" in raw:
        cfg["invert_direction"] = bool(raw["invert_direction"])

    if "min_calibration_span" in raw:
        cfg["min_calibration_span"] = max(2, int(raw["min_calibration_span"]))
    if "middle_tolerance_fraction" in raw:
        cfg["middle_tolerance_fraction"] = min(max(float(raw["middle_tolerance_fraction"]), 0.02), 0.35)
    if "calibration_settle_ms" in raw:
        cfg["calibration_settle_ms"] = max(50, min(5000, int(raw["calibration_settle_ms"])))
    if "use_3point_center" in raw:
        cfg["use_3point_center"] = bool(raw["use_3point_center"])
    if "center_ratio" in raw:
        cfg["center_ratio"] = min(max(float(raw["center_ratio"]), 0.25), 0.75)
    if "publish_on_calibration_complete" in raw:
        cfg["publish_on_calibration_complete"] = bool(raw["publish_on_calibration_complete"])

    if "require_two_end_sweep" in raw:
        cfg["require_two_end_sweep"] = bool(raw["require_two_end_sweep"])
    if "recalibrate_on_each_sweep" in raw:
        cfg["recalibrate_on_each_sweep"] = bool(raw["recalibrate_on_each_sweep"])
    if "end_threshold_fraction" in raw:
        cfg["end_threshold_fraction"] = min(max(float(raw["end_threshold_fraction"]), 0.01), 0.25)
    if "command_settle_ms" in raw:
        cfg["command_settle_ms"] = max(100, min(5000, int(raw["command_settle_ms"])))
    if "gesture_timeout_ms" in raw:
        cfg["gesture_timeout_ms"] = max(1000, min(30000, int(raw["gesture_timeout_ms"])))
    if "lever_settle_ms" in raw:
        cfg["lever_settle_ms"] = max(20, min(5000, int(raw["lever_settle_ms"])))
    if "zone_hysteresis_fraction" in raw:
        cfg["zone_hysteresis_fraction"] = min(max(float(raw["zone_hysteresis_fraction"]), 0.0), 0.45)

    if "zones" in raw and isinstance(raw["zones"], list) and len(raw["zones"]) >= 2:
        cleaned: List[Dict[str, Any]] = []
        for idx, z in enumerate(raw["zones"]):
            if not isinstance(z, dict):
                continue
            name = str(z.get("name", f"Zone {idx + 1}")).strip() or f"Zone {idx + 1}"
            zid = str(z.get("id", "")).strip() or (name.lower().replace(" ", "_") + f"_{idx}")
            cleaned.append({"id": zid, "name": name})
        if len(cleaned) >= 2:
            cfg["zones"] = cleaned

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
    if "porthole_set_topic" in raw:
        t = str(raw["porthole_set_topic"]).strip().strip("/")
        cfg["porthole_set_topic"] = t or "chadburn/porthole/set"
    if "lever_topic_prefix" in raw:
        p = str(raw["lever_topic_prefix"]).strip().strip("/")
        cfg["lever_topic_prefix"] = p or "chadburn/lever"

    return cfg


class ChadburnConfigStore:
    """Thread-safe JSON file store for Chadburn config.json."""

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
            fd, tmp_path = tempfile.mkstemp(prefix=".chadburn_cfg_", suffix=".json", dir=parent)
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
