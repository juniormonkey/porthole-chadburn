"""Encoder hardware interface, dynamic per-sweep recalibration, and two-end command state machine."""

from __future__ import annotations

import logging
import math
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

from config_store import ChadburnConfigStore

logger = logging.getLogger("chadburn.lever")

# Standard 4x Gray-code quadrature state transition table:
# Index = (prev_ab << 2) | new_ab, where ab = (level_a << 1) | level_b
QUAD_TRANSITION_TABLE: Tuple[int, ...] = (
    0,  +1, -1,  0,
    -1,  0,  0, +1,
    +1,  0,  0, -1,
    0,  -1, +1,  0,
)


class MockQuadratureEncoder:
    """Deterministic mock rotary encoder for off-Pi execution and automated pytest tests."""

    def __init__(self, pin_a: int = 12, pin_b: int = 13) -> None:
        self.pin_a = pin_a
        self.pin_b = pin_b
        self._lock = threading.Lock()
        self._raw_counts: int = 0
        self.glitch_count: int = 0
        self._on_change: Optional[Callable[[int], None]] = None

    def set_change_callback(self, cb: Callable[[int], None]) -> None:
        self._on_change = cb

    @property
    def raw_counts(self) -> int:
        with self._lock:
            return self._raw_counts

    def set_raw_counts(self, value: int) -> None:
        with self._lock:
            self._raw_counts = int(value)
            cur = self._raw_counts
        if self._on_change is not None:
            self._on_change(cur)

    def step_raw(self, delta: int) -> int:
        with self._lock:
            self._raw_counts += int(delta)
            cur = self._raw_counts
        if self._on_change is not None:
            self._on_change(cur)
        return cur

    def close(self) -> None:
        pass


class LgpioQuadratureEncoder:
    """Kernel-buffered 4x quadrature decoder using lgpio alerts on BCM pin_a and pin_b."""

    def __init__(self, pin_a: int = 12, pin_b: int = 13, chip_index: int = 0) -> None:
        import lgpio  # type: ignore

        self._lgpio = lgpio
        self.pin_a = int(pin_a)
        self.pin_b = int(pin_b)
        self._lock = threading.Lock()
        self._raw_counts: int = 0
        self.glitch_count: int = 0
        self._on_change: Optional[Callable[[int], None]] = None

        self._chip = lgpio.gpiochip_open(chip_index)
        lgpio.gpio_claim_alert(self._chip, self.pin_a, lgpio.BOTH_EDGES)
        lgpio.gpio_claim_alert(self._chip, self.pin_b, lgpio.BOTH_EDGES)

        self._level_a = 1 if lgpio.gpio_read(self._chip, self.pin_a) else 0
        self._level_b = 1 if lgpio.gpio_read(self._chip, self.pin_b) else 0
        self._prev_ab = (self._level_a << 1) | self._level_b

        self._cb_a = lgpio.callback(self._chip, self.pin_a, lgpio.BOTH_EDGES, self._on_edge)
        self._cb_b = lgpio.callback(self._chip, self.pin_b, lgpio.BOTH_EDGES, self._on_edge)

    def set_change_callback(self, cb: Callable[[int], None]) -> None:
        self._on_change = cb

    def _on_edge(self, chip: int, gpio: int, level: int, timestamp: int) -> None:
        if level not in (0, 1):
            return

        cb = self._on_change
        changed = False
        with self._lock:
            if gpio == self.pin_a:
                self._level_a = level
            elif gpio == self.pin_b:
                self._level_b = level
            else:
                return

            new_ab = (self._level_a << 1) | self._level_b
            if new_ab == self._prev_ab:
                return

            idx = (self._prev_ab << 2) | new_ab
            delta = QUAD_TRANSITION_TABLE[idx]
            if delta == 0:
                self.glitch_count += 1
            else:
                self._raw_counts += delta
                changed = True
            self._prev_ab = new_ab
            cur = self._raw_counts

        if changed and cb is not None:
            cb(cur)

    @property
    def raw_counts(self) -> int:
        with self._lock:
            return self._raw_counts

    def close(self) -> None:
        for attr in ("_cb_a", "_cb_b"):
            cb_obj = getattr(self, attr, None)
            if cb_obj is not None:
                try:
                    cb_obj.cancel()
                except Exception:
                    pass
                setattr(self, attr, None)
        chip = getattr(self, "_chip", None)
        if chip is not None:
            try:
                self._lgpio.gpiochip_close(chip)
            except Exception:
                pass
            self._chip = None


def compute_normalized_position(
    pos: float,
    cal_min: float,
    cal_center: float,
    cal_max: float,
    use_3point_center: bool = True,
    invert_direction: bool = False,
) -> float:
    """Map encoder position onto [0.0, 1.0] using 2-point or 3-point piecewise linear calibration."""
    if cal_max <= cal_min:
        return 0.5

    if use_3point_center and (cal_min < cal_center < cal_max):
        if pos <= cal_center:
            raw_u = 0.5 * (pos - cal_min) / (cal_center - cal_min)
        else:
            raw_u = 0.5 + 0.5 * (pos - cal_center) / (cal_max - cal_center)
    else:
        raw_u = (pos - cal_min) / (cal_max - cal_min)

    clamped_u = min(max(raw_u, 0.0), 1.0)
    return (1.0 - clamped_u) if invert_direction else clamped_u


def map_normalized_to_zone_index(
    normalized: float,
    num_zones: int,
    prev_zone_index: Optional[int] = None,
    hysteresis_fraction: float = 0.15,
) -> int:
    """Map normalized [0.0, 1.0] position to zone index [0 .. num_zones-1] with Schmitt hysteresis."""
    if num_zones <= 1:
        return 0
    u = min(max(float(normalized), 0.0), 1.0)
    scaled = u * (num_zones - 1)
    nearest = int(math.floor(scaled + 0.5))
    nearest = min(max(nearest, 0), num_zones - 1)

    if prev_zone_index is None or not (0 <= prev_zone_index < num_zones):
        return nearest
    if nearest == prev_zone_index:
        return prev_zone_index

    if abs(nearest - prev_zone_index) == 1:
        threshold = 0.5 + min(max(hysteresis_fraction, 0.0), 0.45)
        if abs(scaled - prev_zone_index) < threshold:
            return prev_zone_index

    return nearest


class ChadburnLeverController:
    """Monitors the Chadburn lever, recalibrates dynamically on every two-end sweep, and emits commands."""

    def __init__(
        self,
        config_store: Optional[ChadburnConfigStore] = None,
        encoder: Optional[Any] = None,
        force_mock: bool = False,
        clock: Callable[[], float] = time.monotonic,
        start_monitor: bool = True,
    ) -> None:
        self.config_store = config_store or ChadburnConfigStore()
        self._clock = clock
        self._lock = threading.RLock()
        self._wake_event = threading.Event()
        self._stop_monitor = False

        cfg = self.config_store.get()
        self._last_encoder_mode: str = str(cfg.get("encoder_mode", "quad_4x"))

        self.is_mock = False
        self.hardware_error: Optional[str] = None
        if encoder is not None:
            self.encoder = encoder
            self.is_mock = isinstance(encoder, MockQuadratureEncoder)
        elif force_mock:
            self.encoder = MockQuadratureEncoder(pin_a=cfg["pin_a"], pin_b=cfg["pin_b"])
            self.is_mock = True
        else:
            try:
                self.encoder = LgpioQuadratureEncoder(pin_a=cfg["pin_a"], pin_b=cfg["pin_b"])
                self.is_mock = False
            except Exception as exc:
                logger.warning("Falling back to MockQuadratureEncoder (reason: %s)", exc)
                self.hardware_error = str(exc)
                self.encoder = MockQuadratureEncoder(pin_a=cfg["pin_a"], pin_b=cfg["pin_b"])
                self.is_mock = True

        now = self._clock()
        init_pos = self._read_scaled_position(cfg)
        self._last_scaled_pos: int = init_pos
        self._last_motion_monotonic: float = now

        # Calibration state:
        # On startup (or after clicking Reset/Re-Calibrate), explicit 3-point calibration
        # ("both ends then middle") establishes `center_ratio` and `[cal_min, cal_center, cal_max]`.
        # Thereafter, when `recalibrate_on_each_sweep=True`, every two-end command sweep
        # (`gesture_span >= min_calibration_span`) dynamically updates `[cal_min, cal_center, cal_max]`!
        self.calibrated: bool = False
        self._explicit_center_cal_mode: bool = True
        self.calibration_stage: str = "UNCALIBRATED_SWEEP_ENDS"
        self.cal_min: int = init_pos
        self.cal_max: int = init_pos
        self.cal_center: float = float(init_pos)
        self.sweep_recalibrations_count: int = 0

        # Active command gesture tracking
        self.command_stage: str = "IDLE"  # "IDLE", "SWEEPING", "HALF_ARMED_MIN", "HALF_ARMED_MAX", "ARMED"
        self.gesture_min: int = init_pos
        self.gesture_max: int = init_pos
        self._leg_dir: int = 0
        self._leg_anchor: int = init_pos
        self._leg_extreme: int = init_pos
        self.visited_min_end: bool = False
        self.visited_max_end: bool = False

        # Zone tracking
        self.normalized: float = 0.5
        self.current_zone_index: Optional[int] = None
        self.current_zone: Optional[str] = None
        self._candidate_zone_changed_at: float = now
        self.last_published_zone: Optional[str] = None
        self.published_zones_count: int = 0

        # Callbacks for MQTT bridge
        self._zone_settled_listeners: List[Callable[[str, Dict[str, Any]], None]] = []
        self._telemetry_listeners: List[Callable[[Dict[str, Any]], None]] = []
        self._last_telemetry_pub_monotonic: float = -1e9

        self.encoder.set_change_callback(self._on_encoder_edge)

        self._monitor_thread: Optional[threading.Thread] = None
        if start_monitor:
            self._monitor_thread = threading.Thread(
                target=self._monitor_loop,
                name="ChadburnLeverMonitor",
                daemon=True,
            )
            self._monitor_thread.start()

    def add_zone_settled_listener(self, cb: Callable[[str, Dict[str, Any]], None]) -> None:
        with self._lock:
            self._zone_settled_listeners.append(cb)

    def add_telemetry_listener(self, cb: Callable[[Dict[str, Any]], None]) -> None:
        with self._lock:
            self._telemetry_listeners.append(cb)

    def _read_scaled_position(self, cfg: Optional[Dict[str, Any]] = None) -> int:
        c = cfg or self.config_store.get()
        raw = self.encoder.raw_counts
        if c.get("encoder_mode") == "quad_1x":
            return int(round(raw / 4.0))
        return int(raw)

    def _on_encoder_edge(self, _raw_counts: int) -> None:
        self._wake_event.set()

    def _monitor_loop(self) -> None:
        while not self._stop_monitor:
            self._wake_event.wait(timeout=0.04)
            self._wake_event.clear()
            if self._stop_monitor:
                break
            try:
                self.tick()
            except Exception as exc:
                logger.exception("Error in ChadburnLeverMonitor tick: %s", exc)

    def _disarm_gesture_locked(self, current_pos: int) -> None:
        self.visited_min_end = False
        self.visited_max_end = False
        self.gesture_min = current_pos
        self.gesture_max = current_pos
        self._leg_dir = 0
        self._leg_anchor = current_pos
        self._leg_extreme = current_pos
        self.command_stage = "IDLE"

    def _update_gesture_bounds_locked(self, prev_pos: int, pos: int, min_span: int) -> bool:
        """Update gesture_min/gesture_max and trim stale pre-slip extremes if span was stretched."""
        changed = False
        if pos < self.gesture_min:
            self.gesture_min = pos
            changed = True
        if pos > self.gesture_max:
            self.gesture_max = pos
            changed = True

        # Track most recent directional leg for mid-sweep slip recovery
        if self._leg_dir == 0:
            if pos > prev_pos:
                self._leg_dir = 1
                self._leg_anchor = prev_pos
                self._leg_extreme = pos
            elif pos < prev_pos:
                self._leg_dir = -1
                self._leg_anchor = prev_pos
                self._leg_extreme = pos
        elif self._leg_dir == 1:
            if pos >= self._leg_extreme:
                self._leg_extreme = pos
            elif (self._leg_extreme - pos) >= 2:
                self._leg_anchor = self._leg_extreme
                self._leg_dir = -1
                self._leg_extreme = pos
        elif self._leg_dir == -1:
            if pos <= self._leg_extreme:
                self._leg_extreme = pos
            elif (pos - self._leg_extreme) >= 2:
                self._leg_anchor = self._leg_extreme
                self._leg_dir = 1
                self._leg_extreme = pos

        # If a mid-sweep slip stretched cumulative gesture_span > 1.45 * min_span,
        # and the latest clean directional leg itself spans >= min_span, trim to the latest leg!
        leg_low = min(self._leg_anchor, self._leg_extreme)
        leg_high = max(self._leg_anchor, self._leg_extreme)
        leg_span = leg_high - leg_low
        max_plausible = max(min_span + 10, int(round(min_span * 1.45)))
        if (self.gesture_max - self.gesture_min) > max_plausible and leg_span >= min_span:
            if self.gesture_min != leg_low or self.gesture_max != leg_high:
                self.gesture_min = leg_low
                self.gesture_max = leg_high
                changed = True

        return changed

    def _apply_sweep_recalibration_locked(self, cfg: Dict[str, Any]) -> bool:
        """Update [cal_min, cal_center, cal_max] from current [gesture_min, gesture_max]."""
        changed = (self.cal_min != self.gesture_min) or (self.cal_max != self.gesture_max)
        self.cal_min = self.gesture_min
        self.cal_max = self.gesture_max
        ratio = float(cfg.get("center_ratio", 0.5))
        self.cal_center = self.cal_min + ratio * (self.cal_max - self.cal_min)
        if changed:
            self.sweep_recalibrations_count += 1
            logger.info(
                "Sweep recalibrated lever bounds -> min=%d, center=%.1f, max=%d (span=%d)",
                self.cal_min,
                self.cal_center,
                self.cal_max,
                self.cal_max - self.cal_min,
            )
        return changed

    def _recompute_zone_locked(self, pos: int, cfg: Dict[str, Any], now: float) -> bool:
        zones = cfg.get("zones", [])
        num_zones = len(zones)
        self.normalized = compute_normalized_position(
            pos=pos,
            cal_min=self.cal_min,
            cal_center=self.cal_center,
            cal_max=self.cal_max,
            use_3point_center=bool(cfg.get("use_3point_center", True)),
            invert_direction=bool(cfg.get("invert_direction", False)),
        )
        new_idx = map_normalized_to_zone_index(
            self.normalized,
            num_zones,
            prev_zone_index=self.current_zone_index,
            hysteresis_fraction=float(cfg.get("zone_hysteresis_fraction", 0.15)),
        )
        new_zone = zones[new_idx]["name"] if num_zones > 0 else None
        if new_idx != self.current_zone_index:
            self.current_zone_index = new_idx
            self.current_zone = new_zone
            self._candidate_zone_changed_at = now
            return True
        return False

    def tick(self) -> None:
        """Advance calibration and two-end sweep recalibration/command state machine."""
        cfg = self.config_store.get()
        now = self._clock()

        zone_to_publish: Optional[str] = None
        should_emit_telemetry = False
        new_center_ratio_to_save: Optional[float] = None

        with self._lock:
            mode = str(cfg.get("encoder_mode", "quad_4x"))
            if mode != self._last_encoder_mode:
                self._last_encoder_mode = mode
                self._reset_calibration_locked(cfg, now)

            prev_pos = self._last_scaled_pos
            pos = self._read_scaled_position(cfg)
            moved = pos != prev_pos
            if moved:
                self._last_scaled_pos = pos
                self._last_motion_monotonic = now
                should_emit_telemetry = True

            min_span = int(cfg.get("min_calibration_span", 34))

            if not self.calibrated:
                if pos < self.cal_min:
                    self.cal_min = pos
                if pos > self.cal_max:
                    self.cal_max = pos

                span = self.cal_max - self.cal_min
                midpoint = 0.5 * (self.cal_min + self.cal_max)

                if span > 0:
                    self.normalized = compute_normalized_position(
                        pos=pos,
                        cal_min=self.cal_min,
                        cal_center=midpoint,
                        cal_max=self.cal_max,
                        use_3point_center=False,
                        invert_direction=bool(cfg.get("invert_direction", False)),
                    )

                if span < min_span:
                    self.calibration_stage = "UNCALIBRATED_SWEEP_ENDS"
                else:
                    if self.calibration_stage != "AWAITING_MIDDLE":
                        self.calibration_stage = "AWAITING_MIDDLE"
                        should_emit_telemetry = True

                    tol = float(cfg.get("middle_tolerance_fraction", 0.12)) * span
                    settle_s = float(cfg.get("calibration_settle_ms", 600)) / 1000.0
                    in_middle = abs(pos - midpoint) <= max(1.0, tol)
                    stationary_long_enough = (now - self._last_motion_monotonic) >= settle_s

                    if in_middle and stationary_long_enough:
                        self.cal_center = float(pos) if cfg.get("use_3point_center", True) else midpoint
                        if span > 0 and cfg.get("use_3point_center", True):
                            measured_ratio = (float(pos) - self.cal_min) / float(span)
                            measured_ratio = min(max(measured_ratio, 0.25), 0.75)
                            new_center_ratio_to_save = round(measured_ratio, 4)

                        self.calibrated = True
                        self._explicit_center_cal_mode = False
                        self.calibration_stage = "CALIBRATED"
                        self._disarm_gesture_locked(pos)
                        self.current_zone_index = None
                        self._recompute_zone_locked(pos, cfg, now)
                        should_emit_telemetry = True
                        logger.info(
                            "Initial 3-point calibration locked! min=%d, center=%.1f, max=%d, span=%d -> zone=%r",
                            self.cal_min,
                            self.cal_center,
                            self.cal_max,
                            span,
                            self.current_zone,
                        )
                        if cfg.get("publish_on_calibration_complete", True) and self.current_zone:
                            self.last_published_zone = self.current_zone
                            self.published_zones_count += 1
                            zone_to_publish = self.current_zone
            else:
                # Calibrated operation
                if cfg.get("require_two_end_sweep", True):
                    recal_each = bool(cfg.get("recalibrate_on_each_sweep", True))
                    cmd_settle_s = float(cfg.get("command_settle_ms", 700)) / 1000.0
                    timeout_s = float(cfg.get("gesture_timeout_ms", 6000)) / 1000.0
                    prev_stage = self.command_stage

                    if recal_each:
                        # Span-based self-healing gesture: immune to arbitrary optical encoder slip!
                        if self.command_stage == "IDLE":
                            if moved:
                                self.gesture_min = min(prev_pos, pos)
                                self.gesture_max = max(prev_pos, pos)
                                self._leg_dir = 1 if pos > prev_pos else -1
                                self._leg_anchor = prev_pos
                                self._leg_extreme = pos
                                g_span = self.gesture_max - self.gesture_min
                                if g_span >= min_span:
                                    self.command_stage = "ARMED"
                                    self.visited_min_end = True
                                    self.visited_max_end = True
                                    self._apply_sweep_recalibration_locked(cfg)
                                else:
                                    self.command_stage = "SWEEPING"
                        elif self.command_stage in ("SWEEPING", "HALF_ARMED_MIN", "HALF_ARMED_MAX"):
                            if moved:
                                self._update_gesture_bounds_locked(prev_pos, pos, min_span)
                            g_span = self.gesture_max - self.gesture_min
                            if g_span >= min_span:
                                self.command_stage = "ARMED"
                                self.visited_min_end = True
                                self.visited_max_end = True
                                self._apply_sweep_recalibration_locked(cfg)
                            elif (now - self._last_motion_monotonic) >= timeout_s:
                                self._disarm_gesture_locked(pos)
                        elif self.command_stage == "ARMED":
                            # Continue capturing exact physical stops if user presses further before settling
                            if moved and self._update_gesture_bounds_locked(prev_pos, pos, min_span):
                                self._apply_sweep_recalibration_locked(cfg)
                    else:
                        # Fixed-bound two-end sweep (when recalibrate_on_each_sweep is disabled)
                        span = max(1, self.cal_max - self.cal_min)
                        end_tol = max(1.0, float(cfg.get("end_threshold_fraction", 0.08)) * span)
                        if self.command_stage == "IDLE":
                            if moved:
                                if prev_pos <= (self.cal_min + end_tol) or pos <= (self.cal_min + end_tol):
                                    self.visited_min_end = True
                                if prev_pos >= (self.cal_max - end_tol) or pos >= (self.cal_max - end_tol):
                                    self.visited_max_end = True
                                if self.visited_min_end and self.visited_max_end:
                                    self.command_stage = "ARMED"
                                elif self.visited_min_end:
                                    self.command_stage = "HALF_ARMED_MIN"
                                elif self.visited_max_end:
                                    self.command_stage = "HALF_ARMED_MAX"
                        elif self.command_stage in ("HALF_ARMED_MIN", "HALF_ARMED_MAX"):
                            if pos <= (self.cal_min + end_tol):
                                self.visited_min_end = True
                            if pos >= (self.cal_max - end_tol):
                                self.visited_max_end = True
                            if self.visited_min_end and self.visited_max_end:
                                self.command_stage = "ARMED"
                            elif (now - self._last_motion_monotonic) >= timeout_s:
                                self._disarm_gesture_locked(pos)

                    # Recompute zone using (potentially freshly recalibrated!) [cal_min, cal_center, cal_max]
                    if self._recompute_zone_locked(pos, cfg, now):
                        should_emit_telemetry = True

                    if self.command_stage != prev_stage:
                        should_emit_telemetry = True

                    if self.command_stage == "ARMED":
                        if (now - self._last_motion_monotonic) >= cmd_settle_s and self.current_zone is not None:
                            self.last_published_zone = self.current_zone
                            self.published_zones_count += 1
                            zone_to_publish = self.current_zone
                            self._disarm_gesture_locked(pos)
                            should_emit_telemetry = True
                            logger.info(
                                "Sweep command settled -> transmitting zone %r (bounds [%d .. %.1f .. %d])",
                                zone_to_publish,
                                self.cal_min,
                                self.cal_center,
                                self.cal_max,
                            )
                else:
                    # Direct tracking fallback mode
                    if self._recompute_zone_locked(pos, cfg, now):
                        should_emit_telemetry = True
                    lever_settle_s = float(cfg.get("lever_settle_ms", 350)) / 1000.0
                    zone_age = now - self._candidate_zone_changed_at
                    motion_idle = now - self._last_motion_monotonic
                    if (
                        self.current_zone is not None
                        and self.current_zone != self.last_published_zone
                        and zone_age >= lever_settle_s
                        and motion_idle >= min(lever_settle_s, 0.15)
                    ):
                        self.last_published_zone = self.current_zone
                        self.published_zones_count += 1
                        zone_to_publish = self.current_zone
                        should_emit_telemetry = True

            if should_emit_telemetry:
                if zone_to_publish is None and (now - self._last_telemetry_pub_monotonic) < 0.12:
                    should_emit_telemetry = False
                else:
                    self._last_telemetry_pub_monotonic = now

        if new_center_ratio_to_save is not None:
            try:
                self.config_store.update({"center_ratio": new_center_ratio_to_save})
            except Exception as exc:
                logger.warning("Failed saving center_ratio: %s", exc)

        if zone_to_publish is not None or should_emit_telemetry:
            snapshot = self.get_state()
            if zone_to_publish is not None:
                for fn in list(self._zone_settled_listeners):
                    try:
                        fn(zone_to_publish, snapshot)
                    except Exception as exc:
                        logger.error("Zone listener error: %s", exc)
            for fn in list(self._telemetry_listeners):
                try:
                    fn(snapshot)
                except Exception as exc:
                    logger.debug("Telemetry listener error: %s", exc)

    def _reset_calibration_locked(self, cfg: Dict[str, Any], now: float) -> None:
        pos = self._read_scaled_position(cfg)
        self._last_scaled_pos = pos
        self._last_motion_monotonic = now
        self.calibrated = False
        self._explicit_center_cal_mode = True
        self.calibration_stage = "UNCALIBRATED_SWEEP_ENDS"
        self._disarm_gesture_locked(pos)
        self.cal_min = pos
        self.cal_max = pos
        self.cal_center = float(pos)
        self.normalized = 0.5
        self.current_zone_index = None
        self.current_zone = None
        self.last_published_zone = None

    # ------------------------------------------------------------------
    # Public Calibration & Override Controls (Web UI + API)
    # ------------------------------------------------------------------

    def reset_calibration(self) -> Dict[str, Any]:
        cfg = self.config_store.get()
        with self._lock:
            self._reset_calibration_locked(cfg, self._clock())
        self._emit_telemetry_now()
        return self.get_state()

    def set_manual_point(self, point: str) -> Dict[str, Any]:
        cfg = self.config_store.get()
        with self._lock:
            pos = self._read_scaled_position(cfg)
            p = point.strip().lower()
            if p == "min":
                self.cal_min = pos
                if self.cal_max < self.cal_min:
                    self.cal_max = self.cal_min
            elif p == "max":
                self.cal_max = pos
                if self.cal_min > self.cal_max:
                    self.cal_min = self.cal_max
            elif p == "center":
                self.cal_center = float(pos)
            else:
                raise ValueError(f"Unknown calibration point: {point!r}")
        self.tick()
        self._emit_telemetry_now()
        return self.get_state()

    def force_lock_calibration(self) -> Dict[str, Any]:
        cfg = self.config_store.get()
        ratio_to_save: Optional[float] = None
        with self._lock:
            if self.cal_max <= self.cal_min:
                raise ValueError("Move the lever to establish a non-zero span before locking calibration.")
            if not (self.cal_min < self.cal_center < self.cal_max):
                self.cal_center = 0.5 * (self.cal_min + self.cal_max)
            else:
                ratio_to_save = round((self.cal_center - self.cal_min) / (self.cal_max - self.cal_min), 4)
            self.calibrated = True
            self._explicit_center_cal_mode = False
            self.calibration_stage = "CALIBRATED"
            pos = self._read_scaled_position(cfg)
            self._disarm_gesture_locked(pos)
            self.last_published_zone = None
        if ratio_to_save is not None:
            self.config_store.update({"center_ratio": ratio_to_save})
        self.tick()
        self._emit_telemetry_now()
        return self.get_state()

    def update_config(self, patch: Dict[str, Any]) -> Dict[str, Any]:
        cfg = self.config_store.update(patch)
        with self._lock:
            if "require_two_end_sweep" in patch or "recalibrate_on_each_sweep" in patch:
                self._disarm_gesture_locked(self._read_scaled_position(cfg))
        self.tick()
        self._emit_telemetry_now()
        return cfg

    def _emit_telemetry_now(self) -> None:
        snapshot = self.get_state()
        for fn in list(self._telemetry_listeners):
            try:
                fn(snapshot)
            except Exception:
                pass

    def shutdown(self) -> None:
        self._stop_monitor = True
        self._wake_event.set()
        self.encoder.close()

    def get_state(self) -> Dict[str, Any]:
        cfg = self.config_store.get()
        with self._lock:
            pos = self._read_scaled_position(cfg)
            span = self.cal_max - self.cal_min
            gesture_span = self.gesture_max - self.gesture_min
            midpoint = 0.5 * (self.cal_min + self.cal_max)
            return {
                "raw_counts": self.encoder.raw_counts,
                "position": pos,
                "glitch_count": getattr(self.encoder, "glitch_count", 0),
                "normalized": round(self.normalized, 4),
                "calibrated": self.calibrated,
                "calibration_stage": self.calibration_stage,
                "command_stage": self.command_stage,
                "gesture_min": self.gesture_min,
                "gesture_max": self.gesture_max,
                "gesture_span": gesture_span,
                "sweep_recalibrations_count": self.sweep_recalibrations_count,
                "visited_min_end": self.visited_min_end,
                "visited_max_end": self.visited_max_end,
                "cal_min": self.cal_min,
                "cal_center": round(self.cal_center, 2),
                "cal_max": self.cal_max,
                "midpoint": round(midpoint, 2),
                "observed_span": span,
                "min_calibration_span": cfg.get("min_calibration_span", 34),
                "current_zone_index": self.current_zone_index,
                "current_zone": self.current_zone,
                "last_published_zone": self.last_published_zone,
                "published_zones_count": self.published_zones_count,
                "is_mock": self.is_mock,
                "hardware_error": self.hardware_error,
                "config": cfg,
            }
