"""Hardware controller, single-owner I2C worker, and deterministic MockMotorKit for Porthole."""

from __future__ import annotations

import atexit
import logging
import queue
import signal
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

from config_store import (
    ConfigStore,
    MAX_SOLENOID_PULSE_MS,
    MIN_SOLENOID_COOLDOWN_MS,
)

logger = logging.getLogger("porthole.hardware")

# Match adafruit_motor.stepper constants
FORWARD = 1
BACKWARD = 2

SINGLE = 1
DOUBLE = 2
INTERLEAVE = 3
MICROSTEP = 4
X27_NATIVE = 5

STYLE_MAP: Dict[str, int] = {
    "SINGLE": SINGLE,
    "DOUBLE": DOUBLE,
    "INTERLEAVE": INTERLEAVE,
    "MICROSTEP": MICROSTEP,
    "X27_NATIVE": X27_NATIVE,
}

STYLE_NAME_MAP: Dict[int, str] = {v: k for k, v in STYLE_MAP.items()}

# Switec X27.168 (Adafruit #2424) native 6-step bipolar commutation table:
# Pairs of (motor1.throttle, motor2.throttle) where None = Hi-Z off
X27_COMMUTATION_TABLE: List[Tuple[Optional[float], Optional[float]]] = [
    (1.0, 1.0),
    (1.0, None),
    (None, -1.0),
    (-1.0, -1.0),
    (-1.0, None),
    (None, 1.0),
]


class EmergencyStopInterrupt(Exception):
    """Raised internally when an Emergency Stop interrupts an active hardware operation."""


def resolve_physical_direction(logical_positive: bool, invert_direction: bool) -> int:
    """Map logical step direction (+ / CW vs - / CCW) to physical stepper direction constant."""
    if not invert_direction:
        return FORWARD if logical_positive else BACKWARD
    return BACKWARD if logical_positive else FORWARD


def compute_step_delays_ms(
    total_steps: int,
    step_delay_ms: float,
    ramp_enabled: bool = True,
    start_delay_ms: float = 14.0,
    ramp_steps: int = 25,
) -> List[float]:
    """Compute per-step delay profile in milliseconds with trapezoidal or triangle ramping.

    Guarantees:
    - Smooth linear interpolation between start_delay_ms and step_delay_ms over ramp_steps.
    - Short moves (total_steps < 2 * ramp_steps) produce a symmetric triangle profile.
    - Never divides by zero and never produces negative delays.
    """
    if total_steps <= 0:
        return []

    target_ms = max(0.0, float(step_delay_ms))
    start_ms = max(target_ms, float(start_delay_ms))
    r_steps = int(ramp_steps)

    if not ramp_enabled or r_steps <= 0 or start_ms <= target_ms:
        return [target_ms] * total_steps

    delays: List[float] = []
    span = start_ms - target_ms
    for i in range(total_steps):
        dist_from_end = min(i, total_steps - 1 - i)
        if dist_from_end >= r_steps:
            delay = target_ms
        else:
            frac = dist_from_end / float(r_steps)
            delay = start_ms - (frac * span)
        delays.append(max(0.0, delay))
    return delays


def compute_step_delays_s(
    total_steps: int,
    step_delay_ms: float,
    ramp_enabled: bool = True,
    start_delay_ms: float = 14.0,
    ramp_steps: int = 25,
) -> List[float]:
    """Compute per-step delay profile in seconds."""
    return [
        d / 1000.0
        for d in compute_step_delays_ms(
            total_steps=total_steps,
            step_delay_ms=step_delay_ms,
            ramp_enabled=ramp_enabled,
            start_delay_ms=start_delay_ms,
            ramp_steps=ramp_steps,
        )
    ]


class SpyStepper:
    """Deterministic spy/mock replacement for adafruit_motor.stepper.StepperMotor."""

    def __init__(self, kit: "MockMotorKit") -> None:
        self._kit = kit
        self.coils_energized: bool = False
        self.last_direction: Optional[int] = None
        self.last_style: Optional[int] = None
        self.step_count: int = 0
        self.release_count: int = 0

    def onestep(self, *, direction: int = FORWARD, style: int = SINGLE) -> int:
        self._kit._enter_i2c("stepper1.onestep")
        try:
            if direction not in (FORWARD, BACKWARD):
                raise ValueError(f"Invalid direction: {direction}")
            if style not in (SINGLE, DOUBLE, INTERLEAVE, MICROSTEP):
                raise ValueError(f"Unsupported step style: {style}")
            self.coils_energized = True
            self.last_direction = direction
            self.last_style = style
            self.step_count += 1
            self._kit._record_event(
                "stepper1.onestep",
                {"direction": direction, "style": style},
            )
            return self.step_count
        finally:
            self._kit._exit_i2c()

    def release(self) -> None:
        self._kit._enter_i2c("stepper1.release")
        try:
            self.coils_energized = False
            self.release_count += 1
            self._kit._record_event("stepper1.release", {})
        finally:
            self._kit._exit_i2c()


class SpyMotor:
    """Deterministic spy/mock replacement for adafruit_motor.motor.DCMotor."""

    def __init__(self, kit: "MockMotorKit", name: str) -> None:
        self._kit = kit
        self.name = name
        self._throttle: Optional[float] = None
        self.history: List[Tuple[float, Optional[float]]] = []

    @property
    def throttle(self) -> Optional[float]:
        return self._throttle

    @throttle.setter
    def throttle(self, value: Optional[float]) -> None:
        self._kit._enter_i2c(f"{self.name}.throttle")
        try:
            if value is not None:
                val = float(value)
                if val < -1.0 or val > 1.0:
                    raise ValueError("Throttle must be None or between -1.0 and +1.0")
                value = val
            self._throttle = value
            self.history.append((time.monotonic(), value))
            self._kit._record_event(f"{self.name}.throttle", {"value": value})
        finally:
            self._kit._exit_i2c()


class MockMotorKit:
    """Deterministic spy/mock replacement for adafruit_motorkit.MotorKit.

    Simulates PCA9685 I2C single-owner constraints (detecting any concurrent I2C
    register access across threads) and enforces MotorKit's mutual exclusion
    between stepper1 and motor1/motor2.
    """

    def __init__(
        self,
        address: int = 0x60,
        steppers_microsteps: int = 16,
        pwm_frequency: float = 1600.0,
        i2c_delay_s: float = 0.0,
    ) -> None:
        self.address = address
        self.steppers_microsteps = steppers_microsteps
        self.pwm_frequency = pwm_frequency
        self.i2c_delay_s = i2c_delay_s

        self._stepper1: Optional[SpyStepper] = None
        self._motor1: Optional[SpyMotor] = None
        self._motor2: Optional[SpyMotor] = None
        self._motor4: Optional[SpyMotor] = None

        self._spy_stepper1 = SpyStepper(self)
        self._spy_motor1 = SpyMotor(self, "motor1")
        self._spy_motor2 = SpyMotor(self, "motor2")
        self._spy_motor4 = SpyMotor(self, "motor4")

        self._meta_lock = threading.Lock()
        self.active_i2c_calls: int = 0
        self.max_concurrent_i2c_calls: int = 0
        self.i2c_collisions: int = 0
        self.call_log: List[Dict[str, Any]] = []
        self.on_step_hook: Optional[Callable[[int, Dict[str, Any]], None]] = None

    def _enter_i2c(self, op: str) -> None:
        with self._meta_lock:
            self.active_i2c_calls += 1
            if self.active_i2c_calls > self.max_concurrent_i2c_calls:
                self.max_concurrent_i2c_calls = self.active_i2c_calls
            if self.active_i2c_calls > 1:
                self.i2c_collisions += 1
                raise RuntimeError(
                    f"I2C concurrency collision on {op}! active_i2c_calls={self.active_i2c_calls}"
                )
        if self.i2c_delay_s > 0:
            time.sleep(self.i2c_delay_s)

    def _exit_i2c(self) -> None:
        with self._meta_lock:
            self.active_i2c_calls -= 1

    def _record_event(self, op: str, details: Dict[str, Any]) -> None:
        entry = {
            "timestamp": time.monotonic(),
            "thread": threading.current_thread().name,
            "op": op,
            **details,
        }
        with self._meta_lock:
            self.call_log.append(entry)
            step_num = len(self.call_log)
        if self.on_step_hook is not None and op in ("stepper1.onestep", "x27.step"):
            self.on_step_hook(step_num, entry)

    @property
    def stepper1(self) -> SpyStepper:
        if self._stepper1 is None:
            if self._motor1 is not None or self._motor2 is not None:
                raise RuntimeError("Cannot use stepper1 at the same time as motor1 or motor2.")
            self._stepper1 = self._spy_stepper1
        return self._stepper1

    @property
    def motor1(self) -> SpyMotor:
        if self._motor1 is None:
            if self._stepper1 is not None:
                raise RuntimeError("Cannot use motor1 at the same time as stepper1.")
            self._motor1 = self._spy_motor1
        return self._motor1

    @property
    def motor2(self) -> SpyMotor:
        if self._motor2 is None:
            if self._stepper1 is not None:
                raise RuntimeError("Cannot use motor2 at the same time as stepper1.")
            self._motor2 = self._spy_motor2
        return self._motor2

    @property
    def motor4(self) -> SpyMotor:
        if self._motor4 is None:
            self._motor4 = self._spy_motor4
        return self._motor4

    @property
    def any_stepper_coils_energized(self) -> bool:
        """Return True if either stepper1 coils or motor1/motor2 H-bridges are energized."""
        s1_on = self._spy_stepper1.coils_energized
        m1_on = self._spy_motor1.throttle not in (None, 0.0)
        m2_on = self._spy_motor2.throttle not in (None, 0.0)
        return bool(s1_on or m1_on or m2_on)


@dataclass
class WorkerCommand:
    """Command envelope processed by the dedicated single-owner hardware worker thread."""

    kind: str  # "jog", "home", "move_to_step", "move_to_zone", "ring_bell", "stress_test"
    params: Dict[str, Any] = field(default_factory=dict)
    created_at: float = field(default_factory=time.monotonic)
    done_event: threading.Event = field(default_factory=threading.Event)
    result: Dict[str, Any] = field(default_factory=dict)


class PortholeController:
    """Single-owner thread-safe controller for the Porthole Stepper (M1/M2) & Bell Solenoid (M4).

    All I2C transactions against MotorKit (0x60) are:
    1. Driven by a dedicated background hardware worker thread (`I2CHardwareWorker`), and
    2. Guarded by a strict hardware mutex (`self._i2c_lock`) on every low-level PCA9685 call.
    """

    def __init__(
        self,
        config_store: Optional[ConfigStore] = None,
        kit: Optional[Any] = None,
        force_mock: bool = False,
        address: int = 0x60,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.config_store = config_store or ConfigStore()
        self._clock = clock

        # Strict mutex lock serializing all low-level MotorKit / PCA9685 I2C transactions
        self._i2c_lock = threading.Lock()
        # Mutex serializing solenoid bell pulse & cooldown checks across threads
        self._bell_lock = threading.Lock()
        # State lock protecting controller state variables and command handoff
        self._state_lock = threading.RLock()

        self.is_mock = False
        self.hardware_error: Optional[str] = None
        if kit is not None:
            self._kit = kit
            self.is_mock = isinstance(kit, MockMotorKit)
        elif force_mock:
            self._kit = MockMotorKit(address=address)
            self.is_mock = True
        else:
            try:
                from adafruit_motorkit import MotorKit  # type: ignore

                self._kit = MotorKit(address=address)
                self.is_mock = False
            except Exception as exc:
                logger.warning("Falling back to MockMotorKit (reason: %s)", exc)
                self.hardware_error = str(exc)
                self._kit = MockMotorKit(address=address)
                self.is_mock = True

        # Coordinate & commutation state
        self.current_step: int = 0
        self.target_step: int = 0
        self.active_zone: Optional[str] = None
        self.is_calibrated: bool = False
        self.state: str = "IDLE"  # IDLE, MOVING, HOMING_SWEEP, BELL_RINGING, STRESS_TEST, ESTOPPED
        self.coils_energized: bool = False
        self.solenoid_energized: bool = False
        self._x27_phase: int = 0
        self._active_driver_family: Optional[str] = None  # "stepper1" or "x27"
        self._state_listeners: List[Callable[[Dict[str, Any]], None]] = []

        # Telemetry & test verification counters
        self.total_steps_executed: int = 0
        self.bell_rings_count: int = 0
        self.cooldown_blocks_count: int = 0
        self.last_clamped_pulse_ms: Optional[int] = None
        self._last_bell_end_monotonic: float = -1e9
        self.event_history: List[Dict[str, Any]] = []
        self._max_history = 500

        # Optional test hooks for deterministic mid-move / mid-pulse assertions
        self.on_step_callback: Optional[Callable[[int, str], None]] = None
        self._pulse_abort_hook: Optional[Callable[[float], None]] = None

        # Worker thread coordination
        self._pending_cmd: Optional[WorkerCommand] = None
        self._worker_busy: bool = False
        self._wake_event = threading.Event()
        self._interrupt_event = threading.Event()
        self._estop_event = threading.Event()
        self._stop_worker = False

        # Ensure hardware starts completely idle/de-energized on startup
        self._i2c_startup_deenergize()

        # Start single-owner hardware worker thread
        self._worker_thread = threading.Thread(
            target=self._worker_loop,
            name="I2CHardwareWorker",
            daemon=True,
        )
        self._worker_thread.start()

    # ------------------------------------------------------------------
    # Low-level serialized I2C hardware primitives (Criterion 1 & 4)
    # ------------------------------------------------------------------

    def add_state_listener(self, listener: Callable[[Dict[str, Any]], None]) -> None:
        """Register a callback invoked whenever a command finishes or controller state updates."""
        with self._state_lock:
            self._state_listeners.append(listener)

    def _notify_state_listeners(self) -> None:
        snapshot = self.get_state()
        for fn in list(self._state_listeners):
            try:
                fn(snapshot)
            except Exception as exc:
                logger.warning("State listener error: %s", exc)

    def _record_controller_event(self, event_type: str, **data: Any) -> None:
        with self._state_lock:
            entry = {
                "timestamp": self._clock(),
                "event": event_type,
                "step": self.current_step,
                "state": self.state,
                **data,
            }
            self.event_history.append(entry)
            if len(self.event_history) > self._max_history:
                self.event_history = self.event_history[-self._max_history :]

    def _i2c_startup_deenergize(self) -> None:
        """De-energize M4 solenoid and M1/M2 stepper coils on initialization."""
        with self._i2c_lock:
            try:
                self._kit.motor4.throttle = None
                self.solenoid_energized = False
            except Exception as exc:
                logger.error("Failed to idle motor4 on startup: %s", exc)
            try:
                self._kit.stepper1.release()
                self._active_driver_family = "stepper1"
                self.coils_energized = False
            except Exception as exc:
                logger.error("Failed to release stepper1 on startup: %s", exc)

    def _i2c_switch_driver_family_locked(self, target_family: str) -> None:
        """Switch cleanly between 'stepper1' (SINGLE/DOUBLE/INTERLEAVE/MICROSTEP) and 'x27' (motor1/motor2).

        Caller MUST hold `self._i2c_lock`.
        """
        if self._active_driver_family == target_family:
            return

        if target_family == "x27":
            # Release stepper1 and clear MotorKit guard so motor1/motor2 can be used
            if getattr(self._kit, "_stepper1", None) is not None:
                try:
                    self._kit._stepper1.release()
                finally:
                    self._kit._stepper1 = None
            self.coils_energized = False
            self._active_driver_family = "x27"
        elif target_family == "stepper1":
            # Release motor1/motor2 to Hi-Z and clear MotorKit guard so stepper1 can be used
            if getattr(self._kit, "_motor1", None) is not None:
                try:
                    self._kit._motor1.throttle = None
                finally:
                    self._kit._motor1 = None
            if getattr(self._kit, "_motor2", None) is not None:
                try:
                    self._kit._motor2.throttle = None
                finally:
                    self._kit._motor2 = None
            self.coils_energized = False
            self._active_driver_family = "stepper1"

    def _i2c_step_once(self, logical_positive: bool, step_mode_name: str, invert_direction: bool) -> int:
        """Execute a single physical step under `self._i2c_lock` and update `self.current_step`."""
        phys_dir = resolve_physical_direction(logical_positive, invert_direction)
        style_code = STYLE_MAP.get(step_mode_name.upper(), SINGLE)

        with self._i2c_lock:
            if style_code == X27_NATIVE:
                self._i2c_switch_driver_family_locked("x27")
                if phys_dir == FORWARD:
                    self._x27_phase = (self._x27_phase + 1) % len(X27_COMMUTATION_TABLE)
                else:
                    self._x27_phase = (self._x27_phase - 1) % len(X27_COMMUTATION_TABLE)
                t1, t2 = X27_COMMUTATION_TABLE[self._x27_phase]
                self._kit.motor1.throttle = t1
                self._kit.motor2.throttle = t2
                if isinstance(self._kit, MockMotorKit):
                    self._kit._record_event(
                        "x27.step",
                        {
                            "direction": phys_dir,
                            "phase": self._x27_phase,
                            "m1": t1,
                            "m2": t2,
                        },
                    )
            else:
                self._i2c_switch_driver_family_locked("stepper1")
                self._kit.stepper1.onestep(direction=phys_dir, style=style_code)

            with self._state_lock:
                self.coils_energized = True
                self.current_step += 1 if logical_positive else -1
                self.total_steps_executed += 1
                curr = self.current_step
                st = self.state

        if self.on_step_callback is not None:
            self.on_step_callback(curr, st)
        return curr

    def _i2c_release_stepper(self) -> None:
        """De-energize all stepper coils (both stepper1 and motor1/motor2) under `self._i2c_lock`."""
        with self._i2c_lock:
            if getattr(self._kit, "_stepper1", None) is not None:
                self._kit.stepper1.release()
            if getattr(self._kit, "_motor1", None) is not None:
                self._kit.motor1.throttle = None
            if getattr(self._kit, "_motor2", None) is not None:
                self._kit.motor2.throttle = None
            # If neither was instantiated yet, instantiate and release stepper1 cleanly
            if (
                getattr(self._kit, "_stepper1", None) is None
                and getattr(self._kit, "_motor1", None) is None
                and getattr(self._kit, "_motor2", None) is None
            ):
                self._kit.stepper1.release()
                self._active_driver_family = "stepper1"
            with self._state_lock:
                self.coils_energized = False

    def _i2c_set_solenoid_throttle(self, value: Optional[float]) -> None:
        """Set motor4 (bell solenoid) throttle under `self._i2c_lock`."""
        with self._i2c_lock:
            self._kit.motor4.throttle = value
            with self._state_lock:
                self.solenoid_energized = value not in (None, 0.0)

    def _i2c_emergency_release_all(self) -> None:
        """Cut solenoid (throttle = 0.0 then None) and release stepper coils under `self._i2c_lock`."""
        with self._i2c_lock:
            try:
                self._kit.motor4.throttle = 0.0
            except Exception as exc:
                logger.error("Emergency stop motor4 brake error: %s", exc)
            try:
                self._kit.motor4.throttle = None
            except Exception as exc:
                logger.error("Emergency stop motor4 Hi-Z release error: %s", exc)
            with self._state_lock:
                self.solenoid_energized = False

            try:
                if getattr(self._kit, "_motor1", None) is not None:
                    self._kit.motor1.throttle = None
                    self._kit._motor1 = None
                if getattr(self._kit, "_motor2", None) is not None:
                    self._kit.motor2.throttle = None
                    self._kit._motor2 = None
                self._kit.stepper1.release()
                self._active_driver_family = "stepper1"
            except Exception as exc:
                logger.error("Emergency stop stepper1 release error: %s", exc)
            with self._state_lock:
                self.coils_energized = False

    # ------------------------------------------------------------------
    # Solenoid Thermal/Electrical Protection & Fail-Safe Pulse (Criterion 4)
    # ------------------------------------------------------------------

    def _execute_solenoid_pulse(
        self,
        pulse_ms: Optional[int] = None,
        throttle: Optional[float] = None,
        polarity: Optional[str] = None,
        idle_mode: Optional[str] = None,
        on_cooldown: str = "block",  # "block" or "delay"
        strict_limit: bool = False,
        allow_interrupt: bool = False,
    ) -> Dict[str, Any]:
        """Execute a thermally-protected solenoid bell strike with guaranteed idle restoration."""
        with self._bell_lock:
            return self._execute_solenoid_pulse_locked(
                pulse_ms=pulse_ms,
                throttle=throttle,
                polarity=polarity,
                idle_mode=idle_mode,
                on_cooldown=on_cooldown,
                strict_limit=strict_limit,
                allow_interrupt=allow_interrupt,
            )

    def _execute_solenoid_pulse_locked(
        self,
        pulse_ms: Optional[int] = None,
        throttle: Optional[float] = None,
        polarity: Optional[str] = None,
        idle_mode: Optional[str] = None,
        on_cooldown: str = "block",  # "block" or "delay"
        strict_limit: bool = False,
        allow_interrupt: bool = False,
    ) -> Dict[str, Any]:
        cfg = self.config_store.get()
        raw_pulse_ms = int(pulse_ms if pulse_ms is not None else cfg["bell_pulse_ms"])
        if raw_pulse_ms <= 0:
            raise ValueError("pulse_ms must be positive")
        if strict_limit and raw_pulse_ms > MAX_SOLENOID_PULSE_MS:
            raise ValueError(
                f"pulse_ms ({raw_pulse_ms}) exceeds hard safety ceiling of {MAX_SOLENOID_PULSE_MS} ms"
            )

        # Hard backend safety ceiling: clamp to MAX_SOLENOID_PULSE_MS (500 ms)
        effective_pulse_ms = min(max(raw_pulse_ms, 1), MAX_SOLENOID_PULSE_MS)
        was_clamped = effective_pulse_ms != raw_pulse_ms
        with self._state_lock:
            self.last_clamped_pulse_ms = effective_pulse_ms

        cooldown_ms = max(MIN_SOLENOID_COOLDOWN_MS, int(cfg.get("bell_cooldown_ms", 250)))
        cooldown_s = cooldown_ms / 1000.0

        now = self._clock()
        elapsed_since_last = now - self._last_bell_end_monotonic
        if elapsed_since_last < cooldown_s:
            remaining_s = cooldown_s - elapsed_since_last
            if on_cooldown == "block":
                with self._state_lock:
                    self.cooldown_blocks_count += 1
                self._record_controller_event(
                    "bell_cooldown_blocked",
                    remaining_cooldown_ms=round(remaining_s * 1000.0, 2),
                )
                return {
                    "ok": False,
                    "status": "cooldown_blocked",
                    "remaining_cooldown_ms": round(remaining_s * 1000.0, 2),
                }
            else:
                # Delay until mandatory cooldown expires
                self._wait_interruptible(remaining_s, allow_cmd_interrupt=allow_interrupt)
                if self._estop_event.is_set() or (allow_interrupt and self._interrupt_event.is_set()):
                    return {"ok": False, "status": "interrupted_during_cooldown"}

        mag = float(throttle if throttle is not None else cfg["bell_throttle"])
        mag = min(max(mag, 0.0), 1.0)
        pol = str(polarity if polarity is not None else cfg["bell_polarity"]).strip()
        signed_throttle = -mag if pol == "-" else mag

        resolved_idle_mode = str(idle_mode if idle_mode is not None else cfg["bell_idle_mode"]).lower()
        idle_throttle: Optional[float] = 0.0 if resolved_idle_mode == "brake" else None

        duration_s = effective_pulse_ms / 1000.0
        prev_state = self.state
        with self._state_lock:
            if self.state == "IDLE":
                self.state = "BELL_RINGING"

        # Mandatory try...finally block guaranteeing solenoid restoration to idle state
        try:
            self._i2c_set_solenoid_throttle(signed_throttle)
            self._record_controller_event(
                "bell_pulse_start",
                requested_pulse_ms=raw_pulse_ms,
                effective_pulse_ms=effective_pulse_ms,
                clamped=was_clamped,
                signed_throttle=signed_throttle,
                idle_mode=resolved_idle_mode,
            )

            elapsed = 0.0
            slice_s = 0.005
            while elapsed < duration_s:
                if self._estop_event.is_set():
                    raise EmergencyStopInterrupt("Emergency Stop during solenoid pulse")
                if allow_interrupt and self._interrupt_event.is_set():
                    break
                if self._pulse_abort_hook is not None:
                    self._pulse_abort_hook(elapsed)
                wait_s = min(slice_s, duration_s - elapsed)
                if self._estop_event.wait(timeout=wait_s):
                    raise EmergencyStopInterrupt("Emergency Stop during solenoid pulse")
                elapsed += wait_s

            with self._state_lock:
                self.bell_rings_count += 1
        finally:
            if self._estop_event.is_set():
                # Specification Section 5: cuts the solenoid (throttle = 0 then None)
                try:
                    self._i2c_set_solenoid_throttle(0.0)
                finally:
                    self._i2c_set_solenoid_throttle(None)
            else:
                self._i2c_set_solenoid_throttle(idle_throttle)

            with self._state_lock:
                self._last_bell_end_monotonic = self._clock()
                if self.state == "BELL_RINGING":
                    self.state = prev_state if prev_state != "BELL_RINGING" else "IDLE"

            self._record_controller_event(
                "bell_pulse_end",
                effective_pulse_ms=effective_pulse_ms,
                restored_idle_throttle=None if self._estop_event.is_set() else idle_throttle,
            )

        return {
            "ok": True,
            "status": "rang",
            "requested_pulse_ms": raw_pulse_ms,
            "effective_pulse_ms": effective_pulse_ms,
            "clamped": was_clamped,
            "signed_throttle": signed_throttle,
            "idle_throttle": idle_throttle,
        }

    # ------------------------------------------------------------------
    # Dedicated Single-Owner Hardware Worker Thread Loop
    # ------------------------------------------------------------------

    def _wait_interruptible(self, duration_s: float, allow_cmd_interrupt: bool = True) -> bool:
        """Sleep for `duration_s`, waking early if E-Stop or (optionally) a command interrupt occurs."""
        if duration_s <= 0:
            return self._estop_event.is_set() or (allow_cmd_interrupt and self._interrupt_event.is_set())
        deadline = self._clock() + duration_s
        while True:
            if self._estop_event.is_set():
                return True
            if allow_cmd_interrupt and self._interrupt_event.is_set():
                return True
            remaining = deadline - self._clock()
            if remaining <= 0:
                return False
            wait_slice = min(remaining, 0.002)
            if allow_cmd_interrupt:
                self._interrupt_event.wait(timeout=wait_slice)
            else:
                self._estop_event.wait(timeout=wait_slice)
            if self._estop_event.is_set() or (allow_cmd_interrupt and self._interrupt_event.is_set()):
                return True

    def _worker_loop(self) -> None:
        while not self._stop_worker:
            self._wake_event.wait(timeout=0.05)
            if self._stop_worker:
                break

            with self._state_lock:
                if self._estop_event.is_set():
                    if self._pending_cmd is not None:
                        self._pending_cmd.result = {
                            "ok": False,
                            "status": "emergency_stopped",
                            "step": self.current_step,
                        }
                        self._pending_cmd.done_event.set()
                    self._pending_cmd = None
                    self._interrupt_event.clear()
                    self._wake_event.clear()
                    continue

                cmd = self._pending_cmd
                self._pending_cmd = None
                self._interrupt_event.clear()
                if cmd is None:
                    self._worker_busy = False
                    self._wake_event.clear()
                    continue
                self._worker_busy = True

            try:
                res = self._dispatch_worker_command(cmd)
                cmd.result = res
            except EmergencyStopInterrupt:
                cmd.result = {"ok": False, "status": "emergency_stopped", "step": self.current_step}
            except Exception as exc:
                logger.exception("Error executing command %s: %s", cmd.kind, exc)
                cmd.result = {"ok": False, "status": "error", "error": str(exc)}
            finally:
                with self._state_lock:
                    if self._pending_cmd is None:
                        self._worker_busy = False
                        if not self._estop_event.is_set():
                            self.state = "IDLE"
                cmd.done_event.set()
                self._notify_state_listeners()

    def _dispatch_worker_command(self, cmd: WorkerCommand) -> Dict[str, Any]:
        kind = cmd.kind
        p = cmd.params
        if kind == "ring_bell":
            return self._execute_solenoid_pulse(
                pulse_ms=p.get("pulse_ms"),
                throttle=p.get("throttle"),
                polarity=p.get("polarity"),
                idle_mode=p.get("idle_mode"),
                on_cooldown=p.get("on_cooldown", "block"),
                strict_limit=p.get("strict_limit", False),
                allow_interrupt=False,
            )
        if kind == "jog":
            return self._worker_jog(steps=int(p["steps"]))
        if kind == "home":
            return self._worker_home(
                homing_steps=p.get("homing_steps"),
                move_to_dial_min=p.get("move_to_dial_min"),
            )
        if kind == "move_to_step":
            return self._worker_move_to_step(
                target_step=int(p["target_step"]),
                ring_bell=bool(p.get("ring_bell", False)),
                home_first=bool(p.get("home_first", False)),
                zone_name=p.get("zone_name"),
            )
        if kind == "stress_test":
            return self._worker_stress_test(
                step_a=int(p["step_a"]),
                step_b=int(p["step_b"]),
                cycles=int(p["cycles"]),
            )
        raise ValueError(f"Unknown worker command kind: {kind}")

    def _step_sequence_on_worker(
        self,
        num_steps: int,
        logical_positive: bool,
        allow_cmd_interrupt: bool,
        cfg: Dict[str, Any],
    ) -> int:
        """Execute `num_steps` steps in `logical_positive` direction using configured ramp delays.

        If `allow_cmd_interrupt` is False (used during `HOMING_SWEEP`), normal mid-move command
        interrupts do NOT abort the sweep—only Emergency Stop (`_estop_event`) can abort it.
        Returns the number of steps actually executed.
        """
        if num_steps <= 0:
            return 0

        delays_s = compute_step_delays_s(
            total_steps=num_steps,
            step_delay_ms=cfg["step_delay_ms"],
            ramp_enabled=cfg["ramp_enabled"],
            start_delay_ms=cfg["start_delay_ms"],
            ramp_steps=cfg["ramp_steps"],
        )
        step_mode = cfg["step_mode"]
        invert_dir = cfg["invert_direction"]

        steps_taken = 0
        for delay_s in delays_s:
            if self._estop_event.is_set():
                raise EmergencyStopInterrupt("Emergency Stop during step sequence")
            if allow_cmd_interrupt and self._interrupt_event.is_set():
                break

            self._i2c_step_once(
                logical_positive=logical_positive,
                step_mode_name=step_mode,
                invert_direction=invert_dir,
            )
            steps_taken += 1

            if self._estop_event.is_set():
                raise EmergencyStopInterrupt("Emergency Stop after step")
            if allow_cmd_interrupt and self._interrupt_event.is_set():
                break

            if delay_s > 0:
                self._wait_interruptible(delay_s, allow_cmd_interrupt=allow_cmd_interrupt)

        return steps_taken

    def _worker_jog(self, steps: int) -> Dict[str, Any]:
        cfg = self.config_store.get()
        if steps == 0:
            if cfg["auto_release"]:
                self._i2c_release_stepper()
            return {"ok": True, "steps_taken": 0, "current_step": self.current_step}

        with self._state_lock:
            self.state = "MOVING"
            self.target_step = self.current_step + steps
            self.active_zone = None

        self._record_controller_event("jog_start", requested_steps=steps)
        taken = self._step_sequence_on_worker(
            num_steps=abs(steps),
            logical_positive=(steps > 0),
            allow_cmd_interrupt=True,
            cfg=cfg,
        )
        interrupted = self._interrupt_event.is_set()
        if not interrupted and cfg["auto_release"]:
            self._i2c_release_stepper()

        self._record_controller_event(
            "jog_end",
            requested_steps=steps,
            steps_taken=taken,
            interrupted=interrupted,
        )
        return {
            "ok": True,
            "steps_taken": taken,
            "interrupted": interrupted,
            "current_step": self.current_step,
        }

    def _worker_home(
        self,
        homing_steps: Optional[int] = None,
        move_to_dial_min: Optional[bool] = None,
    ) -> Dict[str, Any]:
        cfg = self.config_store.get()
        sweep_steps = int(homing_steps if homing_steps is not None else cfg["homing_steps"])
        do_dial_min = bool(
            move_to_dial_min if move_to_dial_min is not None else cfg["auto_move_to_dial_min"]
        )

        with self._state_lock:
            self.state = "HOMING_SWEEP"
            self.target_step = 0
            self.active_zone = None

        self._record_controller_event("home_sweep_start", sweep_steps=sweep_steps)
        # Safe Homing Rule: allow_cmd_interrupt=False during backward homing sweep
        taken = self._step_sequence_on_worker(
            num_steps=sweep_steps,
            logical_positive=False,
            allow_cmd_interrupt=False,
            cfg=cfg,
        )
        with self._state_lock:
            self.current_step = 0
            self.is_calibrated = True
        self._record_controller_event("home_sweep_complete", steps_taken=taken, current_step=0)

        # If a new command was queued while homing, let the worker loop handle it from 0
        if self._interrupt_event.is_set() or self._pending_cmd is not None:
            return {"ok": True, "homed": True, "redirected_after_home": True, "current_step": 0}

        if do_dial_min and cfg["dial_min"] > 0:
            with self._state_lock:
                self.state = "MOVING"
                self.target_step = int(cfg["dial_min"])
            self._step_sequence_on_worker(
                num_steps=int(cfg["dial_min"]),
                logical_positive=True,
                allow_cmd_interrupt=True,
                cfg=cfg,
            )

        if not self._interrupt_event.is_set() and cfg["auto_release"]:
            self._i2c_release_stepper()

        return {"ok": True, "homed": True, "current_step": self.current_step}

    def _worker_move_to_step(
        self,
        target_step: int,
        ring_bell: bool = False,
        home_first: bool = False,
        zone_name: Optional[str] = None,
    ) -> Dict[str, Any]:
        cfg = self.config_store.get()
        with self._state_lock:
            self.target_step = target_step
            self.active_zone = zone_name

        if home_first:
            # 1. Perform Safe Homing Sweep to physical 0 stop
            sweep_steps = int(cfg["homing_steps"])
            with self._state_lock:
                self.state = "HOMING_SWEEP"
            self._record_controller_event(
                "home_first_sweep_start",
                zone=zone_name,
                initial_target=target_step,
                sweep_steps=sweep_steps,
            )
            self._step_sequence_on_worker(
                num_steps=sweep_steps,
                logical_positive=False,
                allow_cmd_interrupt=False,  # Safe Homing Rule: finish reaching 0 stop first!
                cfg=cfg,
            )
            with self._state_lock:
                self.current_step = 0
                self.is_calibrated = True
            self._record_controller_event(
                "home_first_sweep_complete",
                current_step=0,
                zone=zone_name,
            )

            # Check if interrupted mid-homing-sweep by a newly selected zone/move
            with self._state_lock:
                if self._pending_cmd is not None and self._pending_cmd.kind == "move_to_step":
                    redirect_cmd = self._pending_cmd
                    self._pending_cmd = None
                    self._interrupt_event.clear()
                    target_step = int(redirect_cmd.params["target_step"])
                    ring_bell = bool(redirect_cmd.params.get("ring_bell", False))
                    zone_name = redirect_cmd.params.get("zone_name")
                    self.target_step = target_step
                    self.active_zone = zone_name
                    self._record_controller_event(
                        "safe_homing_redirect",
                        new_zone=zone_name,
                        new_target=target_step,
                    )
                    redirect_cmd.result = {
                        "ok": True,
                        "merged_into_safe_homing": True,
                        "target_step": target_step,
                    }
                    redirect_cmd.done_event.set()
                elif self._pending_cmd is not None:
                    # Another command type (e.g. jog) is pending; return and let _worker_loop run it
                    return {
                        "ok": True,
                        "interrupted_after_safe_home": True,
                        "current_step": self.current_step,
                    }

        # 2. Ring bell before stepping to target (if enabled and not muted)
        if ring_bell and not cfg.get("bell_muted", False):
            self._execute_solenoid_pulse(on_cooldown="delay", allow_interrupt=True)
            if self._estop_event.is_set():
                raise EmergencyStopInterrupt("Emergency Stop after bell pulse")
            if self._interrupt_event.is_set():
                return {
                    "ok": True,
                    "interrupted": True,
                    "interrupted_at_step": self.current_step,
                    "current_step": self.current_step,
                }

        # 3. Step from current_step to target_step
        delta = target_step - self.current_step
        with self._state_lock:
            self.state = "MOVING"
            self.target_step = target_step

        self._record_controller_event(
            "move_start",
            zone=zone_name,
            from_step=self.current_step,
            target_step=target_step,
            delta=delta,
        )

        steps_taken = self._step_sequence_on_worker(
            num_steps=abs(delta),
            logical_positive=(delta > 0),
            allow_cmd_interrupt=True,
            cfg=cfg,
        )

        interrupted = self._interrupt_event.is_set()
        if not interrupted and cfg["auto_release"]:
            self._i2c_release_stepper()

        self._record_controller_event(
            "move_end",
            zone=zone_name,
            target_step=target_step,
            steps_taken=steps_taken,
            interrupted=interrupted,
            final_step=self.current_step,
        )
        return {
            "ok": True,
            "zone": zone_name,
            "target_step": target_step,
            "steps_taken": steps_taken,
            "interrupted": interrupted,
            "current_step": self.current_step,
        }

    def _worker_stress_test(self, step_a: int, step_b: int, cycles: int) -> Dict[str, Any]:
        cfg = self.config_store.get()
        with self._state_lock:
            self.state = "STRESS_TEST"
            self.active_zone = None

        completed_cycles = 0
        self._record_controller_event(
            "stress_test_start", step_a=step_a, step_b=step_b, cycles=cycles
        )
        for _ in range(max(1, cycles)):
            for target in (step_a, step_b):
                if self._estop_event.is_set():
                    raise EmergencyStopInterrupt("E-Stop during stress test")
                if self._interrupt_event.is_set():
                    break
                with self._state_lock:
                    self.target_step = target
                delta = target - self.current_step
                self._step_sequence_on_worker(
                    num_steps=abs(delta),
                    logical_positive=(delta > 0),
                    allow_cmd_interrupt=True,
                    cfg=cfg,
                )
            if self._interrupt_event.is_set():
                break
            completed_cycles += 1

        if not self._interrupt_event.is_set() and cfg["auto_release"]:
            self._i2c_release_stepper()

        self._record_controller_event(
            "stress_test_end",
            completed_cycles=completed_cycles,
            current_step=self.current_step,
        )
        return {
            "ok": True,
            "completed_cycles": completed_cycles,
            "current_step": self.current_step,
        }

    # ------------------------------------------------------------------
    # Public Thread-Safe Controller API (called from Flask HTTP threads)
    # ------------------------------------------------------------------

    def _submit_command(
        self,
        kind: str,
        params: Dict[str, Any],
        interrupt_current: bool = True,
        wait: bool = False,
        timeout: Optional[float] = None,
    ) -> WorkerCommand:
        cmd = WorkerCommand(kind=kind, params=params)
        with self._state_lock:
            self._estop_event.clear()
            if self._pending_cmd is not None:
                self._pending_cmd.result = {
                    "ok": True,
                    "superseded": True,
                    "current_step": self.current_step,
                }
                self._pending_cmd.done_event.set()
            self._pending_cmd = cmd
            if interrupt_current:
                self._interrupt_event.set()
            self._wake_event.set()

        if wait:
            cmd.done_event.wait(timeout=timeout)
        return cmd

    def wait_for_idle(self, timeout: float = 10.0) -> bool:
        """Block until the worker thread finishes all pending commands and returns to IDLE/ESTOPPED."""
        deadline = self._clock() + timeout
        while self._clock() < deadline:
            with self._state_lock:
                if (
                    self._pending_cmd is None
                    and not self._worker_busy
                    and self.state in ("IDLE", "ESTOPPED")
                ):
                    return True
            time.sleep(0.002)
        return False

    def update_config(self, patch: Dict[str, Any]) -> Dict[str, Any]:
        """Update persistent configuration and apply coil release policy if idle."""
        cfg = self.config_store.update(patch)
        with self._state_lock:
            is_idle = self.state in ("IDLE", "ESTOPPED")
        if is_idle and cfg.get("auto_release", True):
            self._i2c_release_stepper()
        self._record_controller_event("config_updated", keys=list(patch.keys()))
        return cfg

    def set_zero(self) -> Dict[str, Any]:
        """Set current pointer position as Physical Home (0)."""
        with self._state_lock:
            self.current_step = 0
            self.target_step = 0
            self.active_zone = None
            self.is_calibrated = True
        self._record_controller_event("set_zero")
        self._notify_state_listeners()
        return {"ok": True, "current_step": 0}

    def jog(self, steps: int, wait: bool = False) -> Dict[str, Any]:
        cmd = self._submit_command("jog", {"steps": int(steps)}, interrupt_current=True, wait=wait)
        if wait:
            return cmd.result
        return {"ok": True, "queued": "jog", "steps": int(steps)}

    def home(
        self,
        homing_steps: Optional[int] = None,
        move_to_dial_min: Optional[bool] = None,
        wait: bool = False,
    ) -> Dict[str, Any]:
        cmd = self._submit_command(
            "home",
            {"homing_steps": homing_steps, "move_to_dial_min": move_to_dial_min},
            interrupt_current=True,
            wait=wait,
        )
        if wait:
            return cmd.result
        return {"ok": True, "queued": "home"}

    def move_to_step(
        self,
        target_step: int,
        ring_bell: bool = False,
        home_first: Optional[bool] = None,
        zone_name: Optional[str] = None,
        wait: bool = False,
    ) -> Dict[str, Any]:
        cfg = self.config_store.get()
        use_home_first = (
            bool(home_first) if home_first is not None else (cfg.get("move_mode") == "home_first")
        )
        cmd = self._submit_command(
            "move_to_step",
            {
                "target_step": int(target_step),
                "ring_bell": bool(ring_bell),
                "home_first": use_home_first,
                "zone_name": zone_name,
            },
            interrupt_current=True,
            wait=wait,
        )
        if wait:
            return cmd.result
        return {
            "ok": True,
            "queued": "move_to_step",
            "target_step": int(target_step),
            "zone": zone_name,
            "home_first": use_home_first,
        }

    def move_to_zone(
        self,
        zone_id_or_name: str,
        ring_bell: Optional[bool] = None,
        home_first: Optional[bool] = None,
        wait: bool = False,
    ) -> Dict[str, Any]:
        cfg = self.config_store.get()
        zones = cfg.get("zones", [])
        key = str(zone_id_or_name).strip().lower()
        matched_zone: Optional[Dict[str, Any]] = None
        for z in zones:
            if str(z.get("id", "")).lower() == key or str(z.get("name", "")).lower() == key:
                matched_zone = z
                break
        if matched_zone is None:
            raise ValueError(f"Unknown telegraph zone: {zone_id_or_name!r}")

        should_ring = (not cfg.get("bell_muted", False)) if ring_bell is None else bool(ring_bell)
        return self.move_to_step(
            target_step=int(matched_zone["step"]),
            ring_bell=should_ring,
            home_first=home_first,
            zone_name=str(matched_zone["name"]),
            wait=wait,
        )

    def ring_bell(
        self,
        pulse_ms: Optional[int] = None,
        throttle: Optional[float] = None,
        polarity: Optional[str] = None,
        idle_mode: Optional[str] = None,
        on_cooldown: str = "block",
        strict_limit: bool = False,
        wait: bool = True,
    ) -> Dict[str, Any]:
        """Trigger a single bell strike."""
        try:
            with self._state_lock:
                self._estop_event.clear()
            return self._execute_solenoid_pulse(
                pulse_ms=pulse_ms,
                throttle=throttle,
                polarity=polarity,
                idle_mode=idle_mode,
                on_cooldown=on_cooldown,
                strict_limit=strict_limit,
                allow_interrupt=False,
            )
        except EmergencyStopInterrupt:
            return {"ok": False, "status": "emergency_stopped", "step": self.current_step}
        except ValueError:
            raise
        except Exception as exc:
            logger.exception("Error in ring_bell: %s", exc)
            return {"ok": False, "status": "error", "error": str(exc)}

    def run_stress_test(
        self,
        step_a: int,
        step_b: int,
        cycles: int = 3,
        wait: bool = False,
    ) -> Dict[str, Any]:
        cmd = self._submit_command(
            "stress_test",
            {"step_a": int(step_a), "step_b": int(step_b), "cycles": int(cycles)},
            interrupt_current=True,
            wait=wait,
        )
        if wait:
            return cmd.result
        return {"ok": True, "queued": "stress_test", "step_a": step_a, "step_b": step_b, "cycles": cycles}

    def release_coils(self) -> Dict[str, Any]:
        """Immediately release stepper coils without triggering E-Stop."""
        self._i2c_release_stepper()
        self._record_controller_event("manual_release_coils")
        return {"ok": True, "coils_energized": self.coils_energized}

    def emergency_stop(self) -> Dict[str, Any]:
        """Immediately halt any active move or homing sweep, cut solenoid (0.0 then None), and release stepper1."""
        with self._state_lock:
            if self._pending_cmd is not None:
                self._pending_cmd.result = {
                    "ok": False,
                    "status": "emergency_stopped",
                    "step": self.current_step,
                }
                self._pending_cmd.done_event.set()
            self._pending_cmd = None
            self._estop_event.set()
            self._interrupt_event.set()
            self._wake_event.set()
            self.state = "ESTOPPED"
            self.active_zone = None

        self._i2c_emergency_release_all()
        self._record_controller_event("emergency_stop")
        return {
            "ok": True,
            "state": self.state,
            "current_step": self.current_step,
            "coils_energized": self.coils_energized,
            "solenoid_energized": self.solenoid_energized,
        }

    def shutdown_safe(self) -> None:
        """Fail-safe cleanup invoked by atexit, SIGINT, and SIGTERM."""
        with self._state_lock:
            self._stop_worker = True
            if self._pending_cmd is not None:
                self._pending_cmd.done_event.set()
            self._pending_cmd = None
            self._estop_event.set()
            self._interrupt_event.set()
            self._wake_event.set()
        self._i2c_emergency_release_all()
        self._record_controller_event("shutdown_safe")

    def get_state(self) -> Dict[str, Any]:
        cfg = self.config_store.get()
        with self._state_lock:
            return {
                "current_step": self.current_step,
                "target_step": self.target_step,
                "active_zone": self.active_zone,
                "is_calibrated": self.is_calibrated,
                "state": self.state,
                "coils_energized": self.coils_energized,
                "solenoid_energized": self.solenoid_energized,
                "is_mock": self.is_mock,
                "hardware_error": self.hardware_error,
                "total_steps_executed": self.total_steps_executed,
                "bell_rings_count": self.bell_rings_count,
                "cooldown_blocks_count": self.cooldown_blocks_count,
                "config": cfg,
            }


def register_safety_handlers(
    controller: PortholeController,
    install_signal_handlers: bool = True,
) -> Dict[str, Any]:
    """Register atexit, SIGINT, and SIGTERM handlers to de-energize motor4 and stepper1 on exit."""
    atexit.register(controller.shutdown_safe)

    installed_signals: List[int] = []
    if install_signal_handlers and threading.current_thread() is threading.main_thread():
        for sig in (signal.SIGINT, signal.SIGTERM):
            prev_handler = signal.getsignal(sig)

            def _handle_sig(signum: int, frame: Any, _prev: Any = prev_handler) -> None:
                controller.shutdown_safe()
                if callable(_prev) and _prev not in (signal.SIG_IGN, signal.SIG_DFL):
                    _prev(signum, frame)
                elif signum == signal.SIGINT:
                    raise KeyboardInterrupt
                else:
                    raise SystemExit(0)

            signal.signal(sig, _handle_sig)
            installed_signals.append(int(sig))

    return {"atexit_registered": True, "signals": installed_signals}
