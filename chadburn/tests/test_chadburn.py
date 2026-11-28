"""Automated pytest suite for Chadburn Calibration, Dynamic Per-Sweep Recalibration, & Commands."""

from __future__ import annotations

import os
from typing import Any, List

from app import create_app
from config_store import ChadburnConfigStore
from lever_controller import (
    ChadburnLeverController,
    MockQuadratureEncoder,
    QUAD_TRANSITION_TABLE,
)


class FakeClock:
    def __init__(self, t: float = 100.0) -> None:
        self.t = t

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> None:
        self.t += dt


def make_lever_controller(tmp_path: Any, overrides: dict[str, Any] | None = None):
    cfg_path = os.path.join(str(tmp_path), "chadburn_test_cfg.json")
    store = ChadburnConfigStore(cfg_path)
    if overrides:
        store.update(overrides)
    enc = MockQuadratureEncoder()
    clock = FakeClock()
    ctrl = ChadburnLeverController(
        config_store=store,
        encoder=enc,
        clock=clock,
        start_monitor=False,
    )
    return ctrl, enc, clock


def test_quadrature_transition_table_symmetry() -> None:
    fwd = [(0, 1), (1, 3), (3, 2), (2, 0)]
    assert sum(QUAD_TRANSITION_TABLE[(a << 2) | b] for a, b in fwd) == 4
    bwd = [(0, 2), (2, 3), (3, 1), (1, 0)]
    assert sum(QUAD_TRANSITION_TABLE[(a << 2) | b] for a, b in bwd) == -4


def test_both_ends_then_middle_calibration_and_half_sweep_rejection(tmp_path: Any) -> None:
    ctrl, enc, clock = make_lever_controller(
        tmp_path,
        {
            "min_calibration_span": 34,
            "calibration_settle_ms": 600,
            "publish_on_calibration_complete": True,
        },
    )
    settled_zones: List[str] = []
    ctrl.add_zone_settled_listener(lambda z, _st: settled_zones.append(z))

    # 1. Half-sweep only (0 -> -20 -> -10) MUST NOT calibrate because span=20 < 34
    enc.set_raw_counts(-20)
    ctrl.tick()
    assert ctrl.calibration_stage == "UNCALIBRATED_SWEEP_ENDS"
    assert not ctrl.calibrated

    clock.advance(0.1)
    enc.set_raw_counts(-10)
    ctrl.tick()
    clock.advance(1.0)
    ctrl.tick()
    assert not ctrl.calibrated
    assert settled_zones == []

    # 2. Sweep to the other end (+20): total span = 40 >= 34 -> AWAITING_MIDDLE
    enc.set_raw_counts(20)
    ctrl.tick()
    assert (ctrl.cal_max - ctrl.cal_min) == 40
    assert ctrl.calibration_stage == "AWAITING_MIDDLE"
    assert not ctrl.calibrated

    # Pausing at +20 (an end, not the middle) MUST NOT lock calibration
    clock.advance(1.5)
    ctrl.tick()
    assert not ctrl.calibrated

    # 3. Move to the middle (count 0, midpoint of [-20, +20]) and pause 600 ms
    enc.set_raw_counts(0)
    ctrl.tick()
    clock.advance(0.65)
    ctrl.tick()

    assert ctrl.calibrated is True
    assert ctrl.calibration_stage == "CALIBRATED"
    assert ctrl.command_stage == "IDLE"
    assert ctrl.current_zone == "Stand By"
    assert settled_zones == ["Stand By"]


def test_two_end_sweep_commands_and_dynamic_recalibration_on_encoder_slip(tmp_path: Any) -> None:
    """Verify two-end sweep commands (interior + far ends with zero final movement) AND
    prove that arbitrary optical encoder slip (+25 counts, then -40 counts) is automatically
    recalibrated on every two-end sweep!"""
    ctrl, enc, clock = make_lever_controller(
        tmp_path,
        {
            "min_calibration_span": 34,
            "calibration_settle_ms": 600,
            "require_two_end_sweep": True,
            "recalibrate_on_each_sweep": True,
            "command_settle_ms": 700,
            "gesture_timeout_ms": 6000,
        },
    )
    settled_zones: List[str] = []
    ctrl.add_zone_settled_listener(lambda z, _st: settled_zones.append(z))

    # Initial calibration: [-14 .. 6 .. +26] (span=40, center_ratio=0.50)
    enc.set_raw_counts(-14)
    ctrl.tick()
    clock.advance(0.1)
    enc.set_raw_counts(26)
    ctrl.tick()
    clock.advance(0.1)
    enc.set_raw_counts(6)
    ctrl.tick()
    clock.advance(0.65)
    ctrl.tick()
    assert ctrl.calibrated is True
    assert settled_zones == ["Stand By"]

    # 1. Partial bump (< 34 counts) never arms, never corrupts cal_min/cal_max, and times out cleanly
    clock.advance(0.1)
    enc.set_raw_counts(-10)  # span = 16 < 34
    ctrl.tick()
    assert ctrl.command_stage == "SWEEPING"
    assert ctrl.cal_min == -14 and ctrl.cal_max == 26
    clock.advance(6.1)
    ctrl.tick()
    assert ctrl.command_stage == "IDLE"
    assert settled_zones == ["Stand By"]

    # 2. SIMULATE +25 COUNT ENCODER SLIP! True physical stops are now [+11 .. +51],
    #    and lever resting at pre-slip -10 is now at +15 in encoder coordinates.
    #    "Bring Ice" (20% of 40) is at +11 + 8 = +19!
    enc._raw_counts = 15  # Coordinate shift of +25 counts before user grabs lever
    ctrl._last_scaled_pos = 15
    ctrl._disarm_gesture_locked(15)

    clock.advance(1.0)
    enc.set_raw_counts(11)  # User pulls to slipped low stop (+11)
    ctrl.tick()
    clock.advance(0.2)
    enc.set_raw_counts(51)  # User pushes to slipped high stop (+51 -> span 40 >= 34 -> ARMED & RECALIBRATED!)
    ctrl.tick()
    assert ctrl.command_stage == "ARMED"
    assert ctrl.cal_min == 11
    assert ctrl.cal_max == 51
    assert ctrl.cal_center == 31.0
    assert ctrl.sweep_recalibrations_count == 1

    # Pull back to +19 ("Bring Ice") within 150ms and pause 750ms
    clock.advance(0.15)
    enc.set_raw_counts(19)
    ctrl.tick()
    clock.advance(0.75)
    ctrl.tick()
    assert ctrl.command_stage == "IDLE"
    assert settled_zones == ["Stand By", "Bring Ice"]

    # 3. SIMULATE MID-SWEEP STRETCH SLIP (-48 counts mid-throw!):
    #    Starting from +19, user slams toward low stop and wheel slips mid-way so new stops are [-35 .. +5]!
    #    User hits -35, pushes up to +5, then pulls back to -35 ("Bring Rum") with NO final movement!
    clock.advance(2.0)
    enc.set_raw_counts(-35)  # Stretched initial span 19 - (-35) = 54 > max_plausible (49)
    ctrl.tick()
    clock.advance(0.2)
    enc.set_raw_counts(5)    # Clean turnaround leg [-35 -> +5] (span 40 >= 34) trims stale +19!
    ctrl.tick()
    clock.advance(0.2)
    enc.set_raw_counts(-35)  # Back to low stop ("Bring Rum") and leave it there!
    ctrl.tick()
    assert ctrl.command_stage == "ARMED"
    assert ctrl.cal_min == -35
    assert ctrl.cal_max == 5
    assert ctrl.cal_center == -15.0
    assert ctrl.current_zone == "Bring Rum"

    # Leave handle untouched at -35 for 750ms -> fires "Bring Rum"!
    clock.advance(0.75)
    ctrl.tick()
    assert ctrl.command_stage == "IDLE"
    assert settled_zones == ["Stand By", "Bring Ice", "Bring Rum"]

    # 4. Starting ALREADY at "Bring Rum" (-35), input far-end "Take Trash" (+5) with NO final movement!
    clock.advance(3.0)
    enc.set_raw_counts(5)
    ctrl.tick()
    assert ctrl.command_stage == "ARMED"
    assert ctrl.current_zone == "Take Trash"
    clock.advance(0.75)
    ctrl.tick()
    assert ctrl.command_stage == "IDLE"
    assert settled_zones == ["Stand By", "Bring Ice", "Bring Rum", "Take Trash"]

    # 5. Re-send "Take Trash" again (+5 -> -35 -> +5)
    clock.advance(3.0)
    enc.set_raw_counts(-35)
    ctrl.tick()
    clock.advance(0.2)
    enc.set_raw_counts(5)
    ctrl.tick()
    clock.advance(0.75)
    ctrl.tick()
    assert settled_zones == ["Stand By", "Bring Ice", "Bring Rum", "Take Trash", "Take Trash"]


def test_direct_tracking_fallback_and_schmitt_hysteresis(tmp_path: Any) -> None:
    ctrl, enc, clock = make_lever_controller(tmp_path, {"require_two_end_sweep": False})
    app = create_app(controller=ctrl, start_mqtt=False)
    client = app.test_client()

    enc.set_raw_counts(0)
    assert client.post("/api/calibrate/point", json={"point": "min"}).status_code == 200
    enc.set_raw_counts(50)
    assert client.post("/api/calibrate/point", json={"point": "center"}).status_code == 200
    enc.set_raw_counts(100)
    assert client.post("/api/calibrate/point", json={"point": "max"}).status_code == 200
    assert client.post("/api/calibrate/lock").status_code == 200

    enc.set_raw_counts(50)
    ctrl.tick()
    assert client.get("/position").data.decode() == "50"
    assert ctrl.current_zone == "Stand By"

    enc.set_raw_counts(56)
    ctrl.tick()
    assert ctrl.current_zone == "Stand By"

    enc.set_raw_counts(57)
    ctrl.tick()
    assert ctrl.current_zone == "Take Guests"
