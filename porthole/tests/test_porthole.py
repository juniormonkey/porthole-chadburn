"""Automated pytest suite for Porthole Stepper & Bell Debugger (Criteria 1, 2, 3, and 4)."""

from __future__ import annotations

import atexit
import os
import signal
import tempfile
import threading
import time
from typing import Any, Dict, List
from unittest.mock import patch

import pytest

from app import create_app
from config_store import ConfigStore, MAX_SOLENOID_PULSE_MS
from hardware import (
    BACKWARD,
    DOUBLE,
    FORWARD,
    INTERLEAVE,
    MICROSTEP,
    MockMotorKit,
    PortholeController,
    SINGLE,
    X27_COMMUTATION_TABLE,
    X27_NATIVE,
    compute_step_delays_ms,
    register_safety_handlers,
)


def make_test_controller(
    tmp_path: Any,
    config_overrides: Dict[str, Any] | None = None,
    i2c_delay_s: float = 0.0,
) -> tuple[PortholeController, MockMotorKit, ConfigStore]:
    cfg_file = os.path.join(str(tmp_path), "test_config.json")
    store = ConfigStore(cfg_file)
    fast_defaults: Dict[str, Any] = {
        "step_delay_ms": 0.5,
        "start_delay_ms": 1.5,
        "ramp_steps": 10,
        "ramp_enabled": True,
        "auto_release": True,
        "bell_pulse_ms": 15,
        "bell_cooldown_ms": 100,
        "bell_throttle": 1.0,
        "bell_polarity": "+",
        "bell_idle_mode": "hiz",
        "bell_muted": False,
        "invert_direction": False,
        "move_mode": "direct",
        "homing_steps": 200,
        "dial_min": 30,
        "dial_max": 570,
        "zones": [
            {"id": "zone_a", "name": "Zone A", "step": 300},
            {"id": "zone_b", "name": "Zone B", "step": 120},
            {"id": "zone_50", "name": "Zone 50", "step": 50},
        ],
    }
    if config_overrides:
        fast_defaults.update(config_overrides)
    store.update(fast_defaults)
    kit = MockMotorKit(i2c_delay_s=i2c_delay_s)
    ctrl = PortholeController(config_store=store, kit=kit)
    return ctrl, kit, store


# ==============================================================================
# CRITERION 1: I2C Concurrency & Single-Owner Architecture Proof
# ==============================================================================


class TestCriterion1I2CConcurrency:
    def test_multithreaded_overlapping_stress_test(self, tmp_path: Any) -> None:
        """Issue rapid overlapping commands across threads (Zone A -> Zone B -> Ring Bell -> E-Stop)
        with synthetic I2C transfer delay and prove zero collisions, zero unhandled exceptions,
        and exact step accounting."""
        ctrl, kit, _ = make_test_controller(
            tmp_path,
            config_overrides={
                "step_delay_ms": 0.5,
                "start_delay_ms": 1.0,
                "ramp_steps": 5,
                "bell_pulse_ms": 10,
                "bell_cooldown_ms": 100,
            },
            i2c_delay_s=0.0002,
        )
        app = create_app(controller=ctrl)
        exceptions: List[BaseException] = []
        barrier = threading.Barrier(8)

        def worker_sequence(tid: int) -> None:
            try:
                client = app.test_client()
                barrier.wait(timeout=5.0)
                for iteration in range(3):
                    # 1. Command Move to Zone A (300)
                    r1 = client.post("/api/zone/select", json={"zone": "Zone A"})
                    assert r1.status_code == 200
                    time.sleep(0.025)

                    # 2. Mid-move redirect to Zone B (120)
                    r2 = client.post("/api/zone/select", json={"zone": "Zone B"})
                    assert r2.status_code == 200
                    time.sleep(0.025)

                    # 3. Concurrent Bell Ring request
                    r3 = client.post("/api/bell/ring", json={"pulse_ms": 10})
                    assert r3.status_code in (200, 429)
                    time.sleep(0.01)

                    # 4. Periodic Emergency Stop on thread 0, followed by recovery move
                    if tid == 0 and iteration == 1:
                        r4 = client.post("/api/estop")
                        assert r4.status_code == 200
                        time.sleep(0.01)
                        r5 = client.post("/api/zone/select", json={"zone": "Zone A"})
                        assert r5.status_code == 200
            except BaseException as exc:  # pragma: no cover
                exceptions.append(exc)

        threads = [
            threading.Thread(target=worker_sequence, args=(i,), name=f"StressHttp-{i}")
            for i in range(8)
        ]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=15.0)

        ctrl.wait_for_idle(timeout=5.0)
        ctrl.shutdown_safe()

        # Verify zero unhandled exceptions and zero I2C concurrency collisions
        assert exceptions == [], f"Unhandled thread exceptions: {exceptions}"
        assert kit.i2c_collisions == 0
        assert kit.max_concurrent_i2c_calls == 1

        # Verify all stepper1/motor4 I2C calls during command execution came from I2CHardwareWorker
        step_events = [e for e in kit.call_log if e["op"] == "stepper1.onestep"]
        assert len(step_events) > 0
        assert all(e["thread"] == "I2CHardwareWorker" for e in step_events)

        # Verify step accounting integrity: net physical steps == ctrl.current_step
        fwd_count = sum(1 for e in step_events if e["direction"] == FORWARD)
        bwd_count = sum(1 for e in step_events if e["direction"] == BACKWARD)
        assert ctrl.current_step == (fwd_count - bwd_count)

        print(
            f"\n[CRITERION 1 STRESS LOG] threads=8, total_i2c_ops={len(kit.call_log)}, "
            f"step_events={len(step_events)} (FWD={fwd_count}, BWD={bwd_count}), "
            f"final_current_step={ctrl.current_step}, net_physical_steps={fwd_count - bwd_count}, "
            f"max_concurrent_i2c_calls={kit.max_concurrent_i2c_calls}, "
            f"i2c_collisions={kit.i2c_collisions}, unhandled_exceptions={len(exceptions)}"
        )


# ==============================================================================
# CRITERION 2: Coordinate, Direction, 5 Stepping Modes & Ramp Math
# ==============================================================================


class TestCriterion2CoordinateDirectionModesRamp:
    def test_direction_inversion_false_vs_true(self, tmp_path: Any) -> None:
        """Prove that with invert_direction = False vs True, jog +, jog -, move_to_zone, and home
        emit the exact expected FORWARD and BACKWARD calls, and home always drives toward physical 0."""
        ctrl, kit, _ = make_test_controller(
            tmp_path,
            config_overrides={
                "step_delay_ms": 0.0,
                "start_delay_ms": 0.0,
                "ramp_enabled": False,
                "bell_muted": True,
                "invert_direction": False,
                "homing_steps": 40,
            },
        )
        try:
            # --- Case 1: invert_direction = False ---
            kit.call_log.clear()
            ctrl.jog(15, wait=True)
            steps = [e["direction"] for e in kit.call_log if e["op"] == "stepper1.onestep"]
            assert steps == [FORWARD] * 15
            assert ctrl.current_step == 15

            kit.call_log.clear()
            ctrl.jog(-5, wait=True)
            steps = [e["direction"] for e in kit.call_log if e["op"] == "stepper1.onestep"]
            assert steps == [BACKWARD] * 5
            assert ctrl.current_step == 10

            kit.call_log.clear()
            ctrl.move_to_zone("Zone 50", wait=True)  # 10 -> 50 (+40 steps)
            steps = [e["direction"] for e in kit.call_log if e["op"] == "stepper1.onestep"]
            assert steps == [FORWARD] * 40
            assert ctrl.current_step == 50

            kit.call_log.clear()
            ctrl.home(homing_steps=60, move_to_dial_min=False, wait=True)
            steps = [e["direction"] for e in kit.call_log if e["op"] == "stepper1.onestep"]
            assert steps == [BACKWARD] * 60
            assert ctrl.current_step == 0

            # --- Case 2: invert_direction = True ---
            ctrl.update_config({"invert_direction": True})

            kit.call_log.clear()
            ctrl.jog(15, wait=True)
            steps = [e["direction"] for e in kit.call_log if e["op"] == "stepper1.onestep"]
            assert steps == [BACKWARD] * 15
            assert ctrl.current_step == 15

            kit.call_log.clear()
            ctrl.jog(-5, wait=True)
            steps = [e["direction"] for e in kit.call_log if e["op"] == "stepper1.onestep"]
            assert steps == [FORWARD] * 5
            assert ctrl.current_step == 10

            kit.call_log.clear()
            ctrl.move_to_zone("Zone 50", wait=True)  # 10 -> 50 (+40 logical steps)
            steps = [e["direction"] for e in kit.call_log if e["op"] == "stepper1.onestep"]
            assert steps == [BACKWARD] * 40
            assert ctrl.current_step == 50

            kit.call_log.clear()
            ctrl.home(homing_steps=60, move_to_dial_min=False, wait=True)
            steps = [e["direction"] for e in kit.call_log if e["op"] == "stepper1.onestep"]
            # With invert_direction=True, driving toward physical 0 emits physical FORWARD
            assert steps == [FORWARD] * 60
            assert ctrl.current_step == 0
        finally:
            ctrl.shutdown_safe()

    def test_step_accounting_integrity_completion_and_mid_move_interruption(
        self, tmp_path: Any
    ) -> None:
        """Prove current_step always equals the exact net number of steps physically executed
        before completion or mid-move interruption."""
        ctrl, kit, _ = make_test_controller(
            tmp_path,
            config_overrides={
                "step_delay_ms": 0.2,
                "start_delay_ms": 0.4,
                "ramp_steps": 5,
                "bell_muted": True,
                "invert_direction": False,
            },
        )
        try:
            kit.call_log.clear()
            ctrl.move_to_step(80, wait=True)
            ctrl.jog(-25, wait=True)
            step_ops = [e for e in kit.call_log if e["op"] == "stepper1.onestep"]
            net_phys = sum(1 if e["direction"] == FORWARD else -1 for e in step_ops)
            assert ctrl.current_step == 55
            assert ctrl.current_step == net_phys

            # Now interrupt a move from 55 -> 250 at exact step 123 using on_step_callback
            def stop_at_123(curr_step: int, state: str) -> None:
                if curr_step == 123:
                    ctrl.emergency_stop()

            ctrl.on_step_callback = stop_at_123
            ctrl.move_to_step(250, wait=True)
            ctrl.on_step_callback = None

            step_ops = [e for e in kit.call_log if e["op"] == "stepper1.onestep"]
            net_phys = sum(1 if e["direction"] == FORWARD else -1 for e in step_ops)
            assert ctrl.current_step == 123
            assert ctrl.current_step == net_phys
        finally:
            ctrl.shutdown_safe()

    def test_all_five_stepping_modes_and_auto_release(self, tmp_path: Any) -> None:
        """Prove SINGLE, DOUBLE, INTERLEAVE, MICROSTEP, and X27_NATIVE execute cleanly and
        switch modes without leaving coils energized when auto_release is enabled."""
        ctrl, kit, _ = make_test_controller(
            tmp_path,
            config_overrides={
                "step_delay_ms": 0.0,
                "ramp_enabled": False,
                "auto_release": True,
                "bell_muted": True,
            },
        )
        try:
            mode_expectations = [
                ("SINGLE", SINGLE),
                ("DOUBLE", DOUBLE),
                ("INTERLEAVE", INTERLEAVE),
                ("MICROSTEP", MICROSTEP),
                ("X27_NATIVE", X27_NATIVE),
                ("SINGLE", SINGLE),  # Switch back from X27_NATIVE to SINGLE
            ]

            expected_step = 0
            for mode_name, style_const in mode_expectations:
                kit.call_log.clear()
                ctrl.update_config({"step_mode": mode_name, "auto_release": True})
                assert not kit.any_stepper_coils_energized
                assert not ctrl.coils_energized

                ctrl.jog(12, wait=True)
                expected_step += 12
                assert ctrl.current_step == expected_step

                if mode_name == "X27_NATIVE":
                    x27_steps = [e for e in kit.call_log if e["op"] == "x27.step"]
                    assert len(x27_steps) == 12
                    # Verify 6-state commutation table sequence
                    for idx, ev in enumerate(x27_steps):
                        expected_phase = (idx + 1) % 6
                        exp_m1, exp_m2 = X27_COMMUTATION_TABLE[expected_phase]
                        assert ev["phase"] == expected_phase
                        assert ev["m1"] == exp_m1
                        assert ev["m2"] == exp_m2
                else:
                    s1_steps = [e for e in kit.call_log if e["op"] == "stepper1.onestep"]
                    assert len(s1_steps) == 12
                    assert all(e["style"] == style_const for e in s1_steps)

                # Because auto_release=True, coils must be de-energized after move completes
                assert not kit.any_stepper_coils_energized
                assert not ctrl.coils_energized

            # Verify that when auto_release=False, coils remain energized until released
            ctrl.update_config({"step_mode": "DOUBLE", "auto_release": False})
            ctrl.jog(4, wait=True)
            assert kit.any_stepper_coils_energized
            assert ctrl.coils_energized
            ctrl.release_coils()
            assert not kit.any_stepper_coils_energized
            assert not ctrl.coils_energized
        finally:
            ctrl.shutdown_safe()

    @pytest.mark.parametrize("total_steps", [0, 1, 2, 3, 5, 10, 19, 20, 21, 50, 100])
    def test_acceleration_ramp_trapezoidal_and_short_triangle_edge_cases(
        self, total_steps: int
    ) -> None:
        """Prove smooth ramp interpolation and symmetric triangle profile when total_steps < 2 * ramp_steps
        with zero division-by-zero or negative delays."""
        start_ms = 14.0
        target_ms = 4.0
        ramp_steps = 10

        delays = compute_step_delays_ms(
            total_steps=total_steps,
            step_delay_ms=target_ms,
            ramp_enabled=True,
            start_delay_ms=start_ms,
            ramp_steps=ramp_steps,
        )
        assert len(delays) == total_steps
        if total_steps == 0:
            return

        # 1. Never negative, always bounded between [target_ms, start_ms]
        assert all(target_ms <= d <= start_ms for d in delays)
        assert delays[0] == pytest.approx(start_ms)
        assert delays[-1] == pytest.approx(start_ms)

        # 2. Exact symmetry for both triangle (total_steps < 2*ramp_steps) and trapezoidal profiles
        for i in range(total_steps):
            assert delays[i] == pytest.approx(delays[total_steps - 1 - i])

        # 3. Monotonically non-increasing up to midpoint, non-decreasing after midpoint
        mid = (total_steps - 1) // 2
        for i in range(mid):
            assert delays[i] > delays[i + 1] or delays[i] == pytest.approx( target_ms )

        # 4. If total_steps > 2 * ramp_steps, cruise section reaches exact target_ms
        if total_steps > 2 * ramp_steps:
            assert delays[ramp_steps] == pytest.approx(target_ms)

        # 5. Edge case: ramp_steps = 0 or ramp_enabled = False
        flat = compute_step_delays_ms(
            total_steps=total_steps,
            step_delay_ms=target_ms,
            ramp_enabled=True,
            start_delay_ms=start_ms,
            ramp_steps=0,
        )
        assert flat == [target_ms] * total_steps


# ==============================================================================
# CRITERION 3: Mid-Move Interruption & "Safe Homing" State-Machine Proof
# ==============================================================================


class TestCriterion3MidMoveInterruptAndSafeHoming:
    def test_direct_move_interrupt_300_to_100_to_50(self, tmp_path: Any) -> None:
        """Starting at step 0, command a move to step 300. Interrupt at step 100 with a command
        to move to step 50. Prove that movement halts at step S=100, the bell fires again,
        and the motor steps backward S - 50 = 50 steps to land at 50."""
        ctrl, kit, _ = make_test_controller(
            tmp_path,
            config_overrides={
                "move_mode": "direct",
                "bell_muted": False,
                "bell_pulse_ms": 10,
                "bell_cooldown_ms": 100,
                "step_delay_ms": 0.5,
                "start_delay_ms": 1.0,
                "ramp_steps": 5,
            },
        )
        try:
            interrupted_at: List[int] = []

            def trigger_interrupt_at_100(curr_step: int, state: str) -> None:
                if curr_step == 100 and not interrupted_at:
                    interrupted_at.append(curr_step)
                    # Interrupt mid-move with command to Zone 50 (step 50)
                    ctrl.move_to_zone("Zone 50", wait=False)

            ctrl.on_step_callback = trigger_interrupt_at_100

            # Start at 0, command move to Zone A (300)
            assert ctrl.current_step == 0
            ctrl.move_to_zone("Zone A", wait=False)

            assert ctrl.wait_for_idle(timeout=5.0)
            ctrl.on_step_callback = None

            # Verify interrupt occurred at S=100 and final position is 50
            assert interrupted_at == [100]
            assert ctrl.current_step == 50
            assert ctrl.bell_rings_count == 2

            # Inspect exact chronological hardware call log on MockMotorKit:
            # 1. Bell strike #1 (motor4.throttle = 1.0 -> None)
            # 2. 100 FORWARD steps (0 -> 100)
            # 3. Bell strike #2 (motor4.throttle = 1.0 -> None)
            # 4. 50 BACKWARD steps (100 -> 50)
            ops = [
                (e["op"], e.get("direction"), e.get("value"))
                for e in kit.call_log
                if e["op"] in ("motor4.throttle", "stepper1.onestep")
            ]
            # Find indices of positive bell pulses
            bell_on_indices = [
                i for i, (op, _, val) in enumerate(ops) if op == "motor4.throttle" and val == 1.0
            ]
            assert len(bell_on_indices) == 2

            first_leg_steps = [
                d
                for (op, d, _) in ops[bell_on_indices[0] : bell_on_indices[1]]
                if op == "stepper1.onestep"
            ]
            second_leg_steps = [
                d for (op, d, _) in ops[bell_on_indices[1] :] if op == "stepper1.onestep"
            ]

            assert first_leg_steps == [FORWARD] * 100
            assert second_leg_steps == [BACKWARD] * 50

            print(
                f"\n[CRITERION 3A DIRECT INTERRUPT LOG] start=0 -> target=300 | "
                f"bell_1=fired | leg_1_steps={len(first_leg_steps)} FORWARD -> halted_at_step={interrupted_at[0]} | "
                f"redirect_target=50 | bell_2=fired | leg_2_steps={len(second_leg_steps)} BACKWARD (S-50=50) -> "
                f"final_step={ctrl.current_step} | total_bell_rings={ctrl.bell_rings_count}"
            )
            for ev in ctrl.event_history:
                print(f"  [EVENT] {ev['event']}: step={ev['step']} state={ev['state']} details={ {k: v for k, v in ev.items() if k not in ('timestamp', 'event', 'step', 'state')} }")
        finally:
            ctrl.shutdown_safe()

    def test_home_first_safe_interrupt_200_sweep_to_0_then_120(self, tmp_path: Any) -> None:
        """Starting at step 200 with Home-First enabled, command a move to Zone A (300).
        While the motor is sweeping backward toward 0, interrupt with Zone B (120).
        Prove that the controller finishes the full backward homing sweep to 0,
        sets current_step = 0, rings the bell, and steps forward 120 steps to Zone B."""
        ctrl, kit, _ = make_test_controller(
            tmp_path,
            config_overrides={
                "move_mode": "home_first",
                "homing_steps": 200,
                "bell_muted": False,
                "bell_pulse_ms": 10,
                "bell_cooldown_ms": 100,
                "step_delay_ms": 0.4,
                "start_delay_ms": 0.8,
                "ramp_steps": 5,
            },
        )
        try:
            # Position pointer at step 200 initially
            ctrl.current_step = 200
            kit.call_log.clear()
            ctrl.event_history.clear()

            interrupt_triggered = False

            def interrupt_mid_homing(curr_step: int, state: str) -> None:
                nonlocal interrupt_triggered
                if state == "HOMING_SWEEP" and curr_step == 100 and not interrupt_triggered:
                    interrupt_triggered = True
                    # Interrupt mid-homing-sweep with Zone B (120)
                    ctrl.move_to_zone("Zone B", wait=False)

            ctrl.on_step_callback = interrupt_mid_homing

            # Command Move to Zone A (300) with Home-First active
            ctrl.move_to_zone("Zone A", wait=False)

            assert ctrl.wait_for_idle(timeout=5.0)
            ctrl.on_step_callback = None

            assert interrupt_triggered is True
            assert ctrl.current_step == 120
            assert ctrl.active_zone == "Zone B"
            assert ctrl.bell_rings_count == 1

            # Verify event sequence in controller.event_history:
            event_names = [e["event"] for e in ctrl.event_history]
            assert "home_first_sweep_start" in event_names
            assert "home_first_sweep_complete" in event_names
            assert "safe_homing_redirect" in event_names
            assert "bell_pulse_start" in event_names
            assert "move_start" in event_names
            assert "move_end" in event_names

            idx_sweep_done = event_names.index("home_first_sweep_complete")
            idx_redirect = event_names.index("safe_homing_redirect")
            idx_bell = event_names.index("bell_pulse_start")
            idx_move_start = event_names.index("move_start")
            assert idx_sweep_done < idx_redirect < idx_bell < idx_move_start
            assert ctrl.event_history[idx_sweep_done]["step"] == 0

            # Verify physical steps in MockMotorKit:
            # 200 BACKWARD steps (homing sweep to 0) -> Bell pulse -> 120 FORWARD steps (to Zone B)
            ops = [
                (e["op"], e.get("direction"), e.get("value"))
                for e in kit.call_log
                if e["op"] in ("motor4.throttle", "stepper1.onestep")
            ]
            bell_idx = next(
                i for i, (op, _, val) in enumerate(ops) if op == "motor4.throttle" and val == 1.0
            )
            steps_before_bell = [
                d for (op, d, _) in ops[:bell_idx] if op == "stepper1.onestep"
            ]
            steps_after_bell = [
                d for (op, d, _) in ops[bell_idx:] if op == "stepper1.onestep"
            ]
            assert steps_before_bell == [BACKWARD] * 200
            assert steps_after_bell == [FORWARD] * 120

            print(
                f"\n[CRITERION 3B SAFE HOMING INTERRUPT LOG] start=200 (home_first=True) -> initial_zone='Zone A'(300) | "
                f"interrupted_at_step=100 during HOMING_SWEEP with 'Zone B'(120) | "
                f"homing_sweep_steps_completed={len(steps_before_bell)} BACKWARD -> calibrated_step=0 | "
                f"bell_rings={ctrl.bell_rings_count} | post_home_forward_steps={len(steps_after_bell)} FORWARD -> "
                f"final_step={ctrl.current_step} (active_zone={ctrl.active_zone!r})"
            )
            for ev in ctrl.event_history:
                print(f"  [EVENT] {ev['event']}: step={ev['step']} state={ev['state']} details={ {k: v for k, v in ev.items() if k not in ('timestamp', 'event', 'step', 'state')} }")
        finally:
            ctrl.shutdown_safe()


# ==============================================================================
# CRITERION 4: Solenoid Thermal/Electrical Protection & Fail-Safe Proof
# ==============================================================================


class TestCriterion4SolenoidProtectionAndFailSafes:
    def test_solenoid_pulse_ceiling_clamping_and_rejection_and_cooldown(
        self, tmp_path: Any
    ) -> None:
        """Prove any pulse_ms > 500 is clamped or rejected, and back-to-back triggers
        within the cooldown window are blocked or delayed."""
        ctrl, kit, store = make_test_controller(
            tmp_path,
            config_overrides={
                "bell_pulse_ms": 20,
                "bell_cooldown_ms": 180,
            },
        )
        try:
            # 1. Config clamping: setting bell_pulse_ms=1200 in config clamps to 500 ms
            cfg = store.update({"bell_pulse_ms": 1200})
            assert cfg["bell_pulse_ms"] == MAX_SOLENOID_PULSE_MS == 500
            store.update({"bell_pulse_ms": 20})

            # 2. Strict rejection when strict_limit=True
            with pytest.raises(ValueError, match="exceeds hard safety ceiling"):
                ctrl.ring_bell(pulse_ms=650, strict_limit=True)

            # 3. Hardware clamping: calling ring_bell(pulse_ms=900) clamps to 500 ms
            res_clamped = ctrl.ring_bell(pulse_ms=900, strict_limit=False)
            assert res_clamped["ok"] is True
            assert res_clamped["requested_pulse_ms"] == 900
            assert res_clamped["effective_pulse_ms"] == 500
            assert res_clamped["clamped"] is True

            # 4. Immediate back-to-back trigger within 180 ms cooldown window is BLOCKED
            res_blocked = ctrl.ring_bell(pulse_ms=15, on_cooldown="block")
            assert res_blocked["ok"] is False
            assert res_blocked["status"] == "cooldown_blocked"
            assert res_blocked["remaining_cooldown_ms"] > 0
            assert ctrl.cooldown_blocks_count == 1

            # 5. Back-to-back trigger with on_cooldown="delay" waits out remaining cooldown then fires
            t0 = time.monotonic()
            res_delayed = ctrl.ring_bell(pulse_ms=15, on_cooldown="delay")
            elapsed_ms = (time.monotonic() - t0) * 1000.0
            assert res_delayed["ok"] is True
            assert res_delayed["status"] == "rang"
            assert elapsed_ms >= 50.0
            print(
                f"\n[CRITERION 4 SOLENOID PROTECTION LOG] config_clamp(1200)->{cfg['bell_pulse_ms']}ms | "
                f"strict_limit(650)->ValueError | runtime_clamp(900)->{res_clamped['effective_pulse_ms']}ms | "
                f"cooldown_block->{res_blocked['status']} (remaining={res_blocked['remaining_cooldown_ms']}ms) | "
                f"cooldown_delay->{res_delayed['status']} (waited={elapsed_ms:.1f}ms)"
            )
        finally:
            ctrl.shutdown_safe()

    @pytest.mark.parametrize(
        "idle_mode,expected_idle_throttle",
        [("hiz", None), ("brake", 0.0)],
    )
    def test_solenoid_try_finally_idle_restoration_on_exception_and_estop(
        self,
        tmp_path: Any,
        idle_mode: str,
        expected_idle_throttle: float | None,
    ) -> None:
        """Prove motor4.throttle is wrapped in a try...finally block guaranteeing restoration
        to the configured idle state (None for Hi-Z or 0.0 for brake) even on mid-pulse exception
        or Emergency Stop."""
        ctrl, kit, _ = make_test_controller(
            tmp_path,
            config_overrides={
                "bell_pulse_ms": 200,
                "bell_cooldown_ms": 100,
                "bell_throttle": 0.85,
                "bell_polarity": "-",
                "bell_idle_mode": idle_mode,
            },
        )
        try:
            # Part A: Simulated exception mid-pulse while motor4.throttle == -0.85
            def raise_mid_pulse(elapsed: float) -> None:
                # Verify solenoid is energized at -0.85 right before raising
                assert kit.motor4.throttle == pytest.approx(-0.85)
                raise RuntimeError("Simulated mid-pulse fault")

            ctrl._pulse_abort_hook = raise_mid_pulse
            res = ctrl.ring_bell(pulse_ms=200)
            ctrl._pulse_abort_hook = None

            assert res["ok"] is False
            assert "Simulated mid-pulse fault" in res.get("error", "")
            # Guaranteed restoration to configured idle state!
            assert kit.motor4.throttle == expected_idle_throttle
            assert not ctrl.solenoid_energized

            # Wait out cooldown
            ctrl._last_bell_end_monotonic = -1e9

            # Part B: Emergency Stop triggered mid-pulse
            def estop_mid_pulse(elapsed: float) -> None:
                if elapsed >= 0.01:
                    ctrl.emergency_stop()

            ctrl._pulse_abort_hook = estop_mid_pulse
            kit.call_log.clear()
            res_estop = ctrl.ring_bell(pulse_ms=250)
            ctrl._pulse_abort_hook = None

            assert res_estop["ok"] is False
            assert kit.motor4.throttle is None
            assert not ctrl.solenoid_energized
            assert not ctrl.coils_energized

            # Verify E-Stop cut solenoid throttle = 0.0 then None and released stepper1
            m4_vals = [e["value"] for e in kit.call_log if e["op"] == "motor4.throttle"]
            assert m4_vals[0] == pytest.approx(-0.85)
            assert 0.0 in m4_vals[1:]
            assert m4_vals[-1] is None
            assert any(e["op"] == "stepper1.release" for e in kit.call_log)
        finally:
            ctrl.shutdown_safe()

    def test_atexit_sigint_sigterm_handlers_release_stepper1_and_motor4(
        self, tmp_path: Any
    ) -> None:
        """Prove atexit, SIGINT, and SIGTERM handlers release both stepper1 and motor4."""
        ctrl, kit, _ = make_test_controller(
            tmp_path,
            config_overrides={"auto_release": False},
        )
        registered_atexit: List[Any] = []
        registered_signals: Dict[int, Any] = {}

        def fake_atexit_register(fn: Any, *args: Any, **kwargs: Any) -> Any:
            registered_atexit.append(fn)
            return fn

        def fake_signal(sig: int, handler: Any) -> Any:
            registered_signals[int(sig)] = handler
            return signal.SIG_DFL

        with (
            patch.object(atexit, "register", side_effect=fake_atexit_register),
            patch.object(signal, "signal", side_effect=fake_signal),
        ):
            register_safety_handlers(ctrl, install_signal_handlers=True)

        assert ctrl.shutdown_safe in registered_atexit
        assert int(signal.SIGINT) in registered_signals
        assert int(signal.SIGTERM) in registered_signals

        # Energize both stepper1 and motor4, then invoke atexit handler
        ctrl.jog(5, wait=True)
        kit.motor4.throttle = 1.0
        assert kit.any_stepper_coils_energized
        assert kit.motor4.throttle == 1.0

        registered_atexit[0]()
        assert not kit.any_stepper_coils_energized
        assert kit.motor4.throttle is None

        # Energize again and invoke SIGTERM handler
        kit.stepper1.onestep(direction=FORWARD, style=SINGLE)
        kit.motor4.throttle = 0.9
        assert kit.any_stepper_coils_energized
        with pytest.raises(SystemExit):
            registered_signals[int(signal.SIGTERM)](signal.SIGTERM, None)
        assert not kit.any_stepper_coils_energized
        assert kit.motor4.throttle is None

        # Energize again and invoke SIGINT handler
        kit.stepper1.onestep(direction=FORWARD, style=SINGLE)
        kit.motor4.throttle = 0.9
        with pytest.raises(KeyboardInterrupt):
            registered_signals[int(signal.SIGINT)](signal.SIGINT, None)
        assert not kit.any_stepper_coils_energized
        assert not kit.motor4.throttle


# ==============================================================================
# MQTT BRIDGE TESTS: Topic Dispatch, Plain & JSON Payloads, Startup Auto-Homing
# ==============================================================================


class TestMqttBridge:
    def test_mqtt_plain_and_json_zone_commands_with_auto_homing_on_first_move(
        self, tmp_path: Any
    ) -> None:
        from mqtt_service import PortholeMqttBridge

        ctrl, kit, _ = make_test_controller(
            tmp_path,
            config_overrides={
                "step_delay_ms": 0.0,
                "ramp_enabled": False,
                "bell_pulse_ms": 8,
                "bell_cooldown_ms": 100,
                "homing_steps": 100,
                "auto_home_on_startup": True,
                "mqtt_topic_prefix": "chadburn/porthole",
                "zones": [
                    {"id": "full_astern", "name": "Bring Rum", "step": 40},
                    {"id": "stand_by", "name": "Stand By", "step": 290},
                ],
            },
        )
        bridge = PortholeMqttBridge(ctrl)
        try:
            # 1. Uncalibrated first move via plain string on chadburn/porthole/set -> "Bring Rum"
            # Should automatically run a home-first sweep (100 steps BACKWARD to 0), ring bell, and step 40 to Bring Rum
            assert not ctrl.is_calibrated
            bridge.handle_mqtt_command("chadburn/porthole/set", "Bring Rum")
            assert ctrl.wait_for_idle(timeout=5.0)
            assert ctrl.is_calibrated is True
            assert ctrl.current_step == 40
            assert ctrl.active_zone == "Bring Rum"
            assert ctrl.bell_rings_count == 1

            # 2. Second move via JSON payload on chadburn/porthole/set -> {"zone": "Stand By", "ring_bell": false}
            # Already calibrated, so moves directly from 40 -> 290 without re-homing
            kit.call_log.clear()
            bridge.handle_mqtt_command(
                "chadburn/porthole/set",
                '{"zone": "Stand By", "ring_bell": false}',
            )
            assert ctrl.wait_for_idle(timeout=5.0)
            assert ctrl.current_step == 290
            assert ctrl.active_zone == "Stand By"
            step_ops = [e for e in kit.call_log if e["op"] == "stepper1.onestep"]
            assert len(step_ops) == 250  # Direct move 290 - 40 = 250 steps

            # 3. Subtopic chadburn/porthole/bell and chadburn/porthole/estop
            ctrl._last_bell_end_monotonic = -1e9
            bridge.handle_mqtt_command("chadburn/porthole/bell", "8")
            assert ctrl.bell_rings_count == 2

            bridge.handle_mqtt_command("chadburn/porthole/estop", "")
            assert ctrl.state == "ESTOPPED"
            assert not ctrl.coils_energized
        finally:
            ctrl.shutdown_safe()

