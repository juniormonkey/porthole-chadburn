"""Live Hardware Benchmark & End-to-End Persistence Verification on Raspberry Pi Zero 2W."""

from __future__ import annotations

import json
import os
import platform
import signal
import subprocess
import sys
import tempfile
import time
import urllib.request

from config_store import ConfigStore
from hardware import PortholeController


def run_live_hardware_benchmark() -> None:
    print("=" * 78)
    print("PORTHOLE LIVE HARDWARE BENCHMARK & E2E VERIFICATION (pi@porthole.local)")
    print(f"Host: {platform.node()} | Kernel: {platform.release()} | Python: {sys.version.split()[0]}")
    print("=" * 78)

    with tempfile.TemporaryDirectory() as tmpdir:
        cfg_path = os.path.join(tmpdir, "bench_config.json")
        store = ConfigStore(cfg_path)
        store.update(
            {
                "step_delay_ms": 0.0,
                "ramp_enabled": False,
                "auto_release": True,
                "bell_pulse_ms": 25,
                "bell_cooldown_ms": 150,
                "bell_idle_mode": "hiz",
            }
        )

        # 1. Initialize PortholeController against live I2C address 0x60
        ctrl = PortholeController(config_store=store, force_mock=False, address=0x60)
        print(f"\n[1] MotorKit Initialization at I2C 0x60:")
        print(f"    Controller is_mock      : {ctrl.is_mock}")
        print(f"    PCA9685 PWM Frequency   : {getattr(ctrl._kit._pca, 'frequency', 'N/A')} Hz")
        print(f"    Initial coils_energized : {ctrl.coils_energized}")
        print(f"    Initial solenoid_active : {ctrl.solenoid_energized}")
        assert not ctrl.is_mock, f"Expected live hardware at 0x60, got mock ({ctrl.hardware_error})"

        # 2. Empirical benchmark of actual I2C step execution overhead across all 5 modes
        print("\n[2] Empirical I2C Step Execution Overhead Benchmark (50 steps: +25 FWD / -25 BWD):")
        print(f"    {'Mode':<14} | {'Steps':>5} | {'Total (ms)':>10} | {'Overhead (ms/step)':>18} | {'Max Rate (steps/s)':>18} | {'Coils Released'}")
        print("    " + "-" * 88)

        modes = ("SINGLE", "DOUBLE", "INTERLEAVE", "MICROSTEP", "X27_NATIVE")
        steps_per_leg = 25
        total_steps = steps_per_leg * 2

        for mode in modes:
            ctrl.update_config({"step_mode": mode, "step_delay_ms": 0.0, "ramp_enabled": False})
            t0 = time.perf_counter()
            for _ in range(steps_per_leg):
                ctrl._i2c_step_once(logical_positive=True, step_mode_name=mode, invert_direction=False)
            for _ in range(steps_per_leg):
                ctrl._i2c_step_once(logical_positive=False, step_mode_name=mode, invert_direction=False)
            t1 = time.perf_counter()
            ctrl._i2c_release_stepper()

            total_ms = (t1 - t0) * 1000.0
            ms_per_step = total_ms / total_steps
            steps_per_sec = 1000.0 / ms_per_step if ms_per_step > 0 else 0.0
            print(
                f"    {mode:<14} | {total_steps:>5} | {total_ms:>10.2f} | {ms_per_step:>18.3f} | {steps_per_sec:>18.1f} | {not ctrl.coils_energized}"
            )
            assert ctrl.current_step == 0
            assert not ctrl.coils_energized

        # 3. Live 25 ms Solenoid Test Pulse + Verified Coil/Solenoid Release
        print("\n[3] Live Solenoid Bell Test Pulse (25 ms) & Verified Release:")
        t_bell_0 = time.perf_counter()
        bell_res = ctrl.ring_bell(pulse_ms=25, throttle=1.0, polarity="+", idle_mode="hiz")
        t_bell_1 = time.perf_counter()
        ctrl.release_coils()

        # Inspect raw PCA9685 channels to confirm hardware de-energization:
        # Stepper1 H-bridge inputs: channels 9, 10, 11, 12; Motor4 H-bridge inputs: channels 5, 6
        pca = ctrl._kit._pca
        stepper_Compare = [pca.channels[ch].duty_cycle for ch in (9, 10, 11, 12)]
        motor4_channels = [pca.channels[ch].duty_cycle for ch in (5, 6)]

        print(f"    Bell Result             : {bell_res}")
        print(f"    Measured Wall Time      : {(t_bell_1 - t_bell_0) * 1000.0:.2f} ms")
        print(f"    motor4.throttle (Idle)  : {ctrl._kit.motor4.throttle}")
        print(f"    PCA9685 M4 ch[5,6] duty : {motor4_channels} (0 = Hi-Z de-energized)")
        print(f"    PCA9685 S1 ch[9..12]    : {stepper_Compare} (0 = coils de-energized)")
        assert bell_res["ok"] is True and bell_res["effective_pulse_ms"] == 25
        assert ctrl._kit.motor4.throttle is None
        assert motor4_channels == [0, 0]
        assert stepper_Compare == [0, 0, 0, 0]

        ctrl.shutdown_safe()

        # 4. End-to-End HTTP API & config.json Persistence across Server Restart
        print("\n[4] End-to-End HTTP API & config.json Persistence Test (Server Restart):")
        e2e_cfg_path = os.path.join(tmpdir, "e2e_config.json")
        port = 18080
        base_url = f"http://127.0.0.1:{port}"
        app_py = os.path.join(os.path.dirname(os.path.abspath(__file__)), "app.py")

        def wait_server_up(timeout: float = 8.0) -> dict:
            deadline = time.time() + timeout
            while time.time() < deadline:
                try:
                    with urllib.request.urlopen(f"{base_url}/api/state", timeout=1.0) as resp:
                        if resp.status == 200:
                            return json.loads(resp.read().decode("utf-8"))
                except Exception:
                    time.sleep(0.15)
            raise RuntimeError("Timed out waiting for Flask server to start")

        # Start Server Instance #1
        proc1 = subprocess.Popen(
            [sys.executable, app_py, "--host", "127.0.0.1", "--port", str(port), "--config", e2e_cfg_path, "--no-mqtt", "--no-startup-home"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        try:
            initial_state = wait_server_up()
            print(f"    Server #1 started (PID {proc1.pid}) | initial step_mode={initial_state['config']['step_mode']}")

            # Modify config and zones via HTTP POST /api/config
            custom_payload = {
                "dial_min": 42,
                "dial_max": 558,
                "step_mode": "INTERLEAVE",
                "step_delay_ms": 5.5,
                "start_delay_ms": 16.0,
                "ramp_steps": 30,
                "invert_direction": True,
                "bell_pulse_ms": 35,
                "bell_idle_mode": "brake",
                "move_mode": "home_first",
                "zones": [
                    {"id": "full_ahead", "name": "Full Ahead", "step": 540},
                    {"id": "stop", "name": "Stop", "step": 280},
                    {"id": "slow_astern", "name": "Slow Astern", "step": 140},
                ],
            }
            req = urllib.request.Request(
                f"{base_url}/api/config",
                data=json.dumps(custom_payload).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=3.0) as resp:
                post_res = json.loads(resp.read().decode("utf-8"))
            assert post_res["ok"] is True
            print("    Modified config & presets via HTTP POST /api/config -> HTTP 200 OK")
        finally:
            proc1.send_signal(signal.SIGTERM)
            proc1.wait(timeout=5.0)
            print(f"    Server #1 stopped cleanly via SIGTERM (exit code {proc1.returncode})")

        # Start Server Instance #2 against the same e2e_config.json
        proc2 = subprocess.Popen(
            [sys.executable, app_py, "--host", "127.0.0.1", "--port", str(port), "--config", e2e_cfg_path, "--no-mqtt", "--no-startup-home"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        try:
            restored_state = wait_server_up()
            rcfg = restored_state["config"]
            print(f"    Server #2 started (PID {proc2.pid}) | GET /api/state restored config:")
            print(f"      dial_min={rcfg['dial_min']}, dial_max={rcfg['dial_max']}, invert_direction={rcfg['invert_direction']}")
            print(f"      step_mode={rcfg['step_mode']}, step_delay_ms={rcfg['step_delay_ms']}, ramp_steps={rcfg['ramp_steps']}")
            print(f"      bell_pulse_ms={rcfg['bell_pulse_ms']}, bell_idle_mode={rcfg['bell_idle_mode']}, move_mode={rcfg['move_mode']}")
            print(f"      zones={[ (z['name'], z['step']) for z in rcfg['zones'] ]}")

            assert rcfg["dial_min"] == 42
            assert rcfg["dial_max"] == 558
            assert rcfg["step_mode"] == "INTERLEAVE"
            assert rcfg["step_delay_ms"] == 5.5
            assert rcfg["invert_direction"] is True
            assert rcfg["bell_pulse_ms"] == 35
            assert rcfg["bell_idle_mode"] == "brake"
            assert rcfg["move_mode"] == "home_first"
            assert len(rcfg["zones"]) == 3 and rcfg["zones"][0]["name"] == "Full Ahead"
        finally:
            proc2.send_signal(signal.SIGTERM)
            proc2.wait(timeout=5.0)
            print(f"    Server #2 stopped cleanly via SIGTERM (exit code {proc2.returncode})")

    print("\nALL LIVE HARDWARE & PERSISTENCE CHECKS PASSED SUCCESSFULLY.")


if __name__ == "__main__":
    run_live_hardware_benchmark()
