"""Flask web application and combined MQTT service for the Porthole Stepper & Bell Debugger."""

from __future__ import annotations

import argparse
import atexit
import logging
import os
from typing import Any, Dict, Optional

from flask import Flask, jsonify, render_template, request

from config_store import ConfigStore
from hardware import PortholeController, register_safety_handlers
from mqtt_service import PortholeMqttBridge

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)


def create_app(
    config_path: str = "config.json",
    controller: Optional[PortholeController] = None,
    force_mock: bool = False,
    register_signals: bool = False,
    start_mqtt: bool = False,
    perform_startup_home: bool = False,
) -> Flask:
    """Application factory creating the Flask app, binding PortholeController and PortholeMqttBridge."""
    app = Flask(__name__, template_folder="templates", static_folder="static")

    store = controller.config_store if controller is not None else ConfigStore(config_path)
    ctrl = controller or PortholeController(config_store=store, force_mock=force_mock)
    register_safety_handlers(ctrl, install_signal_handlers=register_signals)

    mqtt_bridge = PortholeMqttBridge(ctrl)
    if start_mqtt:
        mqtt_bridge.start(perform_startup_home=perform_startup_home)
        atexit.register(mqtt_bridge.stop)
    elif perform_startup_home and store.get().get("auto_home_on_startup", True):
        ctrl.home(wait=False)

    app.config["PORTHOLE_CONTROLLER"] = ctrl
    app.config["PORTHOLE_CONFIG_STORE"] = store
    app.config["PORTHOLE_MQTT_BRIDGE"] = mqtt_bridge

    def _full_state() -> Dict[str, Any]:
        st = ctrl.get_state()
        st["mqtt"] = mqtt_bridge.get_status()
        return st

    @app.route("/", methods=["GET"])
    def index() -> str:
        return render_template("index.html")

    @app.route("/api/state", methods=["GET"])
    def api_get_state() -> Any:
        return jsonify(_full_state())

    @app.route("/api/mqtt", methods=["GET"])
    def api_get_mqtt() -> Any:
        return jsonify({"ok": True, "mqtt": mqtt_bridge.get_status()})

    @app.route("/api/config", methods=["GET"])
    def api_get_config() -> Any:
        return jsonify({"ok": True, "config": store.get()})

    @app.route("/api/config", methods=["POST", "PUT", "PATCH"])
    def api_update_config() -> Any:
        payload = request.get_json(silent=True) or {}
        try:
            updated = ctrl.update_config(payload)
            mqtt_keys = {"mqtt_enabled", "mqtt_host", "mqtt_port", "mqtt_username", "mqtt_password", "mqtt_topic_prefix"}
            if mqtt_bridge.started and (mqtt_keys & set(payload.keys())):
                mqtt_bridge.restart()
            else:
                mqtt_bridge.publish_state()
            return jsonify({"ok": True, "config": updated, "state": _full_state()})
        except ValueError as exc:
            return jsonify({"ok": False, "error": str(exc)}), 400

    @app.route("/api/zones", methods=["POST", "PUT"])
    def api_update_zones() -> Any:
        payload = request.get_json(silent=True) or {}
        zones = payload.get("zones")
        if not isinstance(zones, list):
            return jsonify({"ok": False, "error": "Expected 'zones' list"}), 400
        try:
            updated = ctrl.update_config({"zones": zones})
            mqtt_bridge.publish_state()
            return jsonify({"ok": True, "zones": updated["zones"], "config": updated})
        except ValueError as exc:
            return jsonify({"ok": False, "error": str(exc)}), 400

    @app.route("/api/zone/select", methods=["POST"])
    def api_select_zone() -> Any:
        payload = request.get_json(silent=True) or {}
        zone = payload.get("zone") or payload.get("id") or payload.get("name")
        if not zone:
            return jsonify({"ok": False, "error": "Missing 'zone' identifier"}), 400
        ring_bell = payload.get("ring_bell")
        home_first = payload.get("home_first")
        wait = bool(payload.get("wait", False))
        try:
            res = ctrl.move_to_zone(
                str(zone),
                ring_bell=ring_bell,
                home_first=home_first,
                wait=wait,
            )
            return jsonify({**res, "state": _full_state()})
        except ValueError as exc:
            return jsonify({"ok": False, "error": str(exc)}), 404

    @app.route("/api/move", methods=["POST"])
    @app.route("/api/move-to-step", methods=["POST"])
    def api_move_to_step() -> Any:
        payload = request.get_json(silent=True) or {}
        if "target_step" not in payload and "step" not in payload:
            return jsonify({"ok": False, "error": "Missing 'target_step'"}), 400
        target_step = int(payload.get("target_step", payload.get("step", 0)))
        ring_bell = bool(payload.get("ring_bell", False))
        home_first = payload.get("home_first")
        wait = bool(payload.get("wait", False))
        res = ctrl.move_to_step(
            target_step=target_step,
            ring_bell=ring_bell,
            home_first=home_first,
            zone_name=payload.get("zone_name"),
            wait=wait,
        )
        return jsonify({**res, "state": _full_state()})

    @app.route("/api/jog", methods=["POST"])
    def api_jog() -> Any:
        payload = request.get_json(silent=True) or {}
        steps = int(payload.get("steps", 0))
        wait = bool(payload.get("wait", False))
        res = ctrl.jog(steps=steps, wait=wait)
        return jsonify({**res, "state": _full_state()})

    @app.route("/api/home", methods=["POST"])
    def api_home() -> Any:
        payload = request.get_json(silent=True) or {}
        homing_steps = payload.get("homing_steps")
        move_to_dial_min = payload.get("move_to_dial_min")
        wait = bool(payload.get("wait", False))
        res = ctrl.home(
            homing_steps=int(homing_steps) if homing_steps is not None else None,
            move_to_dial_min=bool(move_to_dial_min) if move_to_dial_min is not None else None,
            wait=wait,
        )
        return jsonify({**res, "state": _full_state()})

    @app.route("/api/set-zero", methods=["POST"])
    def api_set_zero() -> Any:
        res = ctrl.set_zero()
        return jsonify({**res, "state": _full_state()})

    @app.route("/api/bell/ring", methods=["POST"])
    def api_ring_bell() -> Any:
        payload = request.get_json(silent=True) or {}
        try:
            res = ctrl.ring_bell(
                pulse_ms=payload.get("pulse_ms"),
                throttle=payload.get("throttle"),
                polarity=payload.get("polarity"),
                idle_mode=payload.get("idle_mode"),
                on_cooldown=str(payload.get("on_cooldown", "block")),
                strict_limit=bool(payload.get("strict_limit", False)),
                wait=bool(payload.get("wait", True)),
            )
            status_code = 200 if res.get("ok", False) else 429
            return jsonify({**res, "state": _full_state()}), status_code
        except ValueError as exc:
            return jsonify({"ok": False, "error": str(exc)}), 400

    @app.route("/api/release", methods=["POST"])
    def api_release() -> Any:
        res = ctrl.release_coils()
        return jsonify({**res, "state": _full_state()})

    @app.route("/api/estop", methods=["POST"])
    def api_estop() -> Any:
        res = ctrl.emergency_stop()
        return jsonify({**res, "state": _full_state()})

    @app.route("/api/stress-test", methods=["POST"])
    def api_stress_test() -> Any:
        payload = request.get_json(silent=True) or {}
        cfg = store.get()
        step_a = int(payload.get("step_a", cfg["dial_min"]))
        step_b = int(payload.get("step_b", cfg["dial_max"]))
        cycles = int(payload.get("cycles", 3))
        wait = bool(payload.get("wait", False))
        res = ctrl.run_stress_test(step_a=step_a, step_b=step_b, cycles=cycles, wait=wait)
        return jsonify({**res, "state": _full_state()})

    return app


def main() -> None:
    parser = argparse.ArgumentParser(description="Porthole Stepper & Bell Debugger + MQTT Service")
    parser.add_argument("--host", default=os.environ.get("PORTHOLE_HOST", "0.0.0.0"))
    parser.add_argument("--port", type=int, default=int(os.environ.get("PORTHOLE_PORT", "8080")))
    parser.add_argument(
        "--config",
        default=os.environ.get("PORTHOLE_CONFIG", os.path.join(os.path.dirname(__file__), "config.json")),
    )
    parser.add_argument("--mock", action="store_true", help="Force MockMotorKit mode")
    parser.add_argument("--no-mqtt", action="store_true", help="Disable MQTT listener startup")
    parser.add_argument("--no-startup-home", action="store_true", help="Skip automatic homing sweep on startup")
    args = parser.parse_args()

    app = create_app(
        config_path=args.config,
        force_mock=args.mock,
        register_signals=True,
        start_mqtt=not args.no_mqtt,
        perform_startup_home=not args.no_startup_home,
    )
    app.run(host=args.host, port=args.port, debug=False, threaded=True)


if __name__ == "__main__":
    main()
