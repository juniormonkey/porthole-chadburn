"""Flask web application & persistent MQTT service for the Chadburn Input Lever."""

from __future__ import annotations

import argparse
import atexit
import logging
import os
import signal
from typing import Any, Dict, Optional

from flask import Flask, jsonify, render_template, request

from config_store import ChadburnConfigStore
from lever_controller import ChadburnLeverController
from mqtt_bridge import ChadburnMqttBridge

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)


def create_app(
    config_path: str = "config.json",
    controller: Optional[ChadburnLeverController] = None,
    force_mock: bool = False,
    start_mqtt: bool = False,
    register_signals: bool = False,
) -> Flask:
    """Create the Chadburn Flask application and bind controller + MQTT bridge."""
    app = Flask(__name__, template_folder="templates", static_folder="static")

    store = controller.config_store if controller is not None else ChadburnConfigStore(config_path)
    ctrl = controller or ChadburnLeverController(config_store=store, force_mock=force_mock)
    mqtt_bridge = ChadburnMqttBridge(ctrl)

    def _cleanup() -> None:
        mqtt_bridge.stop()
        ctrl.shutdown()

    atexit.register(_cleanup)
    if register_signals:
        for sig in (signal.SIGINT, signal.SIGTERM):
            def _sig_handler(signum: int, _frame: Any) -> None:
                _cleanup()
                raise SystemExit(0)

            signal.signal(sig, _sig_handler)

    if start_mqtt:
        mqtt_bridge.start()

    app.config["CHADBURN_CONTROLLER"] = ctrl
    app.config["CHADBURN_CONFIG_STORE"] = store
    app.config["CHADBURN_MQTT_BRIDGE"] = mqtt_bridge

    def _full_state() -> Dict[str, Any]:
        st = ctrl.get_state()
        st["mqtt"] = mqtt_bridge.get_status()
        return st

    @app.route("/", methods=["GET"])
    def index() -> str:
        return render_template("index.html")

    @app.route("/position", methods=["GET"])
    def legacy_position() -> str:
        return str(ctrl.get_state()["position"])

    @app.route("/api/state", methods=["GET"])
    def api_state() -> Any:
        return jsonify(_full_state())

    @app.route("/api/config", methods=["GET"])
    def api_get_config() -> Any:
        return jsonify({"ok": True, "config": store.get()})

    @app.route("/api/config", methods=["POST", "PUT", "PATCH"])
    def api_update_config() -> Any:
        payload = request.get_json(silent=True) or {}
        try:
            updated = ctrl.update_config(payload)
            mqtt_keys = {
                "mqtt_enabled",
                "mqtt_host",
                "mqtt_port",
                "mqtt_username",
                "mqtt_password",
                "porthole_set_topic",
                "lever_topic_prefix",
            }
            if mqtt_bridge.started and (mqtt_keys & set(payload.keys())):
                mqtt_bridge.restart()
            return jsonify({"ok": True, "config": updated, "state": _full_state()})
        except ValueError as exc:
            return jsonify({"ok": False, "error": str(exc)}), 400

    @app.route("/api/calibrate/reset", methods=["POST"])
    def api_calibrate_reset() -> Any:
        ctrl.reset_calibration()
        return jsonify({"ok": True, "state": _full_state()})

    @app.route("/api/calibrate/point", methods=["POST"])
    def api_calibrate_point() -> Any:
        payload = request.get_json(silent=True) or {}
        point = str(payload.get("point", ""))
        try:
            ctrl.set_manual_point(point)
            return jsonify({"ok": True, "state": _full_state()})
        except ValueError as exc:
            return jsonify({"ok": False, "error": str(exc)}), 400

    @app.route("/api/calibrate/lock", methods=["POST"])
    def api_calibrate_lock() -> Any:
        try:
            ctrl.force_lock_calibration()
            return jsonify({"ok": True, "state": _full_state()})
        except ValueError as exc:
            return jsonify({"ok": False, "error": str(exc)}), 400

    @app.route("/api/mqtt/send-zone", methods=["POST"])
    def api_mqtt_send_zone() -> Any:
        payload = request.get_json(silent=True) or {}
        zone = str(payload.get("zone", "")).strip()
        if not zone:
            return jsonify({"ok": False, "error": "Missing 'zone'"}), 400
        delivered = mqtt_bridge.publish_zone_command(zone)
        return jsonify({"ok": True, "delivered": delivered, "zone": zone, "state": _full_state()})

    return app


def main() -> None:
    parser = argparse.ArgumentParser(description="Chadburn Input Lever Web UI + MQTT Service")
    parser.add_argument("--host", default=os.environ.get("CHADBURN_HOST", "0.0.0.0"))
    parser.add_argument("--port", type=int, default=int(os.environ.get("CHADBURN_PORT", "80")))
    parser.add_argument(
        "--config",
        default=os.environ.get("CHADBURN_CONFIG", os.path.join(os.path.dirname(__file__), "config.json")),
    )
    parser.add_argument("--mock", action="store_true", help="Force MockQuadratureEncoder")
    parser.add_argument("--no-mqtt", action="store_true", help="Disable MQTT startup")
    args = parser.parse_args()

    app = create_app(
        config_path=args.config,
        force_mock=args.mock,
        start_mqtt=not args.no_mqtt,
        register_signals=True,
    )
    app.run(host=args.host, port=args.port, debug=False, threaded=True)


if __name__ == "__main__":
    main()
