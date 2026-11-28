"""MQTT publisher & listener bridge for the Chadburn Input Lever service."""

from __future__ import annotations

import json
import logging
import threading
import time
from typing import Any, Dict, List, Optional

import paho.mqtt.client as mqtt

from lever_controller import ChadburnLeverController

logger = logging.getLogger("chadburn.mqtt")


class ChadburnMqttBridge:
    """Publishes settled Chadburn lever zones to `chadburn/porthole/set` and telemetry to `chadburn/lever/state`."""

    def __init__(self, controller: ChadburnLeverController) -> None:
        self.controller = controller
        self._lock = threading.RLock()
        self._client: Optional[mqtt.Client] = None
        self.started: bool = False
        self.connected: bool = False
        self.published_count: int = 0
        self.last_published: Optional[Dict[str, Any]] = None
        self.last_error: Optional[str] = None
        self.porthole_remote_state: Optional[Dict[str, Any]] = None
        self.recent_publishes: List[Dict[str, Any]] = []

        self.controller.add_zone_settled_listener(self._on_zone_settled)
        self.controller.add_telemetry_listener(self._on_telemetry)

    @property
    def lever_prefix(self) -> str:
        cfg = self.controller.config_store.get()
        return str(cfg.get("lever_topic_prefix", "chadburn/lever")).strip().strip("/")

    @property
    def porthole_set_topic(self) -> str:
        cfg = self.controller.config_store.get()
        return str(cfg.get("porthole_set_topic", "chadburn/porthole/set")).strip().strip("/")

    def get_status(self) -> Dict[str, Any]:
        cfg = self.controller.config_store.get()
        p = self.lever_prefix
        with self._lock:
            return {
                "enabled": bool(cfg.get("mqtt_enabled", True)),
                "started": self.started,
                "connected": self.connected,
                "broker": f"{cfg.get('mqtt_host', 'localhost')}:{cfg.get('mqtt_port', 1883)}",
                "porthole_set_topic": self.porthole_set_topic,
                "lever_state_topic": f"{p}/state",
                "lever_availability_topic": f"{p}/availability",
                "lever_recalibrate_topic": f"{p}/recalibrate",
                "published_count": self.published_count,
                "last_published": self.last_published,
                "last_error": self.last_error,
                "porthole_remote_state": self.porthole_remote_state,
                "recent_publishes": list(self.recent_publishes[-10:]),
            }

    def start(self) -> None:
        cfg = self.controller.config_store.get()
        if not cfg.get("mqtt_enabled", True):
            logger.info("MQTT disabled in config.json")
            return

        with self._lock:
            if self.started:
                return
            host = str(cfg.get("mqtt_host", "localhost")).strip()
            port = int(cfg.get("mqtt_port", 1883))
            username = str(cfg.get("mqtt_username", "")).strip()
            password = str(cfg.get("mqtt_password", ""))
            prefix = self.lever_prefix

            client = mqtt.Client(
                callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
                client_id=f"chadburn-lever-{int(time.time()) % 100000}",
            )
            if username:
                client.username_pw_set(username, password)

            client.will_set(f"{prefix}/availability", payload="offline", qos=1, retain=True)
            client.on_connect = self._on_connect
            client.on_disconnect = self._on_disconnect
            client.on_message = self._on_message
            client.reconnect_delay_set(min_delay=1, max_delay=30)

            self._client = client
            self.started = True

            try:
                client.connect_async(host, port, keepalive=60)
                client.loop_start()
                logger.info(
                    "Started Chadburn MQTT client -> %s:%d (target=%s, state=%s/state)",
                    host,
                    port,
                    self.porthole_set_topic,
                    prefix,
                )
            except Exception as exc:
                self.last_error = str(exc)
                logger.error("Failed to start MQTT connection: %s", exc)

    def stop(self) -> None:
        with self._lock:
            client = self._client
            self._client = None
            self.started = False
            self.connected = False

        if client is not None:
            try:
                client.publish(f"{self.lever_prefix}/availability", payload="offline", qos=1, retain=True)
            except Exception:
                pass
            try:
                client.loop_stop()
                client.disconnect()
            except Exception:
                pass

    def restart(self) -> None:
        self.stop()
        self.start()

    def _on_connect(
        self,
        client: mqtt.Client,
        userdata: Any,
        flags: Any,
        reason_code: Any,
        properties: Any = None,
    ) -> None:
        rc_val = getattr(reason_code, "value", reason_code)
        if rc_val == 0:
            prefix = self.lever_prefix
            with self._lock:
                self.connected = True
                self.last_error = None
            client.subscribe([(f"{prefix}/recalibrate", 1), ("chadburn/porthole/state", 0)])
            client.publish(f"{prefix}/availability", payload="online", qos=1, retain=True)
            self._on_telemetry(self.controller.get_state())
            logger.info("Connected to MQTT broker on chadburn")
        else:
            with self._lock:
                self.connected = False
                self.last_error = f"Connect failed: {reason_code}"
            logger.error("MQTT connect failed: %s", reason_code)

    def _on_disconnect(
        self,
        client: mqtt.Client,
        userdata: Any,
        flags: Any,
        reason_code: Any,
        properties: Any = None,
    ) -> None:
        with self._lock:
            self.connected = False
        logger.warning("Disconnected from MQTT broker (%s)", reason_code)

    def _on_message(self, client: mqtt.Client, userdata: Any, msg: mqtt.MQTTMessage) -> None:
        topic = msg.topic
        payload = msg.payload.decode("utf-8", errors="replace").strip()
        if topic.endswith("/recalibrate"):
            logger.info("Received MQTT recalibrate request")
            self.controller.reset_calibration()
        elif topic == "chadburn/porthole/state":
            try:
                data = json.loads(payload)
                if isinstance(data, dict):
                    with self._lock:
                        self.porthole_remote_state = {
                            "active_zone": data.get("active_zone"),
                            "current_step": data.get("current_step"),
                            "state": data.get("state"),
                        }
            except ValueError:
                pass

    def publish_zone_command(self, zone_name: str) -> bool:
        """Publish a settled zone command directly to `chadburn/porthole/set`."""
        with self._lock:
            client = self._client
            is_conn = self.connected
        topic = self.porthole_set_topic
        entry = {
            "timestamp": time.strftime("%H:%M:%S"),
            "topic": topic,
            "zone": zone_name,
            "delivered": False,
        }
        if client is not None and is_conn:
            try:
                client.publish(topic, payload=zone_name, qos=1, retain=False)
                entry["delivered"] = True
                logger.info("Published settled Chadburn zone %r -> %s", zone_name, topic)
            except Exception as exc:
                with self._lock:
                    self.last_error = str(exc)
                logger.error("Failed publishing zone %r: %s", zone_name, exc)

        with self._lock:
            self.published_count += 1
            self.last_published = entry
            self.recent_publishes.append(entry)
            if len(self.recent_publishes) > 20:
                self.recent_publishes = self.recent_publishes[-20:]
        return bool(entry["delivered"])

    def _on_zone_settled(self, zone_name: str, state_snapshot: Dict[str, Any]) -> None:
        self.publish_zone_command(zone_name)

    def _on_telemetry(self, st: Dict[str, Any]) -> None:
        with self._lock:
            client = self._client
            is_conn = self.connected
        if client is None or not is_conn:
            return

        payload = {
            "raw_counts": st["raw_counts"],
            "position": st["position"],
            "normalized": st["normalized"],
            "calibrated": st["calibrated"],
            "calibration_stage": st["calibration_stage"],
            "command_stage": st.get("command_stage", "IDLE"),
            "cal_min": st["cal_min"],
            "cal_center": st["cal_center"],
            "cal_max": st["cal_max"],
            "observed_span": st["observed_span"],
            "current_zone": st["current_zone"],
            "last_published_zone": st["last_published_zone"],
        }
        try:
            client.publish(
                f"{self.lever_prefix}/state",
                payload=json.dumps(payload),
                qos=0,
                retain=True,
            )
        except Exception as exc:
            logger.debug("Telemetry publish failed: %s", exc)
