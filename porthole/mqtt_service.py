"""Persistent MQTT bridge for the Porthole Chadburn Telegraph & Bell controller."""

from __future__ import annotations

import json
import logging
import threading
import time
from typing import Any, Dict, List, Optional

import paho.mqtt.client as mqtt

from hardware import PortholeController

logger = logging.getLogger("porthole.mqtt")


class PortholeMqttBridge:
    """Connects a PortholeController to an MQTT broker for telegraph & bell automation."""

    def __init__(self, controller: PortholeController) -> None:
        self.controller = controller
        self._lock = threading.RLock()
        self._client: Optional[mqtt.Client] = None
        self.connected: bool = False
        self.started: bool = False
        self.messages_received: int = 0
        self.last_message: Optional[Dict[str, Any]] = None
        self.last_error: Optional[str] = None
        self.recent_messages: List[Dict[str, Any]] = []

        # Publish state updates automatically whenever controller commands complete
        self.controller.add_state_listener(self._on_controller_state_change)

    @property
    def topic_prefix(self) -> str:
        cfg = self.controller.config_store.get()
        return str(cfg.get("mqtt_topic_prefix", "chadburn/porthole")).strip().strip("/")

    def get_topics_info(self) -> Dict[str, str]:
        p = self.topic_prefix
        return {
            "set_zone_or_cmd": f"{p}/set",
            "bell_only": f"{p}/bell",
            "home": f"{p}/home",
            "step": f"{p}/step",
            "jog": f"{p}/jog",
            "estop": f"{p}/estop",
            "release": f"{p}/release",
            "state_pub": f"{p}/state",
            "active_zone_pub": f"{p}/active_zone",
            "availability_pub": f"{p}/availability",
        }

    def get_status(self) -> Dict[str, Any]:
        cfg = self.controller.config_store.get()
        with self._lock:
            return {
                "enabled": bool(cfg.get("mqtt_enabled", True)),
                "started": self.started,
                "connected": self.connected,
                "broker": f"{cfg.get('mqtt_host', 'localhost')}:{cfg.get('mqtt_port', 1883)}",
                "username": cfg.get("mqtt_username", ""),
                "topic_prefix": self.topic_prefix,
                "topics": self.get_topics_info(),
                "messages_received": self.messages_received,
                "last_message": self.last_message,
                "last_error": self.last_error,
                "recent_messages": list(self.recent_messages[-10:]),
            }

    def start(self, perform_startup_home: bool = True) -> None:
        cfg = self.controller.config_store.get()
        if perform_startup_home and cfg.get("auto_home_on_startup", True):
            logger.info("Running automatic startup homing sweep against physical 0 stop...")
            self.controller.home(wait=False)

        if not cfg.get("mqtt_enabled", True):
            logger.info("MQTT is disabled in config.json")
            return

        with self._lock:
            if self.started:
                return
            host = str(cfg.get("mqtt_host", "localhost")).strip()
            port = int(cfg.get("mqtt_port", 1883))
            username = str(cfg.get("mqtt_username", "")).strip()
            password = str(cfg.get("mqtt_password", ""))
            prefix = self.topic_prefix

            client = mqtt.Client(
                callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
                client_id=f"porthole-chadburn-{int(time.time()) % 100000}",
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
                logger.info("Started MQTT background loop connecting to %s:%d (prefix=%s)", host, port, prefix)
            except Exception as exc:
                self.last_error = str(exc)
                logger.error("Failed to start MQTT connection to %s:%d: %s", host, port, exc)

    def stop(self) -> None:
        with self._lock:
            client = self._client
            self._client = None
            self.started = False
            self.connected = False

        if client is not None:
            try:
                prefix = self.topic_prefix
                client.publish(f"{prefix}/availability", payload="offline", qos=1, retain=True)
            except Exception:
                pass
            try:
                client.loop_stop()
                client.disconnect()
            except Exception:
                pass

    def restart(self) -> None:
        self.stop()
        self.start(perform_startup_home=False)

    # ------------------------------------------------------------------
    # MQTT Callbacks
    # ------------------------------------------------------------------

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
            prefix = self.topic_prefix
            with self._lock:
                self.connected = True
                self.last_error = None
            subs = [
                (f"{prefix}/set", 1),
                (f"{prefix}/zone", 1),
                (f"{prefix}/command", 1),
                (f"{prefix}/bell", 1),
                (f"{prefix}/home", 1),
                (f"{prefix}/step", 1),
                (f"{prefix}/jog", 1),
                (f"{prefix}/estop", 1),
                (f"{prefix}/release", 1),
            ]
            client.subscribe(subs)
            client.publish(f"{prefix}/availability", payload="online", qos=1, retain=True)
            self.publish_state()
            logger.info("Connected to MQTT broker and subscribed to %s/#", prefix)
        else:
            with self._lock:
                self.connected = False
                self.last_error = f"Connect failed: {reason_code}"
            logger.error("MQTT connection failed with reason_code=%s", reason_code)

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
        logger.warning("Disconnected from MQTT broker (reason_code=%s)", reason_code)

    def _on_message(self, client: mqtt.Client, userdata: Any, msg: mqtt.MQTTMessage) -> None:
        topic = msg.topic
        raw_payload = msg.payload.decode("utf-8", errors="replace").strip()
        try:
            outcome = self.handle_mqtt_command(topic, raw_payload)
            self._record_message(topic, raw_payload, outcome)
        except Exception as exc:
            err_outcome = {"ok": False, "error": str(exc)}
            with self._lock:
                self.last_error = str(exc)
            self._record_message(topic, raw_payload, err_outcome)
            logger.error("Error handling MQTT message on %s (%r): %s", topic, raw_payload, exc)

    def _record_message(self, topic: str, payload: str, outcome: Dict[str, Any]) -> None:
        entry = {
            "timestamp": time.strftime("%H:%M:%S"),
            "topic": topic,
            "payload": payload,
            "outcome": outcome,
        }
        with self._lock:
            self.messages_received += 1
            self.last_message = entry
            self.recent_messages.append(entry)
            if len(self.recent_messages) > 25:
                self.recent_messages = self.recent_messages[-25:]

    def _on_controller_state_change(self, state_snapshot: Dict[str, Any]) -> None:
        self.publish_state(state_snapshot)

    def publish_state(self, state_snapshot: Optional[Dict[str, Any]] = None) -> None:
        with self._lock:
            client = self._client
            is_conn = self.connected
        if client is None or not is_conn:
            return

        st = state_snapshot or self.controller.get_state()
        cfg = st.get("config", {})
        prefix = self.topic_prefix

        state_payload = {
            "current_step": st["current_step"],
            "target_step": st["target_step"],
            "active_zone": st["active_zone"],
            "is_calibrated": st.get("is_calibrated", False),
            "state": st["state"],
            "coils_energized": st["coils_energized"],
            "bell_rings_count": st["bell_rings_count"],
            "zones": [{"id": z["id"], "name": z["name"], "step": z["step"]} for z in cfg.get("zones", [])],
        }
        try:
            client.publish(f"{prefix}/state", payload=json.dumps(state_payload), qos=0, retain=True)
            client.publish(
                f"{prefix}/active_zone",
                payload=str(st["active_zone"] or ""),
                qos=0,
                retain=True,
            )
        except Exception as exc:
            logger.debug("Failed to publish MQTT state: %s", exc)

    # ------------------------------------------------------------------
    # Command Parsing & Dispatch
    # ------------------------------------------------------------------

    def _should_force_home_first(self, explicit_home_first: Optional[bool]) -> Optional[bool]:
        """If pointer has not yet been homed since startup and auto_home_on_startup is True,
        perform a safe home-first sweep on the first command."""
        if explicit_home_first is not None:
            return explicit_home_first
        cfg = self.controller.config_store.get()
        if not self.controller.is_calibrated and cfg.get("auto_home_on_startup", True):
            return True
        return None

    def handle_mqtt_command(self, topic: str, raw_payload: str) -> Dict[str, Any]:
        """Parse and execute an incoming MQTT command on `chadburn/porthole/<subtopic>`."""
        prefix = self.topic_prefix
        subtopic = topic[len(prefix) :].strip("/").lower() if topic.startswith(prefix) else topic.split("/")[-1].lower()

        parsed_json: Optional[Any] = None
        if raw_payload.startswith("{") and raw_payload.endswith("}"):
            try:
                parsed_json = json.loads(raw_payload)
            except ValueError:
                parsed_json = None

        # 1. Subtopic: /estop
        if subtopic == "estop":
            return self.controller.emergency_stop()

        # 2. Subtopic: /release
        if subtopic == "release":
            return self.controller.release_coils()

        # 3. Subtopic: /home
        if subtopic == "home":
            if isinstance(parsed_json, dict):
                return self.controller.home(
                    homing_steps=parsed_json.get("homing_steps"),
                    move_to_dial_min=parsed_json.get("move_to_dial_min"),
                    wait=False,
                )
            return self.controller.home(wait=False)

        # 4. Subtopic: /bell
        if subtopic == "bell":
            if isinstance(parsed_json, dict):
                return self.controller.ring_bell(
                    pulse_ms=parsed_json.get("pulse_ms"),
                    throttle=parsed_json.get("throttle"),
                    polarity=parsed_json.get("polarity"),
                    idle_mode=parsed_json.get("idle_mode"),
                    on_cooldown=str(parsed_json.get("on_cooldown", "delay")),
                    wait=False,
                )
            pulse_override: Optional[int] = None
            if raw_payload.isdigit():
                pulse_override = int(raw_payload)
            return self.controller.ring_bell(
                pulse_ms=pulse_override,
                on_cooldown="delay",
                wait=False,
            )

        # 5. Subtopic: /jog
        if subtopic == "jog":
            if isinstance(parsed_json, dict):
                steps = int(parsed_json.get("steps", 0))
            else:
                steps = int(raw_payload)
            return self.controller.jog(steps=steps, wait=False)

        # 6. Subtopic: /step
        if subtopic == "step":
            if isinstance(parsed_json, dict):
                target = int(parsed_json.get("step", parsed_json.get("target_step", 0)))
                ring_bell = bool(parsed_json.get("ring_bell", False))
                home_first = self._should_force_home_first(parsed_json.get("home_first"))
            else:
                target = int(raw_payload)
                ring_bell = False
                home_first = self._should_force_home_first(None)
            return self.controller.move_to_step(
                target_step=target,
                ring_bell=ring_bell,
                home_first=home_first,
                wait=False,
            )

        # 7. Primary Command Subtopics: /set, /zone, /command
        if isinstance(parsed_json, dict):
            cmd_type = str(parsed_json.get("command", "")).strip().lower()
            if cmd_type == "estop":
                return self.controller.emergency_stop()
            if cmd_type == "release":
                return self.controller.release_coils()
            if cmd_type == "home":
                return self.controller.home(
                    homing_steps=parsed_json.get("homing_steps"),
                    move_to_dial_min=parsed_json.get("move_to_dial_min"),
                    wait=False,
                )
            if cmd_type in ("bell", "ring", "ring_bell"):
                return self.controller.ring_bell(
                    pulse_ms=parsed_json.get("pulse_ms"),
                    throttle=parsed_json.get("throttle"),
                    polarity=parsed_json.get("polarity"),
                    idle_mode=parsed_json.get("idle_mode"),
                    on_cooldown=str(parsed_json.get("on_cooldown", "delay")),
                    wait=False,
                )
            if cmd_type == "jog":
                return self.controller.jog(steps=int(parsed_json.get("steps", 0)), wait=False)

            if "zone" in parsed_json or "name" in parsed_json or "id" in parsed_json:
                zone_key = str(
                    parsed_json.get("zone") or parsed_json.get("name") or parsed_json.get("id")
                )
                return self.controller.move_to_zone(
                    zone_id_or_name=zone_key,
                    ring_bell=parsed_json.get("ring_bell"),
                    home_first=self._should_force_home_first(parsed_json.get("home_first")),
                    wait=False,
                )

            if "step" in parsed_json or "target_step" in parsed_json:
                target = int(parsed_json.get("step", parsed_json.get("target_step", 0)))
                cfg = self.controller.config_store.get()
                ring_bell = bool(parsed_json.get("ring_bell", not cfg.get("bell_muted", False)))
                return self.controller.move_to_step(
                    target_step=target,
                    ring_bell=ring_bell,
                    home_first=self._should_force_home_first(parsed_json.get("home_first")),
                    wait=False,
                )

            raise ValueError(f"Unrecognized JSON command payload: {raw_payload}")

        # Plain string payload on /set, /zone, /command
        cleaned = raw_payload.strip().strip('"').strip("'")
        upper = cleaned.upper()
        if upper == "HOME":
            return self.controller.home(wait=False)
        if upper in ("BELL", "RING"):
            return self.controller.ring_bell(on_cooldown="delay", wait=False)
        if upper in ("ESTOP", "EMERGENCY_STOP"):
            return self.controller.emergency_stop()
        if upper == "RELEASE":
            return self.controller.release_coils()

        # Check if plain string matches a zone name or zone ID
        try:
            return self.controller.move_to_zone(
                zone_id_or_name=cleaned,
                home_first=self._should_force_home_first(None),
                wait=False,
            )
        except ValueError:
            # If payload is an integer string (e.g. "290"), move directly to that step with bell
            if cleaned.lstrip("+-").isdigit():
                cfg = self.controller.config_store.get()
                return self.controller.move_to_step(
                    target_step=int(cleaned),
                    ring_bell=not cfg.get("bell_muted", False),
                    home_first=self._should_force_home_first(None),
                    wait=False,
                )
            raise
