"""Optional CPS telemetry: publishes a JSON status to an MQTT broker at a low rate."""
from __future__ import annotations

import json
import time
from typing import Any, Dict

from robot.config import TelemetryConfig


class NullTelemetry:
    def publish(self, status: Dict[str, Any]) -> None:
        pass

    def close(self) -> None:
        pass


class MqttTelemetry:
    def __init__(self, cfg: TelemetryConfig, client=None):
        self.cfg = cfg
        if client is None:
            import paho.mqtt.client as mqtt          # pip install paho-mqtt
            try:                                     # paho-mqtt >= 2.0
                client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
            except AttributeError:                   # paho-mqtt 1.x
                client = mqtt.Client()
            client.connect(cfg.host, cfg.port, keepalive=30)
            client.loop_start()
        self.client = client
        self._last = 0.0

    def publish(self, status: Dict[str, Any]) -> None:
        now = time.monotonic()
        if now - self._last >= self.cfg.period_s:
            self._last = now
            self.client.publish(self.cfg.topic, json.dumps(status, default=str))

    def close(self) -> None:
        try:
            self.client.loop_stop()
            self.client.disconnect()
        except Exception:
            pass


def make_telemetry(cfg: TelemetryConfig):
    if not cfg.mqtt_enabled:
        return NullTelemetry()
    try:
        return MqttTelemetry(cfg)
    except Exception as e:                           # telemetry must never stop the robot
        print(f"[telemetry] MQTT disabled: {e}")
        return NullTelemetry()
