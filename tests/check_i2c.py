"""tests/check_i2c.py - asks the board for ping / I2C scan / sensors over MQTT. Run: python -m tests.check_i2c
Stop python -m rover.link first (same MQTT client id). Expected I2C devices: [41, 64] (ToF, INA219)."""
import json
import time

from rover.link import MqttTransport, load_secrets

t = MqttTransport(load_secrets())
t.set_handler(lambda topic, p: topic == "rover/evt" and print(p))
t.connect()
time.sleep(2)
for i, op in enumerate(("ping", "i2c", "sensors"), 1):
    t.publish("rover/cmd", json.dumps({"op": op, "id": i}))
time.sleep(3)
t.close()
