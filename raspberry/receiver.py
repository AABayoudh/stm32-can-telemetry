#!/usr/bin/env python3
# Gateway between the F746 (UDP over Ethernet) and the internet (MQTT).
#   F746 -> Pi : periodic sensor JSON, and DHT11 JSON answers (UDP port 5005)
#   Pi -> F746 : command "DHT" (UDP port 5006), triggered by an MQTT message
# ASCII only on purpose (avoids the encoding error seen before).

import socket
import json
import time
import uuid
import paho.mqtt.client as mqtt

# ---------------- UDP settings ----------------
LISTEN_IP = "0.0.0.0"          # Listen on all interfaces (eth0 included)
UDP_PORT = 5005                # F746 -> Pi (sensor data), same as UDP_PORT in the F746 code
F7_IP = "192.168.50.2"         # The F746's address on the Ethernet link
F7_CMD_PORT = 5006             # Pi -> F746 (commands), same as UDP_CMD_PORT in the F746 code

# ---------------- MQTT settings ----------------
BROKER = "broker.hivemq.com"
MQTT_PORT = 1883
BASE = "bayoovProjSTM32"                    # All topics start with this prefix
TOPIC_STATUS = BASE + "/status/online"
TOPIC_CMD_DHT = BASE + "/cmd/dht"           # Dashboard publishes here to ask for a DHT11 read

CLIENT_ID = "bayoov-stm32-pi-" + uuid.uuid4().hex[:8]

# ---------------- UDP sockets ----------------
rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)   # Receives from the F746
rx_sock.bind((LISTEN_IP, UDP_PORT))
tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)   # Sends commands to the F746

# ---------------- MQTT client ----------------
# paho-mqtt 2.x needs a callback API version, 1.x does not know it
try:
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=CLIENT_ID)
except AttributeError:
    client = mqtt.Client(client_id=CLIENT_ID)

client.will_set(TOPIC_STATUS, "offline", qos=1, retain=True)   # Published by the broker if we vanish


def on_connect(client, userdata, flags, rc, *args):
    print(f"[MQTT] connected to {BROKER} (result: {rc})")
    client.publish(TOPIC_STATUS, "online", qos=1, retain=True)
    # Subscribe here (not once at startup) so the subscription is restored after a reconnection
    client.subscribe(TOPIC_CMD_DHT, qos=0)


def on_disconnect(client, userdata, *args):
    print("[MQTT] disconnected, the library will retry automatically")


def on_message(client, userdata, msg):
    # Runs in the MQTT thread, so it never blocks the UDP reception
    if msg.topic == TOPIC_CMD_DHT:
        if msg.retain:
            return   # Ignore an old stored command: only act on live button presses
        print("[CMD] DHT read requested -> sending 'DHT' to the F746")
        tx_sock.sendto(b"DHT", (F7_IP, F7_CMD_PORT))


client.on_connect = on_connect
client.on_disconnect = on_disconnect
client.on_message = on_message
client.reconnect_delay_set(min_delay=1, max_delay=30)
client.connect_async(BROKER, MQTT_PORT, keepalive=30)
client.loop_start()


def publish_sensors(d):
    """Periodic car values: one topic per value, plus the full JSON."""
    topics = {
        BASE + "/engine/rpm":         d["rpm"],
        BASE + "/engine/coolant":     d["coolant"],
        BASE + "/motion/speed":       d["speed"],
        BASE + "/motion/fuel":        d["fuel"],
        BASE + "/electrical/battery": d["battery"],
        BASE + "/electrical/outside": d["outside"],
        BASE + "/status/can_ok":      d["can_ok"],
    }
    for topic, value in topics.items():
        client.publish(topic, str(value), qos=0, retain=True)
    client.publish(BASE + "/all", json.dumps(d), qos=0, retain=True)


def publish_dht(dht):
    """On-demand DHT11 answer. 'ts' (milliseconds) lets the dashboard know it is a NEW reading."""
    out = {
        "humidity": dht["humidity"],
        "temperature": dht["temperature"],
        "status": dht["status"],          # 0 OK, 1 no answer from sensor, 2 checksum error
        "ts": int(time.time() * 1000),
    }
    client.publish(BASE + "/dht/humidity",    str(out["humidity"]),    qos=0, retain=True)
    client.publish(BASE + "/dht/temperature", str(out["temperature"]), qos=0, retain=True)
    client.publish(BASE + "/dht/status",      str(out["status"]),      qos=0, retain=True)
    client.publish(BASE + "/dht/all",         json.dumps(out),         qos=0, retain=True)


print(f"Listening on UDP port {UDP_PORT}... (Ctrl+C to stop)")

try:
    while True:
        data, addr = rx_sock.recvfrom(1024)
        text = data.decode(errors="replace").strip()

        try:
            d = json.loads(text)

            if "dht" in d:
                # ---- Answer to a DHT11 request ----
                h = d["dht"]
                print(f"[{addr[0]}] DHT11: humidity={h['humidity']}%  "
                      f"temperature={h['temperature']} C  status={h['status']}")
                publish_dht(h)
            else:
                # ---- Periodic car values ----
                print(
                    f"[{addr[0]}] "
                    f"RPM={d['rpm']}  coolant={d['coolant']} C  "
                    f"speed={d['speed']} km/h  fuel={d['fuel']}%  "
                    f"battery={d['battery']} V  outside={d['outside']} C  "
                    f"CAN_ok={d['can_ok']}  frames={d['frames']}"
                )
                publish_sensors(d)

        except (json.JSONDecodeError, KeyError, TypeError):
            print(f"[{addr[0]}] raw: {text}")

except KeyboardInterrupt:
    print("\nStopped.")
finally:
    client.publish(TOPIC_STATUS, "offline", qos=1, retain=True).wait_for_publish(timeout=2)
    client.loop_stop()
    client.disconnect()
    rx_sock.close()
    tx_sock.close()
