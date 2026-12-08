# STM32 CAN vehicle telemetry

A prototype that simulates a car's sensors and sends them over a CAN bus to a control unit,
which forwards them to a Raspberry Pi gateway and then to a web dashboard and a phone app.

```
STM32F407 (car sensors) --CAN 500 kbit/s--> STM32F746 (control unit) --Ethernet/UDP--> Raspberry Pi --MQTT--> dashboard / phone
        ^                                          |
        '------------- DHT11 request (0x050) <-----'   (triggered by the "Read DHT11" button)
```

## Repository layout

| Folder | Content |
|---|---|
| `CAN_Transmitter_F407/` | STM32CubeIDE project for the STM32F407G-DISC1: periodic frames + DHT11 on request |
| `CAN_Receiver_F746/` | STM32CubeIDE project for the STM32F746G-DISCO: CAN filter, UDP forwarding, DHT11 request |
| `raspberry/receiver.py` | Python gateway: UDP in, MQTT out, MQTT command in, UDP command out |
| `docs/` | Web dashboard (PWA, installable on a phone) |

## CAN database

Standard 11-bit IDs, 500 kbit/s, multi-byte values in big-endian.

| ID | Direction | DLC | Byte 0 | Byte 1 | Byte 2 | Period |
|---|---|---|---|---|---|---|
| `0x100` | F407 -> F746 | 3 | RPM high | RPM low | Coolant (deg C) | 1 s |
| `0x200` | F407 -> F746 | 3 | Speed high | Speed low | Fuel (%) | 1 s |
| `0x300` | F407 -> F746 | 3 | Battery high (0.1 V) | Battery low | Outside (deg C, signed) | 1 s |
| `0x050` | F746 -> F407 | 1 | `0x01` = read DHT11 | | | On demand |
| `0x400` | F407 -> F746 | 3 | Humidity (%) | Temperature (deg C) | Status (0 OK, 1 no answer, 2 checksum) | On demand |

## Wiring

| Board | Pin | Goes to |
|---|---|---|
| F407 | PD1 (CAN1_TX) / PD0 (CAN1_RX) | Waveshare CAN board CTX / CRX |
| F407 | PA1 | DHT11 data |
| F746 | PB9 (CAN1_TX, D14) / PB8 (CAN1_RX, D15) | Waveshare CAN board CTX / CRX |
| F746 | RJ45 | Raspberry Pi eth0 |
| Waveshare boards | CANH, CANL, GND | each other (CANH-CANH, CANL-CANL, GND-GND) |

Power the CAN boards and the DHT11 from 3.3 V.

## Network

| Device | Address |
|---|---|
| Raspberry Pi (eth0) | 192.168.50.1/24 (static, no gateway) |
| STM32F746 | 192.168.50.2/24 |
| UDP: F746 -> Pi | port 5005 (sensor JSON, one line per second) |
| UDP: Pi -> F746 | port 5006 (command `DHT`) |

## How to run

1. Open each STM32 project in STM32CubeIDE, build and flash the matching board.
   In the F746 project, set `ETH_TEST_ONLY` to `0` for real operation.
2. On the Raspberry Pi: `sudo apt install python3-paho-mqtt`, then `python3 raspberry/receiver.py`.
3. Open the dashboard (see the `docs/` folder, published with GitHub Pages).

## MQTT topics

All topics are under the prefix `bayoovProjSTM32/` (HiveMQ public broker):
`engine/rpm`, `engine/coolant`, `motion/speed`, `motion/fuel`, `electrical/battery`,
`electrical/outside`, `status/can_ok`, `status/online`, `dht/humidity`, `dht/temperature`,
`dht/status`, `dht/all`, `all`, and the command topic `cmd/dht`.

The public broker is open to everyone: do not publish real private data on it.
