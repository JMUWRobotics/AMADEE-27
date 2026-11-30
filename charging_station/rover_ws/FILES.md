# What every file does

Workspace `rover_ws`: the rover side (ROS 2, Python) and the station side (pure Python) of `WIFI_diagram.md`, connected through MQTT. No JSON: typed ROS service fields, binary MQTT messages between rover and station, plain-text status for the external PC, INI slot file.

## How the pieces fit together

```
docking process ──(services request_charge / report_connected / complete / report_undocked,
(not implemented here)  topic charging/state, service reset_session)──►  charging_comm_node         (rclpy)
                                                                          │
                                                                          ▼
                                                                    ChargingClient                (message flow, no ROS; paho-mqtt)
                                                                          │  MQTT over WLAN, binary, request_id matching
                                                                          ▼
                                                                Mosquitto broker on the station
                                                                          ▲
                                          ┌───────────────────────────────┴───────────────────────────┐
                                    MqttLink (aiomqtt)                                          external PC (status_listener.py,
                                          ▲  (transport only)                                    plain-text topics, also uses MqttLink)
                                          │ used by
                              ChargingStation (what happens for which message) ──► Slot, SlotHardware
                              └────────── station/charging_station, pure Python + asyncio ────────────┘
```

Only `charging_comm_node.py` talks to ROS. Everything else is plain Python.

---

## Workspace root

| File | Purpose |
|---|---|
| `README.md` | Overview: build/run, diagram-to-code table, services, MQTT topics and binary layout, station program, special cases, open points, what was checked. |
| `FILES.md` | This file. |

## `src/rover_charging_interfaces/` (ROS interfaces)

| File | Purpose |
|---|---|
| `package.xml`, `CMakeLists.txt` | Generates the interfaces below (`rosidl_default_generators`, depends on `geometry_msgs`, `builtin_interfaces`). |
| `srv/RequestCharge.srv` | "Lade-Anfrage" -> slot assignment with ArUco ID and transform, or refusal. Request: `float64 voltage` [V], `float64 current` [A] (0 = parameter default). Response: `slot_id`, `aruco_id`, `adapter_transform` (`geometry_msgs/Transform`), `retry_after_s`. |
| `srv/ReportConnected.srv` | "Angedockt" -> confirmation (charging) or "Reject" (no connection, dock again). |
| `srv/CompleteCharging.srv` | "Ladevorgang beendet (Complete)" -> the station lowers the current. |
| `srv/ReportUndocked.srv` | "Bestätigung, dass er weg ist" -> ACK, session over. |
| `msg/ChargingState.msg` | Session state at the rover: IDLE, SLOT_ASSIGNED, CHARGING, COMPLETED, plus slot id and a detail text. |

All four services return `success`, `result_code` (`RESULT_OK`, `RESULT_REJECTED_BY_STATION`, `RESULT_COMMUNICATION_ERROR`, `RESULT_INVALID_STATE`, and for `RequestCharge` also `RESULT_INVALID_ARGUMENT`) and `message`.

## `src/rover_charging_comm/` (the rover node, ament_python)

| File | Purpose |
|---|---|
| `package.xml`, `setup.py`, `setup.cfg`, `resource/rover_charging_comm` | Package metadata for colcon/ament_python; entry point `charging_comm_node`. Depends on `rclpy`, `std_srvs`, `rover_charging_interfaces`, `python3-paho-mqtt`. |
| `config/charging_comm.yaml` | Parameters: `rover_id`, `mqtt_host`, `mqtt_port`, `mqtt_username`/`mqtt_password`, `mqtt_keepalive_s`, `topic_prefix`, `response_timeout_s`, `default_voltage`, `default_current`. |
| `launch/charging_comm.launch.py` | Starts the node with the parameter file (`params_file` argument). |
| `rover_charging_comm/station_protocol.py` | **The MQTT interface to the station:** topics, binary layout of requests and answers (`struct`), encode/decode functions, topic helpers. The docstring is the specification. **Identical copy of `station/charging_station/protocol.py`** - change both or none. |
| `rover_charging_comm/charging_client.py` | `ChargingClient`: the four messages of the diagram as blocking calls (`request_slot(voltage, current)`, `report_connected`, `send_complete`, `confirm_undocked`) on top of paho-mqtt (1.x and 2.x). Connects in the background and reconnects by itself, renews the subscription after every connect, publishes a request with a `request_id`, waits for the answer with the same id and kind and maps it to `Outcome` OK / REJECTED / COMM_ERROR / ABORTED. Keeps no session. |
| `rover_charging_comm/charging_comm_node.py` | The ROS node: declares parameters, offers the five services and the state topic, keeps the session state (IDLE -> SLOT_ASSIGNED -> CHARGING -> COMPLETED -> IDLE), checks voltage/current, and rejects calls in the wrong order with `RESULT_INVALID_STATE`. `main()` also handles an unusable `rover_id`. |

## `station/` (pure Python with asyncio, no ROS)

| File | Purpose |
|---|---|
| `requirements.txt` | `aiomqtt` 2.x (asyncio MQTT client on top of paho-mqtt 2.x). |
| `mosquitto_station.conf` | Minimal Mosquitto configuration for the broker on the station (listens on all interfaces, anonymous - for trying things out). |
| `slots_example.ini` | Example for `--slots-file`: one `[slot n]` section per slot with `aruco_id`, `translation`, optional `rotation`, `max_voltage`, `max_current`. |
| `status_listener.py` | Example for the external PC: subscribes to `charging/station/#` (retained plain text) with an `MqttLink` and prints every value (no polling). |
| `charging_station/__main__.py` | Makes `python3 -m charging_station` work. |
| `charging_station/cli.py` | Command line (`--help`): reads the slots, builds the `ChargingStation`, runs the event loop, stops cleanly on Ctrl+C / SIGTERM. |
| `charging_station/mqtt_link.py` | `MqttLink`: **the MQTT transport only.** Connect, reconnect, subscribe, deliver `(topic, bytes)` to a callback, `publish()`, last will. Does not know the protocol; used by `ChargingStation` and `status_listener.py`. |
| `charging_station/station.py` | `ChargingStation`: uses an `MqttLink` and **decides what happens for which message** (table `_handlers`: Lade-Anfrage, Angedockt, Complete, Weg-Bestätigung), decodes requests, sends answers, publishes the retained plain-text status, frees expired reservations. `handle(rover_id, Request) -> Response` works without MQTT. |
| `charging_station/slots.py` | `SlotConfig`, `Slot` (state and suitability check with the requested voltage/current), `default_slots`, `load_slots` (INI). |
| `charging_station/hardware.py` | `SlotHardware`: what the station does at a slot, as coroutines (`prepare(slot, voltage, current)`, check connection, `raise_current(slot, voltage, current)`, lower current, port off); `SimulatedHardware` (prints only) as stand-in; `HardwareError`. **The place to plug in the real hardware.** |
| `charging_station/protocol.py` | Same codec/specification as `station_protocol.py` in the rover package (**identical copy**). |

## Changed compared with the previous version

The station was restructured: the MQTT transport is its own class (`MqttLink`, `mqtt_link.py`) that `ChargingStation` (`station.py`) uses; the old `Station` (`logic.py`), `StationApp` and `mqtt_compat.py` are gone, their parts are now in `ChargingStation`, `slots.py` and `cli.py`. The station runs with `asyncio` and `aiomqtt` instead of paho threads; the hardware methods are `async`. The rover side is unchanged, as is the message format.

Before that: all JSON is gone (`target_values_json`, `station_info_json` and `has_adapter_transform` were removed from `RequestCharge.srv`, the MQTT payloads are binary (`struct`), the station status is one retained text topic per value, the slot file is INI). The C++ implementation is kept as a separate backup zip outside this workspace. No tests are included.
