# Charging communication: rover (ROS 2, Python) and station (pure Python), over MQTT

Implements `WIFI_diagram.md`. **No JSON anywhere:** the ROS services carry typed values
(`float64 voltage`, `float64 current`, `int32 slot_id`, ...), the MQTT messages between rover
and station have a fixed binary layout, the status for the external PC is plain text and the
slot file of the station is an INI file.

- **Rover side** (`src/rover_charging_comm`): a ROS 2 node (`rclpy`). The docking process (not
  part of this workspace) calls one **ROS service per message of the diagram**. The node sends
  the message to the station over MQTT, waits for the answer and returns it in the response.
- **Station side** (`station/`): a plain Python program with `asyncio`, no ROS. It connects to
  the MQTT broker (Mosquitto) on the charging station, decides on the requests (free slots,
  hardware steps of the diagram) and answers. It also publishes its status for the external PC.
  The MQTT transport is a class of its own (`MqttLink`) that the station class (`ChargingStation`)
  uses; the station class decides what happens for which message.

```
docking process ──(ROS services)──► charging_comm node ──(MQTT over WLAN)──► Mosquitto broker ◄──► station program
(not implemented here)              topic charging/state                     on the charging station       │
                                                                                      ▲                    │ retained plain text
                                                                                      └──── external PC ◄──┘
```

| Folder | Content |
|---|---|
| `src/rover_charging_interfaces` | Services `RequestCharge`, `ReportConnected`, `CompleteCharging`, `ReportUndocked`, message `ChargingState` |
| `src/rover_charging_comm` | The rover node (`rclpy`, `paho-mqtt`), parameters, launch file |
| `station/` | Station program `charging_station`, example for the external PC, slot file, broker configuration |

## Build and run

Rover (ROS 2 Humble/Jazzy): `rosdep install --from-paths src -y --ignore-src`
(pulls `python3-paho-mqtt`), then
`colcon build --packages-select rover_charging_interfaces rover_charging_comm`.

Station (Python >= 3.8, no ROS): `pip install -r station/requirements.txt` (installs `aiomqtt`,
the asyncio MQTT client, which brings `paho-mqtt` 2.x with it) and the broker `apt install mosquitto`.

```
# charging station
mosquitto -c station/mosquitto_station.conf                              # broker, listens on 0.0.0.0:1883
cd station && python3 -m charging_station --slots-file slots_example.ini # station program (simulated hardware), --help for options

# external PC (optional): follow the station
python3 station/status_listener.py --host <station ip>

# rover
ros2 launch rover_charging_comm charging_comm.launch.py   # parameters: config/charging_comm.yaml (mqtt_host!)
ros2 service call /charging/request_charge rover_charging_interfaces/srv/RequestCharge "{voltage: 24.0, current: 5.0}"
```

## Diagram -> code

| Diagram | ROS service (docking process calls it) | Message to the station | Station: what happens, answer |
|---|---|---|---|
| Lade-Anfrage (Rover-ID, Spannung, Stromstärke) | `charging/request_charge` (`RequestCharge`: `voltage`, `current`) | `CHARGE_REQUEST` | checks free slots; `ok` + slot, ArUco ID, transform (voltage set, about 0.1 A) / `rejected` ("Keine Kapazität frei") |
| Navigation zum Ladeadapter, Angedockt | `charging/report_connected` (`ReportConnected`), after every docking attempt | `CONNECTED` | checks the connection; `ok` (current raised) / `rejected` ("Connection nicht vorhanden") |
| Ladevorgang beendet (Complete) | `charging/complete` (`CompleteCharging`) | `COMPLETE` | current lowered to about 0.1 A; `ok` |
| Bestätigung, dass er weg ist | `charging/report_undocked` (`ReportUndocked`), after the rover drove away | `UNDOCKED` | port off, session over; `ok` = ACK |

The loop "bis connection vorhanden, oder Abbruch" is the job of the docking process: dock,
call `report_connected`; on `RESULT_REJECTED_BY_STATION` dock again (wait `retry_after_s`),
and so on. To give up, call `complete` (gives the slot back), drive away, call `report_undocked`.

## ROS interface of the rover node

Node `charging_comm`, no namespace, so the names are `/charging/...`. Every service call
blocks until the station has answered (`response_timeout_s`, default 5 s).

| Service | Allowed in state | Result of RESULT_OK | Other result codes |
|---|---|---|---|
| `charging/request_charge` <br>request `float64 voltage` [V], `float64 current` [A]; **0 = use the parameter `default_voltage` / `default_current`** | IDLE | SLOT_ASSIGNED; response has `int32 slot_id`, `int32 aruco_id`, `geometry_msgs/Transform adapter_transform` | `REJECTED_BY_STATION` (+`retry_after_s`), `COMMUNICATION_ERROR`, `INVALID_STATE`, `INVALID_ARGUMENT` (voltage or current negative / NaN / infinite; nothing is sent to the station) |
| `charging/report_connected` | SLOT_ASSIGNED | CHARGING | `REJECTED_BY_STATION` = no connection, dock again (+`retry_after_s`; state stays SLOT_ASSIGNED), `COMMUNICATION_ERROR`, `INVALID_STATE` |
| `charging/complete` | SLOT_ASSIGNED, CHARGING, COMPLETED (repeating is fine) | COMPLETED | `COMMUNICATION_ERROR`, `INVALID_STATE` (IDLE), `REJECTED_BY_STATION` |
| `charging/report_undocked` | COMPLETED | IDLE (session over) | `COMMUNICATION_ERROR`, `INVALID_STATE`, `REJECTED_BY_STATION` |
| `charging/reset_session` (`std_srvs/Trigger`) | any | IDLE; **the station is not told** | - |

`success`, `result_code` and `message` are in every response. After `COMMUNICATION_ERROR` the
state is unchanged, so the same call can simply be repeated.

Topic `charging/state` (`ChargingState`, transient local, published on every change): `IDLE`,
`SLOT_ASSIGNED`, `CHARGING`, `COMPLETED`, plus `slot_id` and a `detail` text.

Parameters (`config/charging_comm.yaml`): `rover_id`, `mqtt_host`, `mqtt_port`,
`mqtt_username`, `mqtt_password`, `mqtt_keepalive_s`, `topic_prefix`, `response_timeout_s`,
`default_voltage`, `default_current` (write them as decimals, `24.0`, not `24`: a ROS parameter
declared as double does not accept an integer).

## MQTT protocol (rover <-> station)

The broker runs on the station, the station program connects to it like any client. The
complete specification is the docstring of `station/charging_station/protocol.py` (the same
file is in `src/rover_charging_comm/rover_charging_comm/station_protocol.py`).

| Topic | Direction | Content |
|---|---|---|
| `charging/rover/<rover_id>/request` | rover -> station, QoS 1 | binary, see below |
| `charging/rover/<rover_id>/response` | station -> rover, QoS 1 | binary, see below |
| `charging/station/online` | station -> all, retained | text `online` / `offline` (last will) |
| `charging/station/slot/<n>/state` | station -> all, retained | text `free`, `reserved`, `charging` or `completed` |
| `charging/station/slot/<n>/rover_id` | station -> all, retained | text: the rover that uses the slot, or `none` |
| `charging/station/last_event` | station -> all, retained | text: the last thing that happened |

Binary layout (big endian; `u8`/`u64` unsigned, `i32` signed 32 bit, `f64` double, `f32` float):

| Message | Layout |
|---|---|
| request, header | `version u8 (=1)` `kind u8` `request_id u64` |
| `CHARGE_REQUEST` (kind 1) | header, `voltage f64` `current f64` (0 = not specified), 26 bytes |
| `CONNECTED` (2), `COMPLETE` (3), `UNDOCKED` (4) | header, `slot_id i32`, 14 bytes |
| response, header | `version u8` `kind u8` `status u8` `request_id u64`; kind and request id are copied from the request |
| status `OK` (0) to `CHARGE_REQUEST` | header, `slot_id i32` `aruco_id i32` `x y z f64` (translation) `qx qy qz qw f64` (rotation), 75 bytes |
| status `OK` (0) to the others | header only, 11 bytes |
| status `REJECTED` (1) | header, `retry_after_s f32`, then the reason as UTF-8 text (rest of the payload) |
| status `ERROR` (2) | header, then the reason as UTF-8 text (rest of the payload). Used when a request cannot be handled (unknown session, wrong order, hardware problem, malformed) |

The station answers a repeated request like the first one, and ignores a message with another
version or a wrong length (if request id and kind could be read, it answers `ERROR` instead).

**Trade-off:** the binary payloads cannot be read in `mosquitto_sub`. To watch the traffic use
the station log, `status_listener.py` (plain text) or `mosquitto_sub -t 'charging/station/#' -v`
(the status topics are text). The codec file exists **twice** (station and rover package) so
that neither package needs the other; the two copies must stay identical:
`cmp station/charging_station/protocol.py src/rover_charging_comm/rover_charging_comm/station_protocol.py`.

## The station program

`python3 -m charging_station` (from `station/`), options: `--host/--port/--username/--password/--prefix`
(broker), `--slots N` or `--slots-file slots_example.ini`, `--reservation-timeout S`,
`--retry-after S`, and test options `--simulate-connection-after N`, `--reject-all`, `--delay S`.

```
cli.py  ──►  ChargingStation (station.py)  ──uses──►  MqttLink (mqtt_link.py, aiomqtt)  ◄──► broker
              │  what happens for which message
              ├── slots.py       slot configuration (INI) and slot state
              └── hardware.py    SlotHardware: what is done at a slot (async)
```

| Module | Job |
|---|---|
| `mqtt_link.py` | `MqttLink`: **only the transport**. Connects, reconnects (1 s, doubling up to 10 s), subscribes after every connect, hands each received message to a callback as `(topic, bytes)`, sends messages (`publish()` returns `False` instead of queueing when there is no connection), sets the last will and says it itself on a clean stop. Knows nothing about rovers, slots or the protocol. `status_listener.py` uses it too. |
| `station.py` | `ChargingStation`: creates an `MqttLink` and **regulates what happens for which message**: the table `self._handlers` maps `CHARGE_REQUEST`, `CONNECTED`, `COMPLETE`, `UNDOCKED` to one method each (slot choice, hardware calls, answer). Decodes the requests, sends the answers, publishes the retained plain-text status (only changed values are published again) and frees expired reservations once a second. `handle(rover_id, request)` does the decision without MQTT. |
| `slots.py` | `SlotConfig` / `Slot`: a slot is `free -> reserved -> charging -> completed -> free`. It is suitable if the requested `voltage` / `current` do not exceed its `max_voltage` / `max_current` (0 = not specified fits every slot). Reads the INI slot file. |
| `hardware.py` | `SlotHardware`: the five things the station does at a slot, as coroutines (`prepare(slot, voltage, current)` = voltage + 0.1 A, check connection, `raise_current(slot, voltage, current)`, lower current, port off). `SimulatedHardware` only prints. **Replace it with the real hardware access**; a `HardwareError` becomes status `error` for the rover. A blocking driver library is called with `await asyncio.to_thread(...)`. |
| `cli.py` | Command line; starts the event loop, Ctrl+C / SIGTERM stop the station cleanly (it says `offline`). |

**asyncio:** everything runs in one event loop. Messages are handled one after the other (a
second request waits until the first is answered, also while the hardware is being waited for),
and the once-a-second expiry of reservations takes the same lock, so two requests never get the
same slot.

Slot file (`slots_example.ini`), one section per slot:

```
[slot 1]
aruco_id = 11
translation = 0.0 0.0 0.35        # x y z [m]
rotation = 0.0 0.0 0.0 1.0        # qx qy qz qw (optional)
max_voltage = 30.0                # optional
max_current = 10.0                # optional
```

The station answers a repeated request like the first one (same slot again). A reserved slot
whose rover never reports a connection is freed after `--reservation-timeout` (default: never).

**External PC:** it does not poll. It subscribes to `charging/station/#` (retained, so it has
the current values right after subscribing) and gets one plain-text value per topic, nothing to
parse; see `station/status_listener.py`. How the PC sends the docking/undocking command to the
rover is not part of this workspace.

## Behaviour in special cases

- **Broker not reachable / WLAN down:** both programs connect in the background and reconnect
  by themselves (1 s, doubling up to 10 s) and renew their subscriptions. A rover call while not
  connected fails at once with `COMMUNICATION_ERROR` ("not connected to the MQTT broker").
  MQTT keepalive is 10 s (`mqtt_keepalive_s`). After a reconnect the station publishes its
  status topics again, also if the broker lost its retained messages.
- **Station program not running** (broker is): no answer -> `COMMUNICATION_ERROR` after `response_timeout_s`.
- **Late, duplicate, foreign or damaged answers** are ignored (answers are matched by `request_id` and kind).
- **Node restarts during a session:** the node forgets the session, the station still has it
  (slot stays `reserved`/`charging`/`completed`). Use `--reservation-timeout` for the first case;
  for the others restart the station program or add a rule for it. `charging/reset_session` lets the
  node accept a new `request_charge` when the station cannot be reached.
- **Calls at the same time** are served one after the other, on the rover (one executor thread, lock) and on the station (one message after the other, lock).
- `request_charge` while a session exists -> `INVALID_STATE`, not a second request to the station.

## Please check

1. The diagram has no message names for "Angedockt" and "Bestätigung, dass er weg ist": I used `CONNECTED` and `UNDOCKED`.
2. The diagram has no answer to "Complete". Here the station answers `ok`, so the docking process knows that the message arrived before it drives away.
3. `aruco_id` and `adapter_transform` (translation + quaternion) in the answer to `CHARGE_REQUEST` are my fields. Voltage in V and current in A are my reading of "Spannung, Stromstärke"; the station uses them to pick a suitable slot and passes them to the hardware (`prepare`, `raise_current`).
4. `rover_id` is a parameter, not a field of the service (one rover = one id, it is part of the MQTT topic).
5. Security: `station/mosquitto_station.conf` allows anonymous access for trying things out. For real use set up users or TLS (the username/password options exist; TLS is not wired in).
6. The slot data (ArUco ids, transforms, limits) are example values; put the real ones into a slot file.
7. The station uses `aiomqtt` 2.x. I wrote against its documentation and could not run the real library here (see below); `MqttLink` is the only place that touches it, so replacing the library means changing one file.
8. The hardware methods are `async def`, so a real implementation can wait without blocking the station. If you prefer plain methods, tell me and I change `ChargingStation` to call them in a thread.
9. Binary instead of JSON means: change the layout only in both codec copies and raise `VERSION`; a rover and a station with different versions ignore each other's messages.

## What was checked

ROS 2, aiomqtt, paho-mqtt and Mosquitto are not installed where this was written, so:

- Checked with stand-ins (a fake `paho.mqtt.client` with a small in-memory broker for the rover node, a fake `aiomqtt` that uses the same broker for the station, a fake `rclpy`, rosidl classes generated from the real `.srv`/`.msg` files): the rover node (in the paho 1.x and the paho 2.x call style) and the asyncio station program talking to each other. Covered: the codec (hand-built byte layouts, round trips, every kind of malformed payload, 20000 random payloads), `MqttLink` alone (broker down at the start, reconnect, renewed subscription, error in the handler, last will on a clean stop), the whole flow incl. "no connection" retry and typed 24 V / 5 A (default) and 12.5 V / 3.25 A values arriving unchanged at the hardware, invalid values, order violations, a second rover being refused, two simultaneous requests for the same slot, the external PC seeing the slot life cycle as plain text, junk on both topics, broker outage with lost retained messages and reconnect, timeout with a late answer, shutdown while waiting, an unusable `rover_id`; plus the station logic alone (suitable slots, reservation timeout, hardware error), the INI slot file (valid and broken files), `status_listener.py` and the command line of the station (including Ctrl+C).
- **Not** checked: a real `colcon build` (ament_python, rosidl, launch, parameter types in the yaml), the real `aiomqtt` / `paho-mqtt` libraries and a real Mosquitto broker (the stand-in follows the documented aiomqtt 2.x API: `Client(...)` as async context manager, `subscribe`, `publish`, `messages`, `Will`, `MqttError`), how rclpy behaves with a service callback that blocks for seconds, and any real hardware. Tests were not written into the workspace, as agreed.
