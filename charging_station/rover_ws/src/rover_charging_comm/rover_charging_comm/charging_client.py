"""Rover side of the charging message flow without ROS (WIFI_diagram.md over MQTT, see
station_protocol.py), on top of paho-mqtt (works with paho 1.x and 2.x).

  request_slot()      Lade-Anfrage      -> Bestätigung + slot + ArUco id / transform, or refusal
  report_connected()  Angedockt         -> Bestätigung (connection ok) or Reject (no connection)
  send_complete()     Complete          -> the station lowers the current
  confirm_undocked()  rover is gone     -> ACK, session over

Every call publishes one request and blocks until the answer with the same request_id arrives
(limit response_timeout_s). A call can be interrupted through the abort callable. The client
keeps no session: the caller passes the slot id. Calls must not run concurrently (the ROS
node serializes them).
"""
import enum
import math
import random
import threading
import time
from dataclasses import dataclass,field
import paho.mqtt.client as mqtt

from . import station_protocol as proto


class Outcome(enum.Enum):
    OK = "ok"                  # status "ok"
    REJECTED = "rejected"      # status "rejected" (message = reason, retry_after_s)
    COMM_ERROR = "comm_error"  # broker not connected, no answer in time, status "error", unusable answer
    ABORTED = "aborted"        # the abort callable returned True


@dataclass
class ClientConfig:
    host: str = ""        # MQTT broker on the charging station
    port: int = 0
    username: str = ""             # empty = anonymous
    password: str = ""
    keepalive_s: int = 10
    topic_prefix: str = ""
    rover_id: str = ""      # one topic level, see station_protocol.valid_topic_level()
    response_timeout_s: float = 5.0  # limit of one request/answer exchange
    
@dataclass
class Result:
    outcome: Outcome = Outcome.COMM_ERROR
    message: str = ""              # reason / error text
    retry_after_s: float = 0.0     # REJECTED: the station's hint how long to wait
    # request_slot with OK:
    slot_id: int = -1
    aruco_ids: list[int] = field(default_factory=list)
    adapter_transforms: list[tuple] = field(default_factory=list)


def _failed(reason_code):
    """paho 2.x passes a ReasonCode object, paho 1.x an int."""
    is_failure = getattr(reason_code, "is_failure", None)
    return bool(is_failure) if is_failure is not None else reason_code != 0


def _new_paho_client(client_id):
    try:  # paho-mqtt 2.x
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id, clean_session=True)
    except AttributeError:  # paho-mqtt 1.x
        return mqtt.Client(client_id=client_id, clean_session=True)


class ChargingClient:
    def __init__(self, config, log=None):
        """Starts connecting to the broker in the background. Raises ValueError if the rover_id
        or topic_prefix cannot be used in an MQTT topic."""
        if not proto.valid_topic_level(config.rover_id):
            raise ValueError("rover_id %r cannot be used in an MQTT topic (empty, or contains / + #)"
                             % config.rover_id)
        if not config.topic_prefix or any(c in config.topic_prefix for c in "+#"):
            raise ValueError("topic_prefix %r is not usable" % config.topic_prefix)
        self._cfg = config
        self._log = log or (lambda text: None)
        self._request_topic = proto.request_topic(config.topic_prefix, config.rover_id)
        self._response_topic = proto.response_topic(config.topic_prefix, config.rover_id)

        # Random start (about 2^39 values): after a restart the ids differ from the old ones,
        # so a late answer to an old request cannot be taken for the answer to a new one.
        self._next_request_id = random.getrandbits(31) << 8

        self._cond = threading.Condition()   # guards _pending / _response
        self._pending = None                 # (request_id, kind) we are waiting for
        self._response = None                # its answer (proto.Response)

        self._connected = False
        self._closing = False
        self._mqtt = _new_paho_client(config.rover_id)
        if config.username:
            self._mqtt.username_pw_set(config.username, config.password)
        self._mqtt.reconnect_delay_set(min_delay=1, max_delay=10)
        self._mqtt.on_connect = self._on_connect
        self._mqtt.on_disconnect = self._on_disconnect
        self._mqtt.on_message = self._on_message
        # The connect happens in the network thread; a broker that is not there yet is retried.
        self._mqtt.connect_async(config.host, config.port, keepalive=config.keepalive_s)
        self._mqtt.loop_start()
    def close(self):
        self._closing = True
        self._mqtt.disconnect()
        self._mqtt.loop_stop()

    @property
    def broker_connected(self):
        return self._connected

    # ------------------------------------------------------------------ the four messages

    def request_slot(self, voltage, current, abort=None):
        """voltage [V] and current [A] as the station should set them."""
        return self._exchange(proto.CHARGE_REQUEST, abort, voltage=voltage, current=current)

    def report_connected(self, slot_id, abort=None):
        return self._exchange(proto.CONNECTED, abort, slot_id=slot_id)

    def send_complete(self, slot_id, abort=None):
        return self._exchange(proto.COMPLETE, abort, slot_id=slot_id)

    def confirm_undocked(self, slot_id, abort=None):
        return self._exchange(proto.UNDOCKED, abort, slot_id=slot_id)

    def cancel_charging(self, slot_id, abort=None):
        return self._exchange(proto.CANCEL, abort, slot_id=slot_id)

    # ------------------------------------------------------------------ exchange

    def _exchange(self, kind, abort, **fields):
        request_id = self._next_request_id
        self._next_request_id += 1

        try:
            payload = proto.encode_request(proto.Request(request_id, kind, self._cfg.rover_id, **fields))
        except ValueError as e:
            return Result(Outcome.COMM_ERROR, "invalid request: %s" % e)

        with self._cond:
            self._pending = (request_id, kind)
            self._response = None

        error = self._publish(payload)
        if error:
            self._stop_waiting()
            return Result(Outcome.COMM_ERROR, error)

        # ---- wait for the answer (the MQTT thread fills _response)
        deadline = time.monotonic() + self._cfg.response_timeout_s
        with self._cond:
            while self._response is None:
                if abort is not None and abort():
                    self._pending = None
                    return Result(Outcome.ABORTED, "aborted")
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    self._pending = None
                    return Result(Outcome.COMM_ERROR, "no answer of the station to '%s' within %.1f s"
                                  % (proto.KIND_NAMES[kind], self._cfg.response_timeout_s))
                self._cond.wait(min(0.05, remaining))
            answer = self._response
            self._response = None
            self._pending = None
        return self._map_answer(answer)

    def _stop_waiting(self):
        with self._cond:
            self._pending = None

    def _publish(self, payload):
        """Returns None on success, otherwise the error text."""
        # Checked here because paho would queue a QoS 1 message while disconnected and send it
        # after the reconnect; a request that the caller was told has failed must not go out
        # later. (The station answers repeated requests like the first one anyway.)
        if not self._connected:
            return "not connected to the MQTT broker %s:%d" % (self._cfg.host, self._cfg.port)
        info = self._mqtt.publish(self._request_topic, payload, qos=1, retain=False)
        if info.rc != mqtt.MQTT_ERR_SUCCESS:
            return "publish failed: " + mqtt.error_string(info.rc)
        return None

    @staticmethod
    def _map_answer(answer):
        if answer.status == proto.OK:
            return Result(Outcome.OK, "", slot_id=answer.slot_id, aruco_ids=answer.aruco_ids,
                          adapter_transforms=answer.adapter_transforms)
        if answer.status == proto.REJECTED:
            retry = answer.retry_after_s
            return Result(Outcome.REJECTED, answer.reason,
                          retry_after_s=retry if math.isfinite(retry) and retry > 0 else 0.0)
        return Result(Outcome.COMM_ERROR, "station reports an error: " + answer.reason)

    # ------------------------------------------------------------------ paho callbacks
    # They run in the network thread of paho. The extra arguments differ between paho 1.x and 2.x.

    def _on_connect(self, client, userdata, flags, reason_code, *extra):
        if _failed(reason_code):
            self._log("MQTT broker refused the connection: %s" % (reason_code,))
            return  # paho keeps retrying
        client.subscribe(self._response_topic, qos=1)
        # Set after the subscribe call: it is sent before anything published afterwards.
        self._connected = True
        self._log("connected to the MQTT broker %s:%d" % (self._cfg.host, self._cfg.port))

    def _on_disconnect(self, client, userdata, *args):
        self._connected = False
        if not self._closing:
            self._log("lost the connection to the MQTT broker, reconnecting")

    def _on_message(self, client, userdata, msg):
        if msg.topic != self._response_topic:
            return
        try:
            answer = proto.decode_response(bytes(msg.payload))
        except proto.ProtocolError as e:
            self._log("Error decoding response: %s" % e)
            return
        with self._cond:
            if self._pending != (answer.request_id, answer.kind):
                return  # late answer, a duplicate, or the answer to another kind of request
            self._response = answer
            self._cond.notify_all()
