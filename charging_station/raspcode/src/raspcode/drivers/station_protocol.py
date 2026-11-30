"""MQTT interface between rover and charging station (WIFI_diagram.md), without JSON.

THIS FILE EXISTS TWICE and the two copies must stay identical:
  station/charging_station/protocol.py                          (station, no ROS)
  src/rover_charging_comm/rover_charging_comm/station_protocol.py  (rover)

The broker (Mosquitto) runs on the charging station; the station program connects to it as a
normal client. The rover is always the one that asks, the station answers.

Topics ("charging" is the topic prefix, <rover_id> the id of the rover):

  charging/rover/<rover_id>/request        rover   -> station   QoS 1   binary, see below
  charging/rover/<rover_id>/response       station -> rover     QoS 1   binary, see below
  charging/station/online                  station -> everyone  QoS 1   retained text "online" / "offline"
                                           ("offline" is the last will of the station)
  charging/station/last_event              station -> everyone  QoS 1   retained text
  charging/station/slot/<n>/state          station -> everyone  QoS 1   retained text:
                                           "free", "reserved", "charging" or "completed"
  charging/station/slot/<n>/rover_id       station -> everyone  QoS 1   retained text: the rover id
                                           of the slot, or "none"

The last four are for the external PC: plain text, one value per topic, no parsing needed.
The station subscribes to charging/rover/+/request.

Payloads of request and response (big endian; i32 = signed 32 bit, f64 =
double, u8/u16/u64 = unsigned 8/16/64 bit):

  request (rover -> station):   version u8 | kind u8 | request_id u64 | rover_id_len u16 | rover_id (UTF-8) | body
    kind CHARGE_REQUEST (1)  "Lade-Anfrage"          body: voltage f64 [V] | current f64 [A]
                                                      (0 = not specified)
    kind CONNECTED (2)       "Angedockt"             body: slot_id i32
    kind COMPLETE (3)        "Ladevorgang beendet"   body: slot_id i32
    kind UNDOCKED (4)        "Bestätigung, dass er weg ist"   body: slot_id i32

  response (station -> rover):  version u8 | kind u8 | status u8 | request_id u64 | body
    kind and request_id are copied from the request it answers.
    status OK (0)        "Bestätigung" / "ACK"
        kind CHARGE_REQUEST:  body: slot_id i32 | count u16 |
                                    count * (aruco_id i32 | translation x, y, z f64 | rotation x, y, z, w f64)
                                    (transformation to the charging adapter)
        other kinds:          no body
    status REJECTED (1)  "Ablehnung" / "Reject"
        body: retry_after_s f32 | reason (UTF-8 text, the rest of the payload)
        to CHARGE_REQUEST = "Keine Kapazität frei" (the rover gives up / drives on),
        to CONNECTED      = "Connection nicht vorhanden" (the rover docks again).
    status ERROR (2)     the request could not be handled (unknown slot / session, wrong order,
        malformed, hardware problem; "rejected" is only for the two refusals of the diagram)
        body: reason (UTF-8 text, the rest of the payload)

The station answers a repeated request (same kind, same slot_id) like the first one, so the
rover can simply send it again when an answer got lost. A message with another version or a
wrong length is ignored (or answered with ERROR, if request_id and kind could be read).
"""
from dataclasses import dataclass, field
import math
import struct

VERSION = 1

# request kinds
CHARGE_REQUEST = 1
CONNECTED = 2
COMPLETE = 3
UNDOCKED = 4
CANCEL = 5
KIND_NAMES = {
    CHARGE_REQUEST: "charge_request",
    CONNECTED: "connected",
    COMPLETE: "complete",
    UNDOCKED: "undocked",
    CANCEL: "cancel",
}
_SLOT_KINDS = (CONNECTED, COMPLETE, UNDOCKED, CANCEL)

# response status
OK = 0
REJECTED = 1
ERROR = 2
STATUS_NAMES = {OK: "ok", REJECTED: "rejected", ERROR: "error"}

_REQUEST_HEADER = struct.Struct(">BBQ")
_RESPONSE_HEADER = struct.Struct(">BBBQ")
_LEN_U16 = struct.Struct(">H")
_CHARGE_BODY = struct.Struct(">dd")
_SLOT_BODY = struct.Struct(">i")
_ACCEPT_PREFIX = struct.Struct(">iH")
_ACCEPT_ITEM = struct.Struct(">i7d")
_REJECT_BODY = struct.Struct(">f")

IDENTITY_TRANSFORM = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)  # x, y, z, qx, qy, qz, qw


class ProtocolError(ValueError):
    """A payload that cannot be decoded. request_id / kind are set if the header could be read."""

    def __init__(self, message, request_id=None, kind=None):
        super().__init__(message)
        self.request_id = request_id
        self.kind = kind


@dataclass
class Request:
    request_id: int
    kind: int
    rover_id: str = ""
    voltage: float = 0.0       # CHARGE_REQUEST
    current: float = 0.0       # CHARGE_REQUEST
    slot_id: int = -1          # CONNECTED, COMPLETE, UNDOCKED


@dataclass
class Response:
    request_id: int
    kind: int
    status: int
    slot_id: int = -1                                            # OK to CHARGE_REQUEST
    aruco_ids: list[int] = field(default_factory=list)           # OK to CHARGE_REQUEST
    adapter_transforms: list[tuple] = field(default_factory=list)  # OK to CHARGE_REQUEST: list of (x, y, z, qx, qy, qz, qw)
    retry_after_s: float = 0.0                                   # REJECTED
    reason: str = ""                                             # REJECTED, ERROR


# ---------------------------------------------------------------------- request

def encode_request(request):
    rover_bytes = request.rover_id.encode("utf-8")
    try:
        head = _REQUEST_HEADER.pack(VERSION, request.kind, request.request_id)
        rover_part = _LEN_U16.pack(len(rover_bytes)) + rover_bytes
        if request.kind == CHARGE_REQUEST:
            return head + rover_part + _CHARGE_BODY.pack(request.voltage, request.current)
        if request.kind in _SLOT_KINDS:
            return head + rover_part + _SLOT_BODY.pack(request.slot_id)
    except struct.error as e:
        raise ValueError("value out of range: %s" % e) from e
    raise ValueError("unknown request kind %r" % (request.kind,))


def decode_request(payload):
    if len(payload) < _REQUEST_HEADER.size:
        raise ProtocolError("request too short (%d bytes)" % len(payload))
    version, kind, request_id = _REQUEST_HEADER.unpack_from(payload)
    if version != VERSION:
        raise ProtocolError("unsupported protocol version %d" % version)

    pos = _REQUEST_HEADER.size
    if len(payload) < pos + _LEN_U16.size:
        raise ProtocolError("request missing rover_id length", request_id, kind)
    rover_len = _LEN_U16.unpack_from(payload, pos)[0]
    pos += _LEN_U16.size

    if len(payload) < pos + rover_len:
        raise ProtocolError("request truncated in rover_id", request_id, kind)
    try:
        rover_id = payload[pos:pos + rover_len].decode("utf-8")
    except UnicodeDecodeError as e:
        raise ProtocolError("invalid utf-8 in rover_id: %s" % e, request_id, kind) from e
    pos += rover_len

    body = payload[pos:]
    if kind not in KIND_NAMES:
        raise ProtocolError("unknown request kind %d" % kind, request_id, kind)

    def check(layout):
        if len(body) != layout.size:
            raise ProtocolError("%s request has %d body bytes, expected %d"
                                % (KIND_NAMES[kind], len(body), layout.size), request_id, kind)

    if kind == CHARGE_REQUEST:
        check(_CHARGE_BODY)
        voltage, current = _CHARGE_BODY.unpack(body)
        return Request(request_id, kind, rover_id=rover_id, voltage=voltage, current=current)
    if kind in _SLOT_KINDS:
        check(_SLOT_BODY)
        return Request(request_id, kind, rover_id=rover_id, slot_id=_SLOT_BODY.unpack(body)[0])
    raise ProtocolError("unknown request kind %d" % kind, request_id, kind)


# ---------------------------------------------------------------------- response

def encode_response(response):
    head = _RESPONSE_HEADER.pack(VERSION, response.kind, response.status, response.request_id)
    text = response.reason.encode("utf-8")
    try:
        if response.status == OK:
            if response.kind == CHARGE_REQUEST:
                if len(response.aruco_ids) != len(response.adapter_transforms):
                    raise ValueError("aruco_ids and adapter_transforms must have the same length")
                count = len(response.aruco_ids)
                out = bytearray(head)
                out += _ACCEPT_PREFIX.pack(response.slot_id, count)
                for aruco_id, transform in zip(response.aruco_ids, response.adapter_transforms):
                    if len(transform) != 7:
                        raise ValueError("transform must have 7 elements (x, y, z, qx, qy, qz, qw)")
                    out += _ACCEPT_ITEM.pack(aruco_id, *transform)
                return bytes(out)
            return head
        if response.status == REJECTED:
            return head + _REJECT_BODY.pack(response.retry_after_s) + text
        if response.status == ERROR:
            return head + text
    except struct.error as e:
        raise ValueError("value out of range: %s" % e) from e
    raise ValueError("unknown response status %r" % (response.status,))


def decode_response(payload):
    if len(payload) < _RESPONSE_HEADER.size:
        raise ProtocolError("response too short (%d bytes)" % len(payload))
    version, kind, status, request_id = _RESPONSE_HEADER.unpack_from(payload)
    if version != VERSION:
        raise ProtocolError("unsupported protocol version %d" % version)
    body = payload[_RESPONSE_HEADER.size:]

    if status == OK:
        if kind == CHARGE_REQUEST:
            if len(body) < _ACCEPT_PREFIX.size:
                raise ProtocolError("accept body too short (%d bytes)" % len(body), request_id, kind)
            slot_id, count = _ACCEPT_PREFIX.unpack_from(body)
            expected_len = _ACCEPT_PREFIX.size + count * _ACCEPT_ITEM.size
            if len(body) != expected_len:
                raise ProtocolError("accept body has %d bytes, expected %d"
                                    % (len(body), expected_len), request_id, kind)
            aruco_ids = []
            adapter_transforms = []
            offset = _ACCEPT_PREFIX.size
            for _ in range(count):
                aruco_id, *transform = _ACCEPT_ITEM.unpack_from(body, offset)
                aruco_ids.append(aruco_id)
                adapter_transforms.append(tuple(transform))
                offset += _ACCEPT_ITEM.size
            return Response(request_id, kind, status, slot_id=slot_id,
                            aruco_ids=aruco_ids, adapter_transforms=adapter_transforms)
        if body:
            raise ProtocolError("ok response with an unexpected body", request_id, kind)
        return Response(request_id, kind, status)
    if status == REJECTED:
        if len(body) < _REJECT_BODY.size:
            raise ProtocolError("rejected response too short", request_id, kind)
        retry_after_s = _REJECT_BODY.unpack_from(body)[0]
        reason = body[_REJECT_BODY.size:].decode("utf-8", "replace")
        return Response(request_id, kind, status, retry_after_s=retry_after_s, reason=reason)
    if status == ERROR:
        return Response(request_id, kind, status, reason=body.decode("utf-8", "replace"))
    raise ProtocolError("unknown response status %d" % status, request_id, kind)


# ---------------------------------------------------------------------- topics

def valid_topic_level(text):
    """A rover id is one MQTT topic level: not empty, no '/', '+', '#' and no control chars."""
    return bool(text) and not any(c in "/+#" or ord(c) < 0x20 for c in text)


def request_topic(prefix, rover_id):
    return "%s/rover/%s/request" % (prefix, rover_id)


def response_topic(prefix, rover_id):
    return "%s/rover/%s/response" % (prefix, rover_id)


def request_topic_filter(prefix):
    return "%s/rover/+/request" % prefix


def rover_id_from_request_topic(prefix, topic):
    """The rover id of a request topic, or None if it is not one."""
    head, tail = prefix + "/rover/", "/request"
    if not (topic.startswith(head) and topic.endswith(tail)):
        return None
    rover_id = topic[len(head):-len(tail)]
    return rover_id if rover_id and "/" not in rover_id else None


def online_topic(prefix):
    return "%s/station/online" % prefix


def last_event_topic(prefix):
    return "%s/station/last_event" % prefix


def slot_state_topic(prefix, slot_id):
    return "%s/station/slot/%d/state" % (prefix, slot_id)


def slot_rover_topic(prefix, slot_id):
    return "%s/station/slot/%d/rover_id" % (prefix, slot_id)


def station_topic_filter(prefix):
    """Everything the station publishes for the external PC."""
    return "%s/station/#" % prefix


def is_finite_non_negative(value):
    return isinstance(value, (int, float)) and math.isfinite(value) and value >= 0