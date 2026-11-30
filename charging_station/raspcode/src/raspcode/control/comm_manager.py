"""Communication of the charging station with the rovers over MQTT (WIFI_diagram.md).

CommManager is meant to be used inside a bigger program. It manages everything that has to do
with the communication: the connection to the MQTT broker (Mosquitto on this machine, it
reconnects by itself), decoding and encoding of the binary messages (drivers/comm_protocol.py),
answering, repeated deliveries and the status for the external PC. What the station *does* with
a message is decided by the class that owns the CommManager. It passes four callbacks:

    message of the rover          callback                                      returns
    Lade-Anfrage                  on_charge_request(rover_id, voltage, current) AdapterAssignment | Rejection
    Angedockt                     on_connected(rover_id, slot_id)               None | Rejection
    Ladevorgang beendet           on_complete(rover_id, slot_id)                None | Rejection
    Bestätigung, dass er weg ist  on_undocked(rover_id, slot_id)                None | Rejection
    Abbruch des Ladevorgangs      on_cancel(rover_id, slot_id)                  None | Rejection

The callbacks may be coroutines (preferred) or plain functions. The CommManager calls them one
at a time, in the order the messages arrive, and sends what they return as the answer:

    class AdapterManager:
        def __init__(self, cfg):
            self.comm = CommManager(CommConfig(**cfg["comm"]),
                                    on_charge_request=self.charge_request,
                                    on_connected=self.connected,
                                    on_complete=self.complete,
                                    on_cancel=self.cancel,
                                    on_undocked=self.undocked)

        async def charge_request(self, rover_id, voltage, current):
            slot = self.find_free_slot(voltage, current)
            if slot is None:
                return Rejection("no free slot", retry_after_s=30.0)          # "Keine Kapazität frei"
            self.comm.set_slot_status(slot.id, "reserved", rover_id)
            return AdapterAssignment(slot.id, slot.aruco_id, (0.0, 0.0, 0.35))  # slot, ArUco id, translation

    await adapter_manager.comm.start()      # ... and at the end:   await adapter_manager.comm.stop()

What a callback returns / raises:
  * the result described above: the rover gets "Bestätigung" / "ACK" (status OK);
  * Rejection(reason, retry_after_s): the two refusals of the diagram, "Keine Kapazität frei"
    (answer to the charge request) and "Connection nicht vorhanden" (answer to "Angedockt");
  * raise RequestError("text"): the request cannot be handled (unknown slot or session, wrong
    order, hardware problem). The rover gets status ERROR with the text;
  * any other exception is logged with its traceback, the rover gets ERROR "internal error".
A callback that needs longer than handler_timeout_s is given up (ERROR "did not answer in time")
so that one stuck callback cannot block the whole communication; it is cancelled, so it should
not leave half done work behind when it gets a CancelledError. The rover waits only
response_timeout_s (default 5 s) for an answer, so keep callbacks well below that.

voltage [V] and current [A] are the floats of the rover; 0 means "not specified". Values that are
negative, NaN or infinite are answered with ERROR without calling on_charge_request.

Status for the external PC (plain text, retained, see comm_protocol.py): set_slot_status() and
set_last_event() may be called at any time, also from other threads, also while the broker is
not reachable: the manager sends what changed and sends everything again after a reconnect.
Call set_slot_status() once for every slot at startup, otherwise there is no topic for it yet.
"""
from __future__ import annotations

import asyncio
import contextlib
import inspect
import logging
import math
from dataclasses import dataclass, field
from typing import Any, Awaitable, Callable, List, Optional, Union

import aiomqtt

from ..drivers import station_protocol as proto

log = logging.getLogger(__name__)

__all__ = ["CommConfig", "CommManager", "AdapterAssignment", "Rejection", "RequestError"]


# ---------------------------------------------------------------------- what is passed around

@dataclass
class CommConfig:
    """Settings; with a yaml section of the same names:  CommConfig(**config["comm"])"""
    host: str = "127.0.0.1"          # MQTT broker (Mosquitto), normally on this machine
    port: int = 1883
    username: str = ""               # empty = anonymous
    password: str = ""
    prefix: str = "charging"         # topic prefix, the rover has the same (parameter topic_prefix)
    keepalive_s: int = 10            # a dead Wi-Fi link is noticed after about 1.5 x this
    client_id: str = "charging_station"
    handler_timeout_s: float = 4.0   # a callback may take this long; 0 = no limit


@dataclass
class AdapterAssignment:
    """The answer to a charge request: "Bestätigung, Slot-Zuweisung, Dict(ArUco ID, Transformation
    zum Charging Adapter)"."""
    slot_id: int
    aruco_ids: list[int] = field(default_factory=list)
    adapter_transforms: list[tuple] = field(default_factory=list)          # x, y, z, qx, qy, qz, qw [m] to the charging adapter
   

    def __post_init__(self):
        self.slot_id = int(self.slot_id)
        self.aruco_ids = [int(aid) for aid in self.aruco_ids]
        self.adapter_transforms = [tuple(float(v) for v in t) for t in self.adapter_transforms]

        n = len(self.aruco_ids)
        if n == 0:
            raise ValueError("aruco_id must not be empty")
        if len(self.adapter_transforms) != n:
            raise ValueError("adapter_transforms must have the same length as aruco_id")
        
        for t in self.adapter_transforms:
            if len(t) != 7 or not all(math.isfinite(v) for v in t):
                raise ValueError("each transform needs 7 finite numbers (x, y, z, qx, qy, qz, qw)")

@dataclass
class Rejection:
    """A refusal as in the diagram. retry_after_s is a hint for the rover how long to wait."""
    reason: str
    retry_after_s: float = 0.0


class RequestError(Exception):
    """Raised by a callback: the request cannot be handled. The text goes to the rover."""

    def __init__(self, reason: str):
        super().__init__(reason)
        self.reason = reason


ChargeResult = Union[AdapterAssignment, Rejection]
SlotResult = Optional[Rejection]
OnChargeRequest = Callable[[str, float, float], Union[ChargeResult, Awaitable[ChargeResult]]]
OnSlotMessage = Callable[[str, int], Union[SlotResult, Awaitable[SlotResult]]]


# ---------------------------------------------------------------------- the manager

class CommManager:
    def __init__(self, config: CommConfig, on_charge_request: OnChargeRequest,
                 on_connected: OnSlotMessage, on_complete: OnSlotMessage, on_undocked: OnSlotMessage, on_cancel: OnSlotMessage):
        if not config.prefix or any(c in config.prefix for c in "+#"):
            raise ValueError("prefix %r cannot be used as an MQTT topic prefix" % (config.prefix,))
        self._cfg = config

        # The owner's code for every message of the rover.
        self._callbacks = {
            proto.CHARGE_REQUEST: on_charge_request,
            proto.CONNECTED: on_connected,
            proto.COMPLETE: on_complete,
            proto.UNDOCKED: on_undocked,
            proto.CANCEL: on_cancel,
        }
        for kind, callback in self._callbacks.items():
            if not callable(callback):
                raise TypeError("the callback for %s is not callable" % proto.KIND_NAMES[kind])

        # What the manager does for which message (one handler per message).
        self._handlers = {
            proto.CHARGE_REQUEST: self._handle_charge_request,   # "Lade-Anfrage"
            proto.CONNECTED: self._handle_connected,             # "Angedockt"
            proto.COMPLETE: self._handle_complete,               # "Ladevorgang beendet"
            proto.UNDOCKED: self._handle_undocked,               # "Bestätigung, dass er weg ist"
            proto.CANCEL: self._handle_cancel,                   # "Ladevorgang abgebrochen"
        }

        self._client = None             # the aiomqtt client while connected
        self._tasks = []
        self._loop = None               # the event loop of start()
        self._answers = {}              # rover_id -> (request_id, kind, answer payload) of its last request
        self._status = {}               # topic -> text for the external PC (what should be on the broker)
        self._published = {}            # topic -> text that is on the broker right now
        self._status_changed = asyncio.Event()

    @property
    def connected(self) -> bool:
        """True while there is a connection to the broker."""
        return self._client is not None

    # ------------------------------------------------------------------ start / stop

    async def start(self) -> None:
        """Starts the communication in the background (call it from the running event loop).
        A broker that is not reachable yet is no error: the manager keeps trying."""
        if self._tasks:
            return
        self._loop = asyncio.get_running_loop()
        self._tasks = [self._loop.create_task(self._run(), name="comm_manager.mqtt"),
                       #,self._loop.create_task(self._status_loop(), name="comm_manager.status")
                       ]
        for task in self._tasks: 
            task.add_done_callback(self._task_done)

    async def stop(self) -> None:
        """Stops the communication; the external PC sees "offline"."""
        tasks, self._tasks = self._tasks, []
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)

    @staticmethod
    def _task_done(task) -> None:
        if not task.cancelled() and task.exception() is not None:
            log.error("the communication task %s ended with an error", task.get_name(),
                      exc_info=task.exception())

    # ------------------------------------------------------------------ connection

    async def _run(self) -> None:
        cfg = self._cfg
        delay = 1.0
        while True:
            try:
                async with self._new_client() as client:
                    try:
                        await client.subscribe(proto.request_topic_filter(cfg.prefix), qos=1)
                        self._client = client
                        delay = 1.0
                        log.info("connected to the MQTT broker %s:%d", cfg.host, cfg.port)
                        #await self._publish(proto.online_topic(cfg.prefix), "online", retain=True)
                        #await self._publish_status(force=True)   # the broker may have lost its retained messages
                        async for message in client.messages:
                            topic = message.topic
                            topic = str(getattr(topic, "value", topic))
                            payload = message.payload
                            payload = bytes(payload) if isinstance(payload, (bytes, bytearray)) \
                                else str(payload if payload is not None else "").encode("utf-8")
                            try:
                                await self._on_message(topic, payload)
                            except Exception:   # a bug must not break the connection
                                log.exception("error while handling a message on %s", topic)
                    except asyncio.CancelledError:
                        await self._say_goodbye(client)
                        raise
                    finally:
                        self._client = None
            except aiomqtt.MqttError as e:
                log.warning("no connection to the MQTT broker (%s), trying again in %g s", e, delay)
            await asyncio.sleep(delay)
            delay = min(delay * 2, 10.0)

    def _new_client(self):
        cfg = self._cfg
        # If the program dies, the broker publishes "offline" for the external PC.
        will = aiomqtt.Will(proto.online_topic(cfg.prefix), "offline", qos=1, retain=True)
        return aiomqtt.Client(cfg.host, cfg.port, username=cfg.username or None,
                              password=cfg.password or None, identifier=cfg.client_id or None,
                              keepalive=cfg.keepalive_s, will=will)

    async def _say_goodbye(self, client) -> None:
        # A clean disconnect does not trigger the last will, so say "offline" ourselves.
        try:
            await asyncio.wait_for(client.publish(proto.online_topic(self._cfg.prefix), "offline",
                                                  qos=1, retain=True), 2.0)
        except (aiomqtt.MqttError, asyncio.TimeoutError):
            pass   # not reachable: the broker publishes the last will itself

    async def _publish(self, topic, payload, retain=False) -> bool:
        """True if the broker has the message; False if there is no connection or sending failed.
        Nothing is queued."""
        client = self._client
        if client is None:
            return False
        try:
            await client.publish(topic, payload, qos=1, retain=retain, timeout=5.0)
        except (aiomqtt.MqttError, asyncio.TimeoutError) as e:
            log.warning("could not send to %s: %s", topic, e)
            return False
        return True

    # ------------------------------------------------------------------ messages of the rovers

    async def _on_message(self, topic: str, payload: bytes) -> None:
        rover_id = proto.rover_id_from_request_topic(self._cfg.prefix, topic)
        if rover_id is None:
            return
        try:
            request = proto.decode_request(payload)
        except proto.ProtocolError as e:
            if e.request_id is None:
                log.warning("ignored a request of %s: %s", rover_id, e)   # nobody to answer
                return
            log.warning("invalid request of %s: %s", rover_id, e)
            await self._send(rover_id, self._encode(proto.Response(
                e.request_id, e.kind, proto.ERROR, reason=str(e))))
            return

        # MQTT QoS 1 can deliver a message twice. Then the answer is sent again, the callback
        # is not called a second time.
        last = self._answers.get(rover_id)
        if last is not None and last[:2] == (request.request_id, request.kind):
            log.info("%s: request %d delivered again, answering again", rover_id, request.request_id)
            await self._send(rover_id, last[2])
            return

        response = await self._handle(rover_id, request)
        answer = self._encode(response)
        self._remember(rover_id, request, answer)
        log.info("%s: %s -> %s%s", rover_id, proto.KIND_NAMES[request.kind],
                 proto.STATUS_NAMES[response.status],
                 " (%s)" % response.reason if response.reason else "")
        await self._send(rover_id, answer)

    async def _handle(self, rover_id: str, request: proto.Request) -> proto.Response:
        try:
            return await self._handlers[request.kind](rover_id, request)
        except RequestError as e:
            return self._error(request, e.reason)
        except asyncio.TimeoutError:
            log.error("%s: the callback for %s took longer than %g s", rover_id,
                      proto.KIND_NAMES[request.kind], self._cfg.handler_timeout_s)
            return self._error(request, "the station did not answer in time")
        except Exception:
            log.exception("%s: error in the callback for %s", rover_id, proto.KIND_NAMES[request.kind])
            return self._error(request, "internal error of the station")

    async def _call(self, callback: Callable[..., Any], *args: Any) -> Any:
        result = callback(*args)
        if inspect.isawaitable(result):
            result = await asyncio.wait_for(result, self._cfg.handler_timeout_s or None)
        return result

    # "Lade-Anfrage (Rover-ID, Spannung, Stromstärke)" -> Slot-Zuweisung, ArUco ID, Transformation / Ablehnung
    async def _handle_charge_request(self, rover_id, request):
        if not (proto.is_finite_non_negative(request.voltage) and proto.is_finite_non_negative(request.current)):
            raise RequestError("voltage and current must be numbers >= 0")
        result = await self._call(self._callbacks[request.kind], rover_id, request.voltage, request.current)
        if isinstance(result, Rejection):
            return self._rejected(request, result)
        if isinstance(result, AdapterAssignment):
            return proto.Response(request.request_id, request.kind, proto.OK,
                                  slot_id=result.slot_id, aruco_ids=result.aruco_ids,
                                  adapter_transforms=result.adapter_transforms)
        raise TypeError("on_charge_request returned %r, expected AdapterAssignment or Rejection" % (result,))

    # "Angedockt" -> Bestätigung / Reject
    async def _handle_connected(self, rover_id, request):
        return self._plain_answer(request, await self._call(self._callbacks[request.kind], rover_id, request.slot_id))

    # "Ladevorgang beendet (Complete)"
    async def _handle_complete(self, rover_id, request):
        return self._plain_answer(request, await self._call(self._callbacks[request.kind], rover_id, request.slot_id))

    # "Bestätigung, dass er weg ist" -> ACK
    async def _handle_undocked(self, rover_id, request):
        return self._plain_answer(request, await self._call(self._callbacks[request.kind], rover_id, request.slot_id))

    async def _handle_cancel(self, rover_id, request):
        return self._plain_answer(request, await self._call(self._callbacks[request.kind], rover_id, request.slot_id))

    def _plain_answer(self, request, result):
        if isinstance(result, Rejection):
            return self._rejected(request, result)
        if result is None or result is True:
            return proto.Response(request.request_id, request.kind, proto.OK)
        raise TypeError("the callback for %s returned %r, expected None or Rejection"
                        % (proto.KIND_NAMES[request.kind], result))

    @staticmethod
    def _rejected(request, rejection):
        return proto.Response(request.request_id, request.kind, proto.REJECTED,
                              reason=rejection.reason, retry_after_s=rejection.retry_after_s)

    @staticmethod
    def _error(request, reason):
        return proto.Response(request.request_id, request.kind, proto.ERROR, reason=reason)

    @staticmethod
    def _encode(response: proto.Response) -> bytes:
        try:
            return proto.encode_response(response)
        except (ValueError, TypeError) as e:
            log.error("cannot encode the answer %r: %s", response, e)
            return proto.encode_response(proto.Response(
                response.request_id, response.kind, proto.ERROR, reason="internal error of the station"))

    def _remember(self, rover_id, request, answer) -> None:
        self._answers.pop(rover_id, None)
        self._answers[rover_id] = (request.request_id, request.kind, answer)
        if len(self._answers) > 1000:                       # rover ids come from the topic: keep it bounded
            del self._answers[next(iter(self._answers))]

    async def _send(self, rover_id: str, answer: bytes) -> None:
        if not await self._publish(proto.response_topic(self._cfg.prefix, rover_id), answer):
            log.warning("the answer to %s could not be sent, the rover will ask again", rover_id)

    # ------------------------------------------------------------------ status for the external PC

    
    #def set_slot_status(self, slot_id: int, state: str, rover_id: Optional[str] = None) -> None:
    #    """State of a slot ("free", "reserved", "charging", "completed", or your own word) and the
    #    rover that uses it (None = nobody). Published as plain text, retained."""
    #    prefix = self._cfg.prefix
    #    self._status[proto.slot_state_topic(prefix, slot_id)] = str(state)
    #    self._status[proto.slot_rover_topic(prefix, slot_id)] = rover_id or "none"
    #    self._notify_status()
#
    #def set_last_event(self, text: str) -> None:
    #    """The last thing that happened, as text for the external PC."""
    #    self._status[proto.last_event_topic(self._cfg.prefix)] = text or "none"
    #    self._notify_status()
#
    #def _notify_status(self) -> None:
    #    loop = self._loop
    #    if loop is None:
    #        return   # not started: start() publishes everything
    #    try:
    #        same_thread = asyncio.get_running_loop() is loop
    #    except RuntimeError:
    #        same_thread = False
    #    if same_thread:
    #        self._status_changed.set()
    #    else:
    #        loop.call_soon_threadsafe(self._status_changed.set)
#
    #async def _status_loop(self) -> None:
    #    while True:
    #        await self._status_changed.wait()
    #        self._status_changed.clear()
    #        if not await self._publish_status() and self.connected:
    #            await asyncio.sleep(1.0)          # sending failed although connected: try again
    #            self._status_changed.set()
#
    #async def _publish_status(self, force: bool = False) -> bool:
    #    """Sends what changed (everything with force=True). False if something could not be sent."""
    #    if force:
    #        self._published.clear()
    #    ok = True
    #    for topic, text in list(self._status.items()):
    #        if self._published.get(topic) != text:
    #            if await self._publish(topic, text, retain=True):
    #                self._published[topic] = text
    #            else:
    #                ok = False
    #    return ok
#