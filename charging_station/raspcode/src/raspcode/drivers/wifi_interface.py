"""MQTT WiFi communication interface for the charging station (WIFI_diagram.md).

Implements ``CommInterface`` over MQTT (Mosquitto broker via ``aiomqtt``) using the binary
request/response codec in ``raspcode.drivers.station_protocol`` and integrating the broker
reconnection, QoS 1 deduplication, handler timeout, and retained status-topic logic from
``comm_manager2.py`` directly into the station's ``CommManager`` / ``ProtocolHandler`` architecture.
"""

from __future__ import annotations

import asyncio
import importlib
import inspect
import logging
import math
import sys
from dataclasses import dataclass, field
from typing import Any, Awaitable, Dict, Optional, Tuple

from raspcode.control.adapter_manager import RequestedValues
from raspcode.drivers import station_protocol as proto
from raspcode.drivers.comm_interface import CommInterface, ProtocolHandler, SlotPhase

logger = logging.getLogger(__name__)

__all__ = ["WifiInterface", "AdapterAssignment", "Rejection", "RequestError"]

_ERROR_REASONS = frozenset(
    {
        "adapter_fault",
        "station_fault",
        "invalid_target_values",
        "port_enable_failed",
        "throttle_failed",
        "station_shutdown",
    }
)

_PHASE_TO_STATUS: Dict[SlotPhase, str] = {
    SlotPhase.UNDOCKED: "free",
    SlotPhase.RESERVED: "reserved",
    SlotPhase.CHARGING: "charging",
    SlotPhase.COMPLETE: "completed",
}


def _get_aiomqtt() -> Any:
    mod = sys.modules.get("aiomqtt")
    if mod is not None:
        return mod
    try:
        return importlib.import_module("aiomqtt")
    except ImportError as exc:
        raise RuntimeError(
            "aiomqtt is required for WifiInterface MQTT communication; install it with 'pip install aiomqtt'"
        ) from exc


# ---------------------------------------------------------------------- Protocol value types


@dataclass
class AdapterAssignment:
    """Slot assignment returned to the rover on an accepted CHARGE_REQUEST."""

    slot_id: int
    aruco_ids: list[int] = field(default_factory=list)
    adapter_transforms: list[Tuple[float, ...]] = field(default_factory=list)

    def __post_init__(self) -> None:
        self.slot_id = int(self.slot_id)
        self.aruco_ids = [int(aid) for aid in self.aruco_ids]
        self.adapter_transforms = [tuple(float(v) for v in t) for t in self.adapter_transforms]

        n = len(self.aruco_ids)
        if n == 0:
            raise ValueError("aruco_ids must not be empty")
        if len(self.adapter_transforms) != n:
            raise ValueError("adapter_transforms must have the same length as aruco_ids")

        for t in self.adapter_transforms:
            if len(t) != 7 or not all(math.isfinite(v) for v in t):
                raise ValueError("each transform needs 7 finite numbers (x, y, z, qx, qy, qz, qw)")


@dataclass
class Rejection:
    """Protocol refusal ('Keine Kapazität frei' or 'Connection nicht vorhanden')."""

    reason: str
    retry_after_s: float = 0.0


class RequestError(Exception):
    """Protocol/session error returned to the rover with status ERROR."""

    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = reason


@dataclass
class _PendingExchange:
    """Captures outbound CommInterface calls triggered while handling one MQTT request."""

    rover_id: str
    request: proto.Request
    assignment: Optional[AdapterAssignment] = None
    rejection: Optional[Rejection] = None
    error_reason: Optional[str] = None
    acknowledged: bool = False


# ---------------------------------------------------------------------- WifiInterface


class WifiInterface(CommInterface):
    """Implements ``CommInterface`` over MQTT using ``aiomqtt`` and ``station_protocol``."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 1883,
        username: str = "",
        password: str = "",
        prefix: str = "charging",
        keepalive_s: int = 10,
        client_id: str = "charging_station",
        handler_timeout_s: float = 4.0,
        connect_retry_after_s: float = 5.0,
        default_cutoff_a: Optional[float] = None,
        publish_status: bool = True,
    ) -> None:
        super().__init__()
        if not prefix or any(c in prefix for c in "+#") or prefix.endswith("/"):
            raise ValueError(f"prefix {prefix!r} cannot be used as an MQTT topic prefix")

        self._host = host
        self._port = int(port)
        self._username = username
        self._password = password
        self._prefix = prefix
        self._keepalive_s = int(keepalive_s)
        self._client_id = client_id
        self._handler_timeout_s = float(handler_timeout_s)
        self._connect_retry_after_s = float(connect_retry_after_s)
        self._default_cutoff_a = default_cutoff_a
        self._publish_status = bool(publish_status)

        self._handler: Optional[ProtocolHandler] = None
        self._client: Any = None
        self._tasks: list[asyncio.Task[None]] = []
        self._loop: Optional[asyncio.AbstractEventLoop] = None

        self._request_lock = asyncio.Lock()
        self._active_exchange: Optional[_PendingExchange] = None
        self._answers: Dict[str, Tuple[int, int, bytes]] = {}  # rover_id -> (request_id, kind, encoded_response)

        self._status: Dict[str, str] = {}
        self._published: Dict[str, str] = {}
        self._status_changed = asyncio.Event()

        self._handlers = {
            proto.CHARGE_REQUEST: self._handle_charge_request,
            proto.CONNECTED: self._handle_connected,
            proto.COMPLETE: self._handle_complete,
            proto.UNDOCKED: self._handle_undocked,
            proto.CANCEL: self._handle_cancel,
        }

    # ------------------------------------------------------------------ Properties

    @property
    def name(self) -> str:
        return "wifi"

    @property
    def host(self) -> str:
        return self._host

    @property
    def port(self) -> int:
        return self._port

    @property
    def prefix(self) -> str:
        return self._prefix

    @property
    def connected(self) -> bool:
        """True while connected to the MQTT broker."""
        return self._client is not None

    def set_adapter_states(self, adapter_states: Dict[int, SlotPhase]) -> None:
        super().set_adapter_states(adapter_states)
        for slot_id, phase in adapter_states.items():
            self.set_slot_status(slot_id, _PHASE_TO_STATUS.get(phase, "free"), None)

    # ------------------------------------------------------------------ Lifecycle

    async def start(self, handler: ProtocolHandler) -> None:
        self._handler = handler
        if self._tasks:
            return
        self._loop = asyncio.get_running_loop()
        self._tasks = [self._loop.create_task(self._run(), name="wifi_interface.mqtt")]
        if self._publish_status:
            self._tasks.append(self._loop.create_task(self._status_loop(), name="wifi_interface.status"))
        for task in self._tasks:
            task.add_done_callback(self._task_done)
        logger.info(
            "WifiInterface started (MQTT broker=%s:%d, prefix=%r, client_id=%r)",
            self._host,
            self._port,
            self._prefix,
            self._client_id,
        )

    async def stop(self) -> None:
        tasks, self._tasks = self._tasks, []
        for task in tasks:
            task.cancel()
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)
        self._client = None
        logger.info("WifiInterface stopped.")

    @staticmethod
    def _task_done(task: asyncio.Task[Any]) -> None:
        if not task.cancelled() and task.exception() is not None:
            logger.error(
                "Background task %s terminated with an error",
                task.get_name(),
                exc_info=task.exception(),
            )

    # ------------------------------------------------------------------ MQTT Broker Loop

    async def _run(self) -> None:
        mqtt = _get_aiomqtt()
        delay = 1.0
        while True:
            try:
                async with self._new_client(mqtt) as client:
                    try:
                        await client.subscribe(proto.request_topic_filter(self._prefix), qos=1)
                        self._client = client
                        delay = 1.0
                        logger.info("[WiFi] Connected to MQTT broker %s:%d", self._host, self._port)
                        if self._publish_status:
                            await self._publish(proto.online_topic(self._prefix), "online", retain=True)
                            await self._publish_status_topics(force=True)
                        async for message in client.messages:
                            topic = str(getattr(message.topic, "value", message.topic))
                            raw_payload = message.payload
                            payload = (
                                bytes(raw_payload)
                                if isinstance(raw_payload, (bytes, bytearray))
                                else str(raw_payload if raw_payload is not None else "").encode("utf-8")
                            )
                            try:
                                await self._on_message(topic, payload)
                            except asyncio.CancelledError:
                                raise
                            except Exception:
                                logger.exception("[WiFi] Unexpected error handling message on %s", topic)
                    except asyncio.CancelledError:
                        await self._say_goodbye(mqtt, client)
                        raise
                    finally:
                        self._client = None
            except asyncio.CancelledError:
                raise
            except mqtt.MqttError as exc:
                logger.warning(
                    "[WiFi] No connection to MQTT broker %s:%d (%s); retrying in %g s",
                    self._host,
                    self._port,
                    exc,
                    delay,
                )
            await asyncio.sleep(delay)
            delay = min(delay * 2.0, 10.0)

    def _new_client(self, mqtt: Any) -> Any:
        will = mqtt.Will(proto.online_topic(self._prefix), "offline", qos=1, retain=True)
        return mqtt.Client(
            self._host,
            self._port,
            username=self._username or None,
            password=self._password or None,
            identifier=self._client_id or None,
            keepalive=self._keepalive_s,
            will=will,
        )

    async def _say_goodbye(self, mqtt: Any, client: Any) -> None:
        try:
            await asyncio.wait_for(
                client.publish(proto.online_topic(self._prefix), "offline", qos=1, retain=True),
                2.0,
            )
        except (mqtt.MqttError, asyncio.TimeoutError, Exception):
            pass

    async def _publish(self, topic: str, payload: bytes | str, retain: bool = False) -> bool:
        client = self._client
        if client is None:
            return False
        mqtt = _get_aiomqtt()
        try:
            await client.publish(topic, payload, qos=1, retain=retain, timeout=5.0)
            return True
        except (mqtt.MqttError, asyncio.TimeoutError) as exc:
            logger.warning("[WiFi] Could not publish to %s: %s", topic, exc)
            return False

    # ------------------------------------------------------------------ Inbound Message Handling

    async def _on_message(self, topic: str, payload: bytes) -> None:
        rover_id = proto.rover_id_from_request_topic(self._prefix, topic)
        if rover_id is None:
            return
        try:
            request = proto.decode_request(payload)
        except proto.ProtocolError as exc:
            if exc.request_id is None:
                logger.warning("[WiFi] Ignored undecodable request from %s: %s", rover_id, exc)
                return
            logger.warning("[WiFi] Invalid request from %s: %s", rover_id, exc)
            await self._send(
                rover_id,
                self._encode(proto.Response(exc.request_id, exc.kind, proto.ERROR, reason=str(exc))),
            )
            return

        if request.rover_id and request.rover_id != rover_id:
            logger.warning(
                "[WiFi] Topic rover_id %r differs from payload rover_id %r; using topic rover_id",
                rover_id,
                request.rover_id,
            )

        # QoS 1 duplicate delivery check: resend cached answer without re-running hardware actions
        last = self._answers.get(rover_id)
        if last is not None and last[:2] == (request.request_id, request.kind):
            logger.info("[WiFi] %s: request %d delivered again, resending cached answer", rover_id, request.request_id)
            await self._send(rover_id, last[2])
            return

        response = await self.handle_request(rover_id, request)
        answer = self._encode(response)
        self._remember(rover_id, request, answer)
        logger.info(
            "[WiFi] %s: %s -> %s%s",
            rover_id,
            proto.KIND_NAMES[request.kind],
            proto.STATUS_NAMES[response.status],
            f" ({response.reason})" if response.reason else "",
        )
        await self._send(rover_id, answer)

    async def handle_request(self, rover_id: str, request: proto.Request) -> proto.Response:
        """Process one decoded ``proto.Request`` through ``ProtocolHandler`` and return its ``proto.Response``."""
        if self._handler is None:
            return self._error(request, "station protocol handler not started")

        async with self._request_lock:
            exchange = _PendingExchange(rover_id=rover_id, request=request)
            self._active_exchange = exchange
            try:
                handler_fn = self._handlers.get(request.kind)
                if handler_fn is None:
                    raise RequestError(f"unsupported request kind {request.kind}")
                return await handler_fn(rover_id, request, exchange)
            except RequestError as exc:
                return self._error(request, exc.reason)
            except asyncio.TimeoutError:
                logger.error(
                    "[WiFi] %s: handler for %s exceeded timeout (%g s)",
                    rover_id,
                    proto.KIND_NAMES.get(request.kind, str(request.kind)),
                    self._handler_timeout_s,
                )
                return self._error(request, "the station did not answer in time")
            except Exception:
                logger.exception(
                    "[WiFi] %s: unhandled error in handler for %s",
                    rover_id,
                    proto.KIND_NAMES.get(request.kind, str(request.kind)),
                )
                return self._error(request, "internal error of the station")
            finally:
                self._active_exchange = None

    async def _call_handler(self, coro_or_val: Any) -> Any:
        if inspect.isawaitable(coro_or_val):
            timeout = self._handler_timeout_s if self._handler_timeout_s > 0 else None
            return await asyncio.wait_for(coro_or_val, timeout=timeout)
        return coro_or_val

    def _validate_slot_known(self, slot_id: Optional[int]) -> None:
        if slot_id is not None and self.adapter_states and slot_id not in self.adapter_states:
            raise RequestError(f"unknown slot {slot_id}")

    async def _handle_charge_request(
        self, rover_id: str, request: proto.Request, exchange: _PendingExchange
    ) -> proto.Response:
        if not (proto.is_finite_non_negative(request.voltage) and proto.is_finite_non_negative(request.current)):
            raise RequestError("voltage and current must be numbers >= 0")
        if request.voltage <= 0 or request.current <= 0:
            raise RequestError("voltage and current must be > 0")

        assert self._handler is not None
        values = RequestedValues(
            robot_id=rover_id,
            tag_id=0,
            voltage_v=float(request.voltage),
            current_a=float(request.current),
            cutoff_a=float(self._default_cutoff_a or 0.0),
            battery_type=0,
        )
        accepted = await self._call_handler(
            self._handler.on_charge_request(self, rover_id=rover_id, values=values)
        )
        if exchange.error_reason:
            raise RequestError(exchange.error_reason)
        if exchange.rejection is not None:
            return self._rejected(request, exchange.rejection)
        if accepted and exchange.assignment is not None:
            return proto.Response(
                request.request_id,
                request.kind,
                proto.OK,
                slot_id=exchange.assignment.slot_id,
                aruco_ids=exchange.assignment.aruco_ids,
                adapter_transforms=exchange.assignment.adapter_transforms,
            )
        return self._rejected(request, Rejection("no_free_slot", retry_after_s=0.0))

    async def _handle_connected(
        self, rover_id: str, request: proto.Request, exchange: _PendingExchange
    ) -> proto.Response:
        assert self._handler is not None
        slot_arg = request.slot_id if request.slot_id >= 0 else None
        self._validate_slot_known(slot_arg)

        connected = await self._call_handler(
            self._handler.rover_docking_complete(self, rover_id=rover_id, slot_id=slot_arg)
        )
        if exchange.error_reason:
            raise RequestError(exchange.error_reason)
        if exchange.rejection is not None:
            return self._rejected(request, exchange.rejection)
        if connected or exchange.acknowledged:
            return proto.Response(request.request_id, request.kind, proto.OK)
        raise RequestError(f"no active session for rover {rover_id}")

    async def _handle_complete(
        self, rover_id: str, request: proto.Request, exchange: _PendingExchange
    ) -> proto.Response:
        assert self._handler is not None
        slot_arg = request.slot_id if request.slot_id >= 0 else None
        self._validate_slot_known(slot_arg)

        ok = await self._call_handler(
            self._handler.initiate_charge_complete(
                self, rover_id=rover_id, slot_id=slot_arg, reason="wifi_complete"
            )
        )
        if exchange.error_reason:
            raise RequestError(exchange.error_reason)
        if exchange.rejection is not None:
            return self._rejected(request, exchange.rejection)
        if ok:
            return proto.Response(request.request_id, request.kind, proto.OK)
        raise RequestError(f"no active session for rover {rover_id}")

    async def _handle_undocked(
        self, rover_id: str, request: proto.Request, exchange: _PendingExchange
    ) -> proto.Response:
        assert self._handler is not None
        slot_arg = request.slot_id if request.slot_id >= 0 else None
        self._validate_slot_known(slot_arg)

        ok = await self._call_handler(
            self._handler.rover_undocking_complete(
                self, rover_id=rover_id, slot_id=slot_arg, reason="wifi_undocked"
            )
        )
        if exchange.error_reason:
            raise RequestError(exchange.error_reason)
        if exchange.rejection is not None:
            return self._rejected(request, exchange.rejection)
        if ok:
            return proto.Response(request.request_id, request.kind, proto.OK)
        # Idempotent undock: if the slot is already UNDOCKED (e.g. after CANCEL or NFC timeout), confirm OK
        if slot_arg is None or self.adapter_states.get(slot_arg) == SlotPhase.UNDOCKED:
            return proto.Response(request.request_id, request.kind, proto.OK)
        raise RequestError(f"no active session for rover {rover_id} on slot {slot_arg}")

    async def _handle_cancel(
        self, rover_id: str, request: proto.Request, exchange: _PendingExchange
    ) -> proto.Response:
        assert self._handler is not None
        slot_arg = request.slot_id if request.slot_id >= 0 else None
        self._validate_slot_known(slot_arg)

        ok = await self._call_handler(
            self._handler.on_cancel(self, rover_id=rover_id, slot_id=slot_arg)
        )
        if exchange.error_reason:
            raise RequestError(exchange.error_reason)
        if exchange.rejection is not None:
            return self._rejected(request, exchange.rejection)
        if ok:
            return proto.Response(request.request_id, request.kind, proto.OK)
        return self._rejected(
            request,
            Rejection("Connection nicht vorhanden", retry_after_s=self._connect_retry_after_s),
        )

    @staticmethod
    def _rejected(request: proto.Request, rejection: Rejection) -> proto.Response:
        return proto.Response(
            request.request_id,
            request.kind,
            proto.REJECTED,
            reason=rejection.reason,
            retry_after_s=rejection.retry_after_s,
        )

    @staticmethod
    def _error(request: proto.Request, reason: str) -> proto.Response:
        return proto.Response(request.request_id, request.kind, proto.ERROR, reason=reason)

    @staticmethod
    def _encode(response: proto.Response) -> bytes:
        try:
            return proto.encode_response(response)
        except (ValueError, TypeError) as exc:
            logger.error("[WiFi] Cannot encode response %r: %s", response, exc)
            return proto.encode_response(
                proto.Response(
                    response.request_id,
                    response.kind,
                    proto.ERROR,
                    reason="internal error of the station",
                )
            )

    def _remember(self, rover_id: str, request: proto.Request, answer: bytes) -> None:
        self._answers.pop(rover_id, None)
        self._answers[rover_id] = (request.request_id, request.kind, answer)
        if len(self._answers) > 1000:
            del self._answers[next(iter(self._answers))]

    async def _send(self, rover_id: str, answer: bytes) -> bool:
        sent = await self._publish(proto.response_topic(self._prefix, rover_id), answer)
        if not sent:
            logger.warning("[WiFi] Answer to %s could not be published; rover may retry", rover_id)
        return sent

    # ------------------------------------------------------------------ Outbound CommInterface Methods

    async def send_allocation(
        self,
        rover_id: str,
        slot_id: int,
        success: bool,
        port_info: Optional[Dict[str, Any]] = None,
        reason: Optional[str] = None,
        retry_after_s: Optional[float] = None,
    ) -> bool:
        ex = self._active_exchange
        if success:
            info = port_info or {}
            aruco_ids = list(info.get("aruco_ids") or [int(slot_id)])
            transforms = list(
                info.get("adapter_transforms") or [proto.IDENTITY_TRANSFORM for _ in aruco_ids]
            )
            assignment = AdapterAssignment(
                slot_id=slot_id,
                aruco_ids=aruco_ids,
                adapter_transforms=transforms,
            )
            if ex is not None and ex.rover_id == rover_id:
                ex.assignment = assignment
                ex.acknowledged = True
            self.set_slot_status(slot_id, "reserved", rover_id)
            self.set_last_event(f"{rover_id}: reserved slot {slot_id}")
            return True

        reject_reason = reason or "no_free_slot"
        if ex is not None and ex.rover_id == rover_id:
            if reject_reason in _ERROR_REASONS:
                ex.error_reason = reject_reason
            else:
                ex.rejection = Rejection(
                    reason=reject_reason,
                    retry_after_s=float(retry_after_s or 0.0),
                )
        self.set_last_event(f"{rover_id}: charge request refused ({reject_reason})")
        return True

    async def successful_connection(
        self,
        rover_id: str,
        slot_id: int,
        success: bool,
        extra: Optional[Dict[str, Any]] = None,
    ) -> bool:
        ex = self._active_exchange
        if success:
            if ex is not None and ex.rover_id == rover_id:
                ex.acknowledged = True
            self.set_slot_status(slot_id, "charging", rover_id)
            self.set_last_event(f"{rover_id}: charging on slot {slot_id}")
            return True

        if ex is not None and ex.rover_id == rover_id:
            ex.rejection = Rejection(
                reason="Connection nicht vorhanden",
                retry_after_s=self._connect_retry_after_s,
            )
        self.set_last_event(f"{rover_id}: no electrical contact yet on slot {slot_id}")
        return True

    async def throttle_power_temporaily(
        self, rover_id: str, slot_id: int, reason: Optional[str] = None
    ) -> bool:
        detail = reason or "temporary"
        logger.info("[WiFi] Power throttled temporarily for rover %s on slot %d (%s)", rover_id, slot_id, detail)
        self.set_last_event(f"{rover_id}: power throttled temporarily on slot {slot_id} ({detail})")
        return True

    async def throttle_power_undocking(self, rover_id: str, reason: str) -> bool:
        ex = self._active_exchange
        if ex is not None and ex.rover_id == rover_id:
            if reason in _ERROR_REASONS:
                ex.error_reason = reason
            else:
                ex.acknowledged = True
        logger.info("[WiFi] Power throttled to pilot for rover %s (%s)", rover_id, reason)
        self.set_last_event(f"{rover_id}: throttled to pilot ({reason})")
        return True

    # ------------------------------------------------------------------ Status Topics for External PC

    def set_slot_status(self, slot_id: int, state: str, rover_id: Optional[str] = None) -> None:
        """Queue retained plain-text slot state ('free', 'reserved', 'charging', 'completed') and rover_id."""
        if not self._publish_status:
            return
        self._status[proto.slot_state_topic(self._prefix, int(slot_id))] = str(state)
        self._status[proto.slot_rover_topic(self._prefix, int(slot_id))] = rover_id or "none"
        self._notify_status()

    def set_last_event(self, text: str) -> None:
        """Queue retained plain-text description of the latest station event."""
        if not self._publish_status:
            return
        self._status[proto.last_event_topic(self._prefix)] = text or "none"
        self._notify_status()

    def _notify_status(self) -> None:
        loop = self._loop
        if loop is None:
            return
        try:
            same_thread = asyncio.get_running_loop() is loop
        except RuntimeError:
            same_thread = False
        if same_thread:
            self._status_changed.set()
        else:
            loop.call_soon_threadsafe(self._status_changed.set)

    async def _status_loop(self) -> None:
        while True:
            await self._status_changed.wait()
            self._status_changed.clear()
            if not self.connected:
                continue
            if not await self._publish_status_topics() and self.connected:
                await asyncio.sleep(1.0)
                self._status_changed.set()

    async def _publish_status_topics(self, force: bool = False) -> bool:
        if force:
            self._published.clear()
        ok = True
        for topic, text in list(self._status.items()):
            if self._published.get(topic) != text:
                if await self._publish(topic, text, retain=True):
                    self._published[topic] = text
                else:
                    ok = False
        return ok
