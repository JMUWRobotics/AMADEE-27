import asyncio
import contextlib
import logging
from typing import Any, Dict, Optional

from raspcode.control.adapter_manager import RequestedValues
from raspcode.drivers.comm_interface import CommInterface, ProtocolHandler, SlotPhase
from raspcode.drivers.comm_protocol import (
    ACK,
    CHARGE_ACCEPT,
    CHARGE_COMPLETE,
    CHARGE_REJECT,
    CHARGE_REQUEST,
    CHARGE_STOP,
    ERROR,
    HEARTBEAT,
    LineBuffer,
    Message,
    ProtocolError,
)

logger = logging.getLogger(__name__)


class WifiInterface(CommInterface):
    """Implements CommInterface over TCP / WiFi matching WIFI_diagram.md."""

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 9000,
        default_cutoff_a: Optional[float] = None,
    ) -> None:
        super().__init__()
        self._host = host
        self._port = port
        self._default_cutoff_a = default_cutoff_a
        self._server: Optional[asyncio.AbstractServer] = None
        self._writers: Dict[str, asyncio.StreamWriter] = {}
        self._seq: Dict[str, int] = {}
        self._last_rx_seq: Dict[str, int] = {}

    @property
    def name(self) -> str:
        return "wifi"

    @property
    def port(self) -> int:
        if self._server is not None and self._server.sockets:
            return int(self._server.sockets[0].getsockname()[1])
        return self._port

    async def start(self, handler: ProtocolHandler) -> None:
        self._server = await asyncio.start_server(
            lambda r, w: self._handle_client(r, w, handler), self._host, self._port
        )
        logger.info("WifiInterface listening on %s:%d", self._host, self.port)

    async def stop(self) -> None:
        if self._server is not None:
            self._server.close()
            with contextlib.suppress(Exception):
                await self._server.wait_closed()
            self._server = None
        for writer in list(self._writers.values()):
            writer.close()
            with contextlib.suppress(Exception):
                await writer.wait_closed()
        self._writers.clear()
        logger.info("WifiInterface stopped.")

    async def _handle_client(
        self,
        reader: asyncio.StreamReader,
        writer: asyncio.StreamWriter,
        handler: ProtocolHandler,
    ) -> None:
        peer = writer.get_extra_info("peername")
        logger.info("[WiFi] Client connected from %s", peer)
        buf = LineBuffer()
        rover_id: Optional[str] = None
        try:
            while data := await reader.read(4096):
                for line in buf.feed(data):
                    msg = Message.decode(line)
                    logger.debug("[WiFi] RX from %s: type=%s seq=%d", rover_id or peer, msg.type, msg.seq)
                    if msg.type == CHARGE_REQUEST:
                        rover_id = str(msg.payload["rover_id"]).strip()
                        self._writers[rover_id] = writer
                        self._last_rx_seq[rover_id] = msg.seq
                        tv = msg.payload.get("target_values", {})
                        cutoff = tv.get("cutoff_a", self._default_cutoff_a)
                        if cutoff is None:
                            cutoff = 0.0
                        values = RequestedValues(
                            robot_id=rover_id,
                            tag_id=int(tv.get("tag_id", 0)),
                            voltage_v=float(tv["voltage_v"]),
                            current_a=float(tv["current_a"]),
                            cutoff_a=float(cutoff),
                            battery_type=int(tv.get("battery_type", 0)),
                        )
                        slot_hint = msg.payload.get("slot_id")
                        await handler.on_charge_request(
                            self,
                            rover_id=rover_id,
                            values=values,
                            slot_id=slot_hint if isinstance(slot_hint, int) else None,
                        )
                    elif msg.type == HEARTBEAT and rover_id:
                        self._last_rx_seq[rover_id] = msg.seq
                        # In WIFI_diagram.md: "Angedockt" -> check connection & ramp current
                        await handler.rover_docking_complete(self, rover_id=rover_id)
                    elif msg.type == CHARGE_COMPLETE and rover_id:
                        self._last_rx_seq[rover_id] = msg.seq
                        # First COMPLETE throttles current to pilot_current_a;
                        # confirmation COMPLETE ("Bestätigung, dass er weg ist") disables port & ACKs.
                        phase = msg.payload.get("phase")
                        if phase == "undocked":
                            await handler.rover_undocking_complete(self, rover_id=rover_id, reason="wifi_undocked")
                            await self._send(rover_id, ACK, {"ack_seq": msg.seq, "port": "deactivated"})
                        else:
                            await handler.initiate_charge_complete(self, rover_id=rover_id, reason="wifi_complete")
                    elif msg.type == ACK and rover_id:
                        # Rover confirmed undocking after CHARGE_STOP / throttle_power_undocking
                        await handler.rover_undocking_complete(self, rover_id=rover_id, reason="wifi_ack_undocked")
        except (ProtocolError, KeyError, ValueError, TypeError) as exc:
            logger.warning("[WiFi] Invalid protocol message from %s: %s", rover_id or peer, exc)
            with contextlib.suppress(Exception):
                writer.write(Message(ERROR, 1, {"code": "bad_message", "message": str(exc)}).encode())
                await writer.drain()
        except (ConnectionError, OSError) as exc:
            logger.warning("[WiFi] Connection error for %s: %s", rover_id or peer, exc)
        finally:
            if rover_id and self._writers.get(rover_id) is writer:
                self._writers.pop(rover_id, None)
            writer.close()
            with contextlib.suppress(Exception):
                await writer.wait_closed()
            logger.info("[WiFi] Client disconnected (%s)", rover_id or peer)

    async def _send(self, rover_id: str, msg_type: str, payload: Dict[str, Any]) -> bool:
        writer = self._writers.get(rover_id)
        if writer is None or writer.is_closing():
            logger.debug("[WiFi] Cannot send %s to %s (no active socket)", msg_type, rover_id)
            return False
        seq = self._seq.get(rover_id, 0) + 1
        self._seq[rover_id] = seq
        try:
            writer.write(Message(msg_type, seq, payload).encode())
            await writer.drain()
            logger.debug("[WiFi] TX to %s: type=%s seq=%d", rover_id, msg_type, seq)
            return True
        except (ConnectionError, OSError) as exc:
            logger.warning("[WiFi] Failed sending %s to %s: %s", msg_type, rover_id, exc)
            return False

    # --- Outbound methods required by CommInterface ---
    async def send_allocation(
        self,
        rover_id: str,
        slot_id: int,
        success: bool,
        port_info: Optional[Dict[str, Any]] = None,
        reason: Optional[str] = None,
        retry_after_s: Optional[float] = None,
    ) -> bool:
        if success:
            payload: Dict[str, Any] = {"slot_id": slot_id}
            if port_info is not None:
                payload["port_info"] = port_info
            return await self._send(rover_id, CHARGE_ACCEPT, payload)
        return await self._send(
            rover_id,
            CHARGE_REJECT,
            {"reason": reason or "rejected", "retry_after_s": retry_after_s or 30.0},
        )

    async def successful_connection(
        self,
        rover_id: str,
        slot_id: int,
        success: bool,
        extra: Optional[Dict[str, Any]] = None,
    ) -> bool:
        ack_seq = self._last_rx_seq.get(rover_id, 0)
        if success:
            return await self._send(
                rover_id,
                ACK,
                {**(extra or {}), "ack_seq": ack_seq, "slot_id": slot_id, "connected": True},
            )
        return await self._send(
            rover_id,
            CHARGE_REJECT,
            {"slot_id": slot_id, "reason": "no_connection", "connected": False},
        )

    async def throttle_power_temporaily(
        self, rover_id: str, slot_id: int, reason: Optional[str] = None
    ) -> bool:
        return await self._send(
            rover_id,
            ACK,
            {"slot_id": slot_id, "throttled": True, "reason": reason or "temporary"},
        )

    async def throttle_power_undocking(self, rover_id: str, reason: str) -> bool:
        ack_seq = self._last_rx_seq.get(rover_id, 0)
        if reason == "wifi_complete":
            return await self._send(rover_id, ACK, {"ack_seq": ack_seq, "status": "throttled_for_undock"})
        return await self._send(rover_id, CHARGE_STOP, {"reason": reason})
