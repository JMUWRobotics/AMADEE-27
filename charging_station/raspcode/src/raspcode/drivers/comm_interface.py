from abc import ABC, abstractmethod
from enum import Enum
from typing import Any, Dict, Optional
from raspcode.control.adapter_manager import RequestedValues


class SlotPhase(Enum):
    """Protocol-level phase of a charging slot (shared between CommManager and CommInterfaces)."""
    RESERVED = "RESERVED"
    CHARGING = "CHARGING"
    COMPLETE = "COMPLETE"
    UNDOCKED = "UNDOCKED"


# Backwards-compatible alias
AdapterState = SlotPhase


class ProtocolHandler(ABC):
    """Inbound contract (Rover -> Charging Station) matching WIFI_diagram.md & NFC_diagram.md."""

    @abstractmethod
    async def on_charge_request(
        self,
        interface: "CommInterface",
        rover_id: str,
        values: RequestedValues,
        slot_id: Optional[int] = None,
    ) -> bool:
        """Phase 1: Rover requests charging (via WiFi or NFC)."""

    @abstractmethod
    async def rover_docking_complete(
        self,
        interface: "CommInterface",
        rover_id: Optional[str] = None,
        slot_id: Optional[int] = None,
    ) -> bool:
        """Phase 2: Rover reports docking maneuver complete (via WiFi or NFC)."""

    @abstractmethod
    async def initiate_charge_complete(
        self,
        interface: "CommInterface",
        rover_id: Optional[str] = None,
        slot_id: Optional[int] = None,
        reason: str = "complete",
    ) -> bool:
        """Phase 3: Charging complete -> throttle current to pilot_current_a for safe undocking."""

    @abstractmethod
    async def rover_undocking_complete(
        self,
        interface: "CommInterface",
        rover_id: Optional[str] = None,
        slot_id: Optional[int] = None,
        reason: str = "stop",
    ) -> bool:
        """Phase 4: Rover verifies undocking maneuver complete -> port off & end session."""

    async def on_cancel(
        self,
        interface: "CommInterface",
        rover_id: Optional[str] = None,
        slot_id: Optional[int] = None,
    ) -> bool:
        """Cancel/abort a charging session or reservation."""
        return await self.rover_undocking_complete(
            interface, rover_id=rover_id, slot_id=slot_id, reason="cancel"
        )


class CommInterface(ABC):
    """Outbound contract (Charging Station -> Rover) implemented by WiFi and NFC."""

    def __init__(self) -> None:
        self.adapter_states: Dict[int, SlotPhase] = {}

    def set_adapter_states(self, adapter_states: Dict[int, SlotPhase]) -> None:
        self.adapter_states = adapter_states

    @property
    @abstractmethod
    def name(self) -> str:
        """Identifier of the interface ('wifi', 'nfc', ...)."""

    @abstractmethod
    async def start(self, handler: ProtocolHandler) -> None:
        """Start listening/polling and forward incoming events to `handler`."""

    @abstractmethod
    async def stop(self) -> None:
        """Stop listening/polling and clean up resources."""

    # ------------------------------------------------------------------
    # Outbound Protocol Replies / Commands
    # ------------------------------------------------------------------

    @abstractmethod
    async def send_allocation(
        self,
        rover_id: str,
        slot_id: int,
        success: bool,
        port_info: Optional[Dict[str, Any]] = None,
        reason: Optional[str] = None,
        retry_after_s: Optional[float] = None,
    ) -> bool:
        """Phase 1 reply: Allocation response (slot assignment + ArUco info, or rejection)."""

    @abstractmethod
    async def successful_connection(
        self,
        rover_id: str,
        slot_id: int,
        success: bool,
        extra: Optional[Dict[str, Any]] = None,
    ) -> bool:
        """Phase 2 reply: Confirm or reject physical electrical contact after docking."""

    @abstractmethod
    async def throttle_power_temporaily(
        self, rover_id: str, slot_id: int, reason: Optional[str] = None
    ) -> bool:
        """Temporary power throttle notification."""

    @abstractmethod
    async def throttle_power_undocking(self, rover_id: str, reason: str) -> bool:
        """Phase 3 notification: Power throttled to pilot current for safe undocking."""
