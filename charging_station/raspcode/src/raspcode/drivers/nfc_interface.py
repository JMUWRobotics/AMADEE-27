import asyncio
import logging
import time
from typing import Any, Dict, List, Optional
from raspcode.drivers.comm_interface import CommInterface, ProtocolHandler, SlotPhase
from raspcode.control.adapter_manager import RequestedValues
from raspcode.control.rfid_manager import RFID_manager

logger = logging.getLogger(__name__)


class NfcInterface(CommInterface):
    """Implements CommInterface using the MFRC522 readers in rfid_manager.py."""

    def __init__(
        self,
        readers: List[RFID_manager],
        poll_interval_s: float = 0.5,
        docking_interval_s: float = 20.0,
        undock_interval_s: float = 20.0,
    ) -> None:
        super().__init__()
        self._readers = readers
        self._poll_interval = poll_interval_s
        self._docking_interval = docking_interval_s
        self._undock_interval = undock_interval_s
        self._task: Optional[asyncio.Task[None]] = None
        self._slot_waiting: Dict[int, float] = {}  # slot_id -> time.monotonic() when timer started
        self._slot_rover: Dict[int, str] = {}      # slot_id -> rover_id currently on this slot
        self._tag_present: Dict[int, bool] = {}    # slot_id -> True while tag is held in field (edge detection)

    @property
    def name(self) -> str:
        return "nfc"

    async def start(self, handler: ProtocolHandler) -> None:
        logger.info(
            "Starting NfcInterface (%d reader(s), poll=%.2fs, dock=%.1fs, undock=%.1fs)",
            len(self._readers),
            self._poll_interval,
            self._docking_interval,
            self._undock_interval,
        )
        self._task = asyncio.create_task(self._poll_loop(handler))

    async def stop(self) -> None:
        if self._task is not None:
            self._task.cancel()
            await asyncio.gather(self._task, return_exceptions=True)
            self._task = None
            logger.info("NfcInterface stopped.")

    async def _poll_loop(self, handler: ProtocolHandler) -> None:
        while True:
            await asyncio.sleep(self._poll_interval)
            for reader in self._readers:
                slot_id = reader.rfid_address
                tag_result = await reader.read_rfid()

                if tag_result is not None:
                    # Rising-edge detection: only trigger once per tag tap
                    if not self._tag_present.get(slot_id, False):
                        self._tag_present[slot_id] = True
                        values = (
                            tag_result
                            if isinstance(tag_result, RequestedValues)
                            else RequestedValues.from_bytes(tag_result)
                        )
                        rover_id = str(values.robot_id)
                        self._slot_rover[slot_id] = rover_id
                        current_state = self.adapter_states.get(slot_id)
                        logger.info(
                            "[NFC] Tag detected on slot %d (rover=%s, slot_phase=%s)",
                            slot_id,
                            rover_id,
                            current_state.value if current_state else None,
                        )

                        if current_state == SlotPhase.CHARGING:
                            # Initiate Undocking (Phase 3: Beenden)
                            await handler.initiate_charge_complete(
                                interface=self,
                                rover_id=rover_id,
                                slot_id=slot_id,
                                reason="nfc_complete",
                            )
                            self._slot_waiting[slot_id] = time.monotonic()
                            continue

                        if current_state == SlotPhase.UNDOCKED:
                            # Slot is free -> Phase 1: CHARGE_REQUEST (sets voltage & pilot_current_a)
                            accepted = await handler.on_charge_request(
                                interface=self,
                                rover_id=rover_id,
                                values=values,
                                slot_id=slot_id,
                            )
                            if accepted:
                                self._slot_waiting[slot_id] = time.monotonic()
                            continue
                else:
                    self._tag_present[slot_id] = False

                # Phase 2: Check docking connection after docking_interval_s in RESERVED
                if self.adapter_states.get(slot_id) == SlotPhase.RESERVED:
                    waiting_since = self._slot_waiting.get(slot_id)
                    if waiting_since is not None and (time.monotonic() - waiting_since > self._docking_interval):
                        rover_id = self._slot_rover.get(slot_id, "")
                        logger.info("[NFC] Docking timer elapsed on slot %d (rover %s) -> checking contact", slot_id, rover_id)
                        connected = await handler.rover_docking_complete(
                            interface=self,
                            rover_id=rover_id,
                            slot_id=slot_id,
                        )
                        if connected or self.adapter_states.get(slot_id) == SlotPhase.CHARGING:
                            self._slot_waiting.pop(slot_id, None)
                        else:
                            # No connection yet -> restart 20s timer for next check loop
                            self._slot_waiting[slot_id] = time.monotonic()

                # Phase 4: Finish undocking and disable port after undock_interval_s in COMPLETE
                if self.adapter_states.get(slot_id) == SlotPhase.COMPLETE:
                    # Also start timer if session entered COMPLETE externally (e.g. station fault)
                    if slot_id not in self._slot_waiting:
                        self._slot_waiting[slot_id] = time.monotonic()
                    waiting_since = self._slot_waiting[slot_id]
                    if time.monotonic() - waiting_since > self._undock_interval:
                        rover_id = self._slot_rover.get(slot_id, "")
                        logger.info("[NFC] Undock timer elapsed on slot %d (rover %s) -> completing undock", slot_id, rover_id)
                        await handler.rover_undocking_complete(
                            interface=self,
                            rover_id=rover_id,
                            slot_id=slot_id,
                            reason="nfc_complete_timeout",
                        )
                        self._slot_waiting.pop(slot_id, None)
                        self._slot_rover.pop(slot_id, None)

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
            logger.info("[NFC] Allocated slot %d for rover %s", slot_id, rover_id)
        else:
            logger.info("[NFC] Rejected rover %s on slot %d: %s", rover_id, slot_id, reason)
        return True

    async def successful_connection(
        self,
        rover_id: str,
        slot_id: int,
        success: bool,
        extra: Optional[Dict[str, Any]] = None,
    ) -> bool:
        logger.info("[NFC] Connection check for rover %s on slot %d: success=%s", rover_id, slot_id, success)
        return True

    async def throttle_power_temporaily(
        self,
        rover_id: str,
        slot_id: int,
        reason: Optional[str] = None,
    ) -> bool:
        logger.info("[NFC] Throttling power temporarily for rover %s on slot %d (%s)", rover_id, slot_id, reason)
        return True

    async def throttle_power_undocking(self, rover_id: str, reason: str) -> bool:
        logger.info("[NFC] Throttling power for undocking rover %s (%s)", rover_id, reason)
        return True
