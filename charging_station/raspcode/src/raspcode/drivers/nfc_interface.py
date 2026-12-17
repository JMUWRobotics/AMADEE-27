import asyncio
import logging
import time
from typing import Any, Dict, List, Optional
from raspcode.drivers.comm_interface import CommInterface, ProtocolHandler, SlotPhase
from raspcode.control.adapter_manager import RequestedValues, TagDataError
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
        self._dock_waiting: Dict[int, float] = {}    # slot_id -> monotonic timestamp for NFC-owned RESERVED docking check
        self._undock_waiting: Dict[int, float] = {}  # slot_id -> monotonic timestamp for NFC-initiated COMPLETE undock
        self._slot_rover: Dict[int, str] = {}        # slot_id -> rover_id currently managed by NFC on this slot
        self._tag_present: Dict[int, bool] = {}      # slot_id -> True while tag is held in field (edge detection)

    @property
    def name(self) -> str:
        return "nfc"

    def set_slot_status(self, slot_id: int, state: str, rover_id: Optional[str] = None) -> None:
        """Synchronously clear stale NFC timers whenever CommManager transitions a slot phase."""
        slot_id = int(slot_id)
        if state != "reserved":
            self._dock_waiting.pop(slot_id, None)
        if state != "completed":
            self._undock_waiting.pop(slot_id, None)
        if state == "free":
            self._slot_rover.pop(slot_id, None)

    def arm_undock_timer(self, slot_id: int, rover_id: Optional[str] = None) -> None:
        """Arm the 20 s NFC undock timer for an NFC-stopped or pure-NFC COMPLETE session."""
        slot_id = int(slot_id)
        if rover_id:
            self._slot_rover[slot_id] = str(rover_id)
        if slot_id not in self._undock_waiting:
            self._undock_waiting[slot_id] = time.monotonic()

    def _sync_slot_timers(self, slot_id: int, current_state: Optional[SlotPhase]) -> None:
        """Ensure phase-specific timers cannot leak across external phase transitions."""
        if current_state != SlotPhase.RESERVED:
            self._dock_waiting.pop(slot_id, None)
        if current_state != SlotPhase.COMPLETE:
            self._undock_waiting.pop(slot_id, None)
        if current_state == SlotPhase.UNDOCKED:
            self._slot_rover.pop(slot_id, None)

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
                current_state = self.adapter_states.get(slot_id)
                self._sync_slot_timers(slot_id, current_state)

                if tag_result is not None:
                    # Rising-edge detection: only trigger once per tag tap
                    if not self._tag_present.get(slot_id, False):
                        self._tag_present[slot_id] = True
                        try:
                            values = (
                                tag_result
                                if isinstance(tag_result, RequestedValues)
                                else RequestedValues.from_bytes(tag_result)
                            )
                        except (TagDataError, ValueError) as exc:
                            logger.warning("[NFC] Invalid tag data on slot %d: %s", slot_id, exc)
                            continue
                        rover_id = values.robot_id
                        logger.info(
                            "[NFC] Tag detected on slot %d (rover=%s, slot_phase=%s)",
                            slot_id,
                            rover_id,
                            current_state.value if current_state else None,
                        )
                        if current_state == SlotPhase.CHARGING and values.start == 0:
                            if self._slot_rover.get(slot_id) == rover_id:
                                logger.debug(
                                    "[NFC] Tag tap on CHARGING slot %d (rover=%s) -> initiating undock",
                                    slot_id,
                                    rover_id,
                                )
                                ok = await handler.initiate_charge_complete(
                                    interface=self,
                                    rover_id=rover_id,
                                    slot_id=slot_id,
                                    reason="nfc_complete",
                                )
                                if ok:
                                    self.arm_undock_timer(slot_id)
                            else:
                                logger.warning(
                                    "[NFC] Ignoring stop tap on CHARGING slot %d from rover=%s (owner=%s)",
                                    slot_id,
                                    rover_id,
                                    self._slot_rover.get(slot_id),
                                )
                            continue

                        if current_state == SlotPhase.UNDOCKED and values.start == 1:
                            accepted = await handler.on_charge_request(
                                interface=self,
                                rover_id=rover_id,
                                values=values,
                                slot_id=slot_id,
                            )
                            if accepted:
                                self._slot_rover[slot_id] = rover_id
                                self._dock_waiting[slot_id] = time.monotonic()
                            continue

                        if current_state == SlotPhase.RESERVED and values.start == 0:
                            if self._slot_rover.get(slot_id) == rover_id:
                                logger.debug(
                                    "[NFC] Stop Tag tap on RESERVED slot %d (rover=%s) -> canceling session",
                                    slot_id,
                                    rover_id,
                                )
                                canceled = await handler.on_cancel(
                                    interface=self,
                                    rover_id=rover_id,
                                    slot_id=slot_id,
                                    reason="nfc_cancel",
                                )
                                if canceled:
                                    self._slot_rover.pop(slot_id, None)
                                    self._dock_waiting.pop(slot_id, None)
                            continue
                       
                else:
                    self._tag_present[slot_id] = False

                current_state = self.adapter_states.get(slot_id)
                self._sync_slot_timers(slot_id, current_state)

                # Phase 2: Check docking connection after docking_interval_s ONLY for NFC-owned reservations
                if current_state == SlotPhase.RESERVED:
                    waiting_since = self._dock_waiting.get(slot_id)
                    if waiting_since is not None and (time.monotonic() - waiting_since > self._docking_interval):
                        rover_id = self._slot_rover.get(slot_id, "")
                        logger.info("[NFC] Docking timer elapsed on slot %d (rover %s) -> checking contact", slot_id, rover_id)
                        connected = await handler.rover_docking_complete(
                            interface=self,
                            rover_id=rover_id,
                            slot_id=slot_id,
                        )
                        if connected or self.adapter_states.get(slot_id) != SlotPhase.RESERVED:
                            self._dock_waiting.pop(slot_id, None)
                        else:
                            # No connection yet -> restart 20s timer for next check loop
                            self._dock_waiting[slot_id] = time.monotonic()

                # Phase 4: Finish undocking after undock_interval_s ONLY for NFC-initiated / pure-NFC COMPLETE
                elif current_state == SlotPhase.COMPLETE:
                    waiting_since = self._undock_waiting.get(slot_id)
                    if waiting_since is not None and (time.monotonic() - waiting_since > self._undock_interval):
                        rover_id = self._slot_rover.get(slot_id, "")
                        logger.info("[NFC] Undock timer elapsed on slot %d (rover %s) -> completing undock", slot_id, rover_id)
                        await handler.rover_undocking_complete(
                            interface=self,
                            rover_id=rover_id,
                            slot_id=slot_id,
                            reason="nfc_complete_timeout",
                        )
                        self._undock_waiting.pop(slot_id, None)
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
