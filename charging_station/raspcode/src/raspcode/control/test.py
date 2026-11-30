import asyncio
import logging
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from .comm_manager import (  # Importpfad ggf. an dein Projekt anpassen
    AdapterAssignment,
    CommConfig,
    CommManager,
    Rejection,
    RequestError,
)
from ..drivers import station_protocol as proto

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)
log = logging.getLogger("test_station")

Transform7 = Tuple[float, float, float, float, float, float, float]


@dataclass
class SlotState:
    slot_id: int
    aruco_ids: List[int]
    adapter_transforms: List[Transform7]
    state: str = "free"  # "free" | "reserved" | "charging" | "completed"
    rover_id: Optional[str] = None


class ChargingStationTestApp:
    """Überlagernde Test-Klasse für die geupdatete CommManager-Version."""

    def __init__(self, cfg: Optional[CommConfig] = None):
        self.cfg = cfg or CommConfig()
        self.comm = CommManager(
            self.cfg,
            on_charge_request=self.on_charge_request,
            on_connected=self.on_connected,
            on_complete=self.on_complete,
            on_undocked=self.on_undocked,
            on_cancel=self.on_cancel,
        )

        self.slots: Dict[int, SlotState] = {
            1: SlotState(
                slot_id=1,
                aruco_ids=[101, 102],
                adapter_transforms=[
                    (0.0, 0.0, 0.35, 0.0, 0.0, 0.0, 1.0),
                    (0.15, 0.0, 0.35, 0.0, 0.0, 0.0, 1.0),
                ],
            ),
            2: SlotState(
                slot_id=2,
                aruco_ids=[201],
                adapter_transforms=[
                    (0.0, -0.05, 0.40, 0.0, 0.0, 0.0, 1.0),
                ],
            ),
        }

        self.force_timeout_s: float = 0.0
        self.force_internal_error: bool = False

    async def start(self) -> None:
        await self.comm.start()
        log.info("Test station started (prefix=%s)", self.cfg.prefix)

    async def stop(self) -> None:
        await self.comm.stop()
        log.info("Test station stopped")

    # ------------------------------------------------------------------ Callbacks

    async def on_charge_request(
        self, rover_id: str, voltage: float, current: float
    ) -> AdapterAssignment | Rejection:
        log.info("on_charge_request: rover=%s U=%.2fV I=%.2fA", rover_id, voltage, current)
        await self._maybe_simulate_faults()

        for slot in self.slots.values():
            if slot.rover_id == rover_id and slot.state in ("reserved", "charging"):
                return self._assignment_from_slot(slot)

        free_slot = next((s for s in self.slots.values() if s.state == "free"), None)
        if free_slot is None:
            return Rejection("Keine Kapazität frei", retry_after_s=15.0)

        free_slot.state = "reserved"
        free_slot.rover_id = rover_id
        return self._assignment_from_slot(free_slot)

    async def on_connected(self, rover_id: str, slot_id: int) -> Optional[Rejection]:
        log.info("on_connected: rover=%s slot=%d", rover_id, slot_id)
        await self._maybe_simulate_faults()

        slot = self.slots.get(slot_id)
        if slot is None:
            raise RequestError(f"unknown slot {slot_id}")
        if slot.rover_id != rover_id:
            return Rejection("Connection nicht vorhanden", retry_after_s=5.0)

        slot.state = "charging"
        return None

    async def on_complete(self, rover_id: str, slot_id: int) -> Optional[Rejection]:
        log.info("on_complete: rover=%s slot=%d", rover_id, slot_id)
        await self._maybe_simulate_faults()

        slot = self.slots.get(slot_id)
        if slot is None or slot.rover_id != rover_id:
            raise RequestError(f"no active session for rover {rover_id} on slot {slot_id}")

        slot.state = "completed"
        return None

    async def on_cancel(self, rover_id: str, slot_id: int) -> Optional[Rejection]:
        log.info("on_cancel: rover=%s slot=%d", rover_id, slot_id)
        await self._maybe_simulate_faults()

        slot = self.slots.get(slot_id)
        if slot is None:
            raise RequestError(f"unknown slot {slot_id}")
        if slot.rover_id != rover_id:
            return Rejection("Connection nicht vorhanden", retry_after_s=5.0)

        slot.state = "free"
        slot.rover_id = None
        return None

    async def on_undocked(self, rover_id: str, slot_id: int) -> Optional[Rejection]:
        log.info("on_undocked: rover=%s slot=%d", rover_id, slot_id)
        await self._maybe_simulate_faults()

        slot = self.slots.get(slot_id)
        if slot is None:
            raise RequestError(f"unknown slot {slot_id}")

        slot.state = "free"
        slot.rover_id = None
        return None

    # ------------------------------------------------------------------ Test-Helfer

    @staticmethod
    def _assignment_from_slot(slot: SlotState) -> AdapterAssignment:
        return AdapterAssignment(
            slot_id=slot.slot_id,
            aruco_ids=slot.aruco_ids,
            adapter_transforms=slot.adapter_transforms,
        )

    async def _maybe_simulate_faults(self) -> None:
        if self.force_internal_error:
            raise RuntimeError("simulated internal error")
        if self.force_timeout_s > 0:
            await asyncio.sleep(self.force_timeout_s)

    async def simulate_raw_request(self, rover_id: str, request: proto.Request) -> proto.Response:
        """Schickt ein proto.Request direkt durch _handle() (funktioniert auch ohne MQTT-Broker)."""
        return await self.comm._handle(rover_id, request)


async def _run_tests() -> None:
    app = ChargingStationTestApp(CommConfig(handler_timeout_s=2.0))
    await app.start()
    try:
        # 1. Charge request -> OK mit Liste von ArUco-IDs und 7er-Transforms
        r1 = await app.simulate_raw_request(
            "rover_1",
            proto.Request(request_id=1, kind=proto.CHARGE_REQUEST, voltage=24.0, current=5.0),
        )
        print("1. CHARGE_REQUEST ->", r1)

        # 2. Connected -> OK
        r2 = await app.simulate_raw_request(
            "rover_1",
            proto.Request(request_id=2, kind=proto.CONNECTED, slot_id=1),
        )
        print("2. CONNECTED ->", r2)

        # 3. Cancel -> gibt Slot 1 wieder frei
        r3 = await app.simulate_raw_request(
            "rover_1",
            proto.Request(request_id=3, kind=proto.CANCEL, slot_id=1),
        )
        print("3. CANCEL ->", r3)

        # 4. Undocked -> OK
        r4 = await app.simulate_raw_request(
            "rover_1",
            proto.Request(request_id=4, kind=proto.UNDOCKED, slot_id=1),
        )
        print("4. UNDOCKED ->", r4)

        # 5. Timeout testen
        app.force_timeout_s = 5.0
        r5 = await app.simulate_raw_request(
            "rover_2",
            proto.Request(request_id=1, kind=proto.CHARGE_REQUEST, voltage=24.0, current=5.0),
        )
        print("5. TIMEOUT ->", r5)
        app.force_timeout_s = 0.0
    finally:
        await app.stop()


if __name__ == "__main__":
    asyncio.run(_run_tests())