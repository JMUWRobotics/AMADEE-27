from __future__ import annotations

import asyncio
import logging
import time
from dataclasses import dataclass
from enum import Enum
from typing import Callable, Optional, Sequence, TypeVar

from mfrc522 import MFRC522

from raspcode.control.adapter_manager import (
    TAG_BLOCK_SIZE,
    RequestedValues,
    TagDataError,
)

logger = logging.getLogger(__name__)

T = TypeVar("T")

MFRC522_VERSIONS = (0x91, 0x92, 0x82)
TAG_BLOCK_LOW = 8
TAG_BLOCK_HIGH = 9
DEFAULT_MIFARE_KEY = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]


class RFIDError(ValueError):
    """The RFID reader failed or the tag content could not be read."""


class RFIDEventKind(str, Enum):
    TAG_ENTERED = "TAG_ENTERED"
    TAG_PRESENT = "TAG_PRESENT"
    TAG_REMOVED = "TAG_REMOVED"
    KILL_TAG = "KILL_TAG"


@dataclass(frozen=True, slots=True)
class RFIDEvent:
    slot_id: int
    kind: RFIDEventKind
    values: Optional[RequestedValues] = None


class RFID_manager:
    def __init__(
        self,
        mfrc_spi_bus: int,
        mfrc_chip_select: int,
        mfrc_baud_rate: int,
        mfrc_pin_rst: int,
        mfrc_pin_mode: int,
        mfrc_lock: asyncio.Lock,
        rfid_address: int,
        tag_absent_polls: int = 3,
        heartbeat_interval_s: float = 5.0,
    ) -> None:
        if tag_absent_polls < 1:
            raise ValueError("tag_absent_polls must be >= 1")
        if heartbeat_interval_s <= 0:
            raise ValueError("heartbeat_interval_s must be > 0")

        self._mfrc_lock = mfrc_lock
        self._mfrc_args = dict(
            bus=mfrc_spi_bus,
            device=mfrc_chip_select,
            spd=mfrc_baud_rate,
            pin_mode=mfrc_pin_mode,
            pin_rst=mfrc_pin_rst,
        )
        self._mfrc: Optional[MFRC522] = None
        self._rfid_address = rfid_address
        self.tag_absent_polls = tag_absent_polls
        self.heartbeat_interval_s = heartbeat_interval_s

        self._tag_present = False
        self._absent_polls = 0
        self._last_rfid_problem: Optional[str] = None
        self._last_heartbeat_at: float = 0.0

        logger.debug(
            "%s: configured RFID_manager (bus=%d, cs=%d, baud=%d, pin_rst=%d, tag_absent_polls=%d, heartbeat_interval=%.1fs)",
            self.name,
            mfrc_spi_bus,
            mfrc_chip_select,
            mfrc_baud_rate,
            mfrc_pin_rst,
            tag_absent_polls,
            heartbeat_interval_s,
        )

    # ------------------------------------------------------------------ properties

    @property
    def rfid_address(self) -> int:
        """Slot / adapter address (matches dpm_address in system.yaml)."""
        return self._rfid_address

    @property
    def name(self) -> str:
        return f"rfid-{self._rfid_address}"

    @property
    def tag_present(self) -> bool:
        return self._tag_present

    # ------------------------------------------------------------------ blocking I/O helper

    async def _run_blocking(self, func: Callable[[], T], lock: asyncio.Lock) -> T:
        """Run blocking SPI bus I/O in a worker thread while holding the shared SPI lock."""
        async with lock:
            task = asyncio.ensure_future(asyncio.to_thread(func))
            try:
                return await asyncio.shield(task)
            except asyncio.CancelledError:
                logger.debug("%s: SPI operation cancelled, waiting for worker thread", self.name)
                await asyncio.wait({task})
                if not task.cancelled():
                    task.exception()
                raise

    # ------------------------------------------------------------------ setup / shutdown

    async def setup_device(self, new_address: Optional[int] = None) -> bool:
        """Create the MFRC522 instance and verify the SPI version register."""
        logger.debug(
            "%s: starting RFID setup (bus=%s, cs=%s, baud=%s, pin_rst=%s)",
            self.name,
            self._mfrc_args["bus"],
            self._mfrc_args["device"],
            self._mfrc_args["spd"],
            self._mfrc_args["pin_rst"],
        )

        def _mfrc_setup() -> int:
            if self._mfrc is None:
                self._mfrc = MFRC522(**self._mfrc_args)
            version = self._mfrc.Read_MFRC522(self._mfrc.VersionReg)
            if version not in MFRC522_VERSIONS:
                raise RFIDError(
                    f"RFID reader (CS {self._mfrc_args['device']}) not responding, version register = {version!r}"
                )
            return int(version)

        try:
            version = await self._run_blocking(_mfrc_setup, self._mfrc_lock)
        except Exception:
            self._mfrc = None
            logger.exception(
                "%s: RFID setup failed (bus=%s, cs=%s)",
                self.name,
                self._mfrc_args["bus"],
                self._mfrc_args["device"],
            )
            return False

        self._last_heartbeat_at = time.monotonic()
        self._last_rfid_problem = None
        self._tag_present = False
        self._absent_polls = 0
        logger.info(
            "%s: RFID setup successful (bus=%s, cs=%s, version=0x%02X)",
            self.name,
            self._mfrc_args["bus"],
            self._mfrc_args["device"],
            version,
        )
        return True

    async def shutdown(self) -> None:
        """Release the SPI device (program exit)."""
        mfrc, self._mfrc = self._mfrc, None
        if mfrc is not None:
            try:
                mfrc.spi.close()
            except Exception as exc:
                logger.warning("%s: error closing SPI device: %s", self.name, exc)
            else:
                logger.info("%s: SPI closed", self.name)
        else:
            logger.debug("%s: shutdown skipped (SPI device not initialised)", self.name)

    # ------------------------------------------------------------------ low-level RFID access

    def _read_single_block_sync(
        self,
        mfrc: MFRC522,
        uid: Sequence[int],
        block_num: int,
        key: list[int],
    ) -> list[int]:
        auth_status = mfrc.MFRC522_Auth(mfrc.PICC_AUTHENT1A, block_num, key, uid)
        if auth_status != mfrc.MI_OK:
            raise RFIDError(f"auth failed on block {block_num} (status={auth_status})")

        block_data = mfrc.MFRC522_Read(block_num)
        if not block_data or len(block_data) < TAG_BLOCK_SIZE:
            raise RFIDError(f"block {block_num} returned too little data: {block_data!r}")

        logger.debug("%s: read block %d (%d bytes)", self.name, block_num, len(block_data))
        return list(block_data[:TAG_BLOCK_SIZE])

    def _read_tag_sync(self) -> Optional[list[int]]:
        mfrc = self._mfrc
        if mfrc is None:
            raise RFIDError("RFID reader not initialised")

        status, tag_type = mfrc.MFRC522_Request(mfrc.PICC_REQIDL)
        if status != mfrc.MI_OK:
            now = time.monotonic()
            if now - self._last_heartbeat_at >= self.heartbeat_interval_s:
                version = mfrc.Read_MFRC522(mfrc.VersionReg)
                self._last_heartbeat_at = now
                if version not in MFRC522_VERSIONS:
                    raise RFIDError(
                        f"RFID reader (CS {self._mfrc_args['device']}) health check failed, version register = {version!r}"
                    )
                logger.debug(
                    "%s: reader heartbeat ok (bus=%s, cs=%s, version=0x%02X)",
                    self.name,
                    self._mfrc_args["bus"],
                    self._mfrc_args["device"],
                    version,
                )
            return None  # no tag in the field - the normal idle case, not an error

        self._last_heartbeat_at = time.monotonic()
        status, uid = mfrc.MFRC522_Anticoll()
        if status != mfrc.MI_OK:
            raise RFIDError(f"anti-collision failed (status={status}, tag_type={tag_type!r})")

        uid_hex = ":".join(f"{b:02X}" for b in uid)
        logger.debug("%s: tag detected in field (tag_type=%r, uid=%s)", self.name, tag_type, uid_hex)

        sak = mfrc.MFRC522_SelectTag(uid)
        logger.debug("%s: selected tag uid=%s (sak=%r)", self.name, uid_hex, sak)
        try:
            block8 = self._read_single_block_sync(
                mfrc, uid, TAG_BLOCK_LOW, DEFAULT_MIFARE_KEY
            )
            block9 = self._read_single_block_sync(
                mfrc, uid, TAG_BLOCK_HIGH, DEFAULT_MIFARE_KEY
            )
        finally:
            mfrc.MFRC522_StopCrypto1()

        return block8 + block9

    def _clear_problem_if_needed(self) -> None:
        if self._last_rfid_problem is not None:
            logger.info("%s: RFID read problem cleared (was: %s)", self.name, self._last_rfid_problem)
            self._last_rfid_problem = None

    async def read_rfid(self) -> Optional[RequestedValues]:
        """Read and decode blocks 8 and 9 from the RFID tag, or return None if no valid tag is in field."""
        try:
            raw_data = await self._run_blocking(self._read_tag_sync, self._mfrc_lock)
            if raw_data is None:
                self._clear_problem_if_needed()
                if self._tag_present:
                    self._tag_present = False
                    logger.info("%s: tag removed from field", self.name)
                return None
            logger.debug("%s: raw RFID data = %r", self.name, raw_data)
            values = RequestedValues.from_tag_bytes(raw_data[:24])
        except (RFIDError, TagDataError, Exception) as exc:
            message = str(exc) or repr(exc)
            if message != self._last_rfid_problem:  # don't repeat the same warning every tick
                if isinstance(exc, (RFIDError, TagDataError)):
                    logger.warning("%s: RFID read problem: %s", self.name, message)
                else:
                    logger.exception("%s: unexpected RFID read error: %s", self.name, message)
                self._last_rfid_problem = message
            return None

        self._clear_problem_if_needed()
        if not self._tag_present:
            self._tag_present = True
            logger.info(
                "%s: tag read (robot_id=%r, voltage=%.3fV, current=%.3fA, cutoff=%.3fA, start=%d)",
                self.name,
                values.robot_id,
                values.voltage_v,
                values.current_a,
                values.cutoff_a,
                values.start,
            )
        else:
            logger.debug(
                "%s: tag still present (robot_id=%r, start=%d)",
                self.name,
                values.robot_id,
                values.start,
            )
        return values

    async def _tag_removed(self) -> bool:
        """Poll the reader; True once no tag was seen for ``tag_absent_polls`` polls in a row."""
        values = await self.read_rfid()
        if values is None and self._last_rfid_problem is None:
            self._absent_polls += 1
            logger.debug(
                "%s: no tag in field (%d/%d absent polls)",
                self.name,
                self._absent_polls,
                self.tag_absent_polls,
            )
        else:
            if self._absent_polls > 0:
                logger.debug("%s: absent poll counter reset (was %d)", self.name, self._absent_polls)
            self._absent_polls = 0
        removed = self._absent_polls >= self.tag_absent_polls
        if removed:
            logger.debug("%s: tag confirmed removed after %d absent polls", self.name, self._absent_polls)
        return removed
