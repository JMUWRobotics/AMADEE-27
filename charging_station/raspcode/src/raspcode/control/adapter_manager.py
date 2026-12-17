"""One charging adapter = one DPM86XX buck converter on the RS-485 bus.

RFID reading is separated into ``control/rfid_manager.py`` and bridged via
``drivers/nfc_interface.py`` and ``control/comm_manager.py``.

State machine, advanced by one ``step()`` per control tick::

    OFF --setup--> IDLE --set_pilot_mode()--> PILOT (V_req, pilot_current_a)
                    ^                          |  ^
                    | stop_and_release()       |  | set_pilot_mode() (Phase 3 undock via protocol)
                    |                          v  |
                    +--------------------- CHARGING <-- SET_VALUES <-- REQUESTING <-- start_charging()
    any state --error--> ERROR --retry setup--> IDLE

Error policy: low-level I/O methods raise; ``step()`` is the single place that
catches. During an active connection phase, emergency-off / fail-safe drops the
adapter into ``PILOT`` mode (``V_req``, ``pilot_current_a``); outside a connection
phase (or if ``PILOT`` mode itself fails), it switches the output completely off.
"""

from __future__ import annotations

import asyncio
import contextlib
import logging
import math
import time
from dataclasses import dataclass
from enum import IntEnum
from typing import Callable, Optional, Sequence, TypeVar

from raspcode.drivers.dpm86xx import (
    BaudRate,
    DPM86XXConfig,
    DPM86XXDevice,
    DPM86XXError,
    Protocol,
    RegulationMode,
    SaveSlot,
)

logger = logging.getLogger(__name__)

T = TypeVar("T")

TAG_DATA_BLOCK = 8  
TAG_BLOCK_SIZE = 16
DATA_BLOCK_SIZE = 24  # 16 bytes for robot ID + 8 bytes for voltage/current/cutoff/start/checksum

# DPM86XX wire resolution: 0.01 V / 0.001 A
_V_RESOLUTION = 0.01
_I_RESOLUTION = 0.001


class AdapterState(IntEnum):
    OFF = 0
    IDLE = 1
    PILOT = 2       # output ON at V_req and pilot_current_a (docking check & arc-free undocking)
    REQUESTING = 3
    SET_VALUES = 4
    CHARGING = 5
    ERROR = 6       # output off, retrying setup periodically


class AdapterError(RuntimeError):
    """Adapter-level failure that must put the adapter into the ERROR state."""


class TagDataError(ValueError):
    """The RFID tag or request data could not be parsed or is out of range."""


@dataclass(frozen=True, slots=True)
class RequestedValues:
    """Charging request parameters (from WiFi payload or 16-byte RFID tag block 4).

    Layout: [0:15] robot id, [16:17] voltage mV, [18:19] max current mA,
    [20:21] cutoff current mA (all big-endian uint16), [22] start type,
    [23] checksum = sum(bytes 0..23) % 256.
    """
    robot_id: str
    voltage_v: float
    current_a: float
    cutoff_a: float = 0.0
    start: int = 0

    @classmethod
    def from_tag_bytes(cls, data: Optional[Sequence[int]]) -> "RequestedValues":
        if not data or len(data) < DATA_BLOCK_SIZE:
            raise TagDataError(f"tag returned too little data: {data!r}")
        raw = bytes(data[:DATA_BLOCK_SIZE])

        calculated = sum(raw[:23]) % 256
        if calculated != raw[23]:
            raise TagDataError(
                f"checksum mismatch (calculated {calculated}, stored {raw[23]}): {raw.hex()}"
            )
        return cls(
            robot_id = (
                bytes(raw[0:16])
                .decode("utf-8", errors="replace")
                .strip()
            ),
            voltage_v = ((raw[16] * 256) + raw[17])/1000,
            current_a = ((raw[18] * 256) + raw[19])/1000,
            cutoff_a = ((raw[20] * 256) + raw[21])/1000,
            start = raw[22],
        )
    from_bytes = from_tag_bytes

    @property
    def power_w(self) -> float:
        return self.voltage_v * self.current_a

    def validate(self, max_voltage_v: float, max_current_a: float) -> None:
        """Reject requests the hardware must never be asked for."""
        if not math.isfinite(self.voltage_v) or not 0 < self.voltage_v <= max_voltage_v:
            raise TagDataError(f"voltage {self.voltage_v} V outside (0, {max_voltage_v}] V")
        if not math.isfinite(self.current_a) or not 0 < self.current_a <= max_current_a:
            raise TagDataError(f"current {self.current_a} A outside (0, {max_current_a}] A")

    def __str__(self) -> str:
        return (
            "=================== Requested Values =====================\n"
            f"Robot ID:          #{self.robot_id}\n"
            f"Voltage:           {self.voltage_v:.3f} V\n"
            f"Max. current:      {self.current_a:.3f} A\n"
            f"Max. power:        {self.power_w:.1f} W\n"
            f"Cutoff current:    {self.cutoff_a:.3f} A\n"
            f"Start type:        {self.start}\n"
            "=========================================================="
        )


class AdapterManager:
    def __init__(
        self,
        *,
        dpm_tty_port: str,
        dpm_baud_rate: BaudRate,
        dpm_address: int,
        dpm_stale_time: float,
        dpm_max_voltage: float,
        dpm_max_current: float,
        dpm_lock: asyncio.Lock,
        pilot_current_a: float = 0.1,
        aruco_ids: Optional[Sequence[int]] = None,
        adapter_transforms: Optional[Sequence[Sequence[float]]] = None,
        tolerance: float = 0.01,
        limit_margin: float = 0.05,
        limit_settling_time_s: float = 5.0,
        pilot_settling_time_s: float = 1.0,
        contact_confirm_delay_s: float = 0.15,
        max_setpoint_attempts: int = 3,
        error_retry_s: float = 10.0,
    ) -> None:
        if (
            not math.isfinite(dpm_max_voltage)
            or not math.isfinite(dpm_max_current)
            or dpm_max_voltage <= 0
            or dpm_max_current <= 0
        ):
            raise ValueError("DPM maximum voltage and current must be finite and positive")
        if not math.isfinite(pilot_current_a) or not 0 < pilot_current_a <= dpm_max_current:
            raise ValueError(f"pilot_current_a must be in (0, {dpm_max_current}], got {pilot_current_a!r}")
        if not math.isfinite(dpm_stale_time) or dpm_stale_time <= 0:
            raise ValueError("dpm_stale_time must be finite and positive")
        if not math.isfinite(tolerance) or not 0 <= tolerance < 1:
            raise ValueError("tolerance must be finite and in [0, 1)")
        if not math.isfinite(limit_margin) or limit_margin < 0:
            raise ValueError("limit_margin must be finite and non-negative")
        if not math.isfinite(limit_settling_time_s) or limit_settling_time_s < 0:
            raise ValueError("limit_settling_time_s must be finite and non-negative")
        if not math.isfinite(pilot_settling_time_s) or pilot_settling_time_s < 0:
            raise ValueError("pilot_settling_time_s must be finite and non-negative")
        if not math.isfinite(contact_confirm_delay_s) or contact_confirm_delay_s < 0:
            raise ValueError("contact_confirm_delay_s must be finite and non-negative")
        if max_setpoint_attempts < 1 or not math.isfinite(error_retry_s) or error_retry_s < 0:
            raise ValueError("invalid state-machine timing / retry parameter")

        parsed_aruco_ids = [int(dpm_address)] if aruco_ids is None else [int(aid) for aid in aruco_ids]
        if not parsed_aruco_ids:
            raise ValueError("aruco_ids must not be empty")
        if adapter_transforms is None:
            parsed_transforms: list[tuple[float, ...]] = [
                (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0) for _ in parsed_aruco_ids
            ]
        else:
            parsed_transforms = [tuple(float(v) for v in tf) for tf in adapter_transforms]
        if len(parsed_transforms) != len(parsed_aruco_ids):
            raise ValueError("adapter_transforms must have the same length as aruco_ids")
        for tf in parsed_transforms:
            if len(tf) != 7 or not all(math.isfinite(v) for v in tf):
                raise ValueError("each adapter_transform needs 7 finite numbers (x, y, z, qx, qy, qz, qw)")

        self.dpm_max_voltage = dpm_max_voltage
        self.dpm_max_current = dpm_max_current
        self.pilot_current_a = float(pilot_current_a)
        self.aruco_ids = parsed_aruco_ids
        self.adapter_transforms = parsed_transforms
        self.stale_time = dpm_stale_time
        self.tolerance = tolerance
        self.limit_margin = limit_margin
        self.limit_settling_time_s = float(limit_settling_time_s)
        self.pilot_settling_time_s = float(pilot_settling_time_s)
        self.contact_confirm_delay_s = float(contact_confirm_delay_s)
        self.max_setpoint_attempts = max_setpoint_attempts
        self.error_retry_s = error_retry_s

        self._dpm_lock = dpm_lock
        self._defaults_saved = False

        dpm_cfg = DPM86XXConfig(
            port=dpm_tty_port,
            baud_rate=dpm_baud_rate,
            address=dpm_address,
            protocol=Protocol.SIMPLE,
            stale_time=dpm_stale_time,
        )
        self.dpm_device = DPM86XXDevice(dpm_cfg, name=f"DPM8624-{dpm_address}")

        self.state = AdapterState.OFF
        self.requested_values: Optional[RequestedValues] = None
        self.request_source: Optional[str] = None
        self._busy = asyncio.Lock()

        # state-machine bookkeeping
        self._attempts = 0
        self._pilot_since: float = 0.0
        self._limit_violation_since: Optional[float] = None
        self._paused_from_charging: bool = False
        self._error_since = 0.0
        self._output_off_confirmed = False

        self._set_voltage: float = 0.0
        self._set_current: float = 0.0
        self._allocated_power_w: Optional[float] = None

    # ------------------------------------------------------------------ properties

    @property
    def output_voltage_v(self) -> Optional[float]:
        return self.dpm_device.state.voltage_measured

    @property
    def output_current_a(self) -> Optional[float]:
        return self.dpm_device.state.current_measured

    @property
    def dpm_address(self) -> int:
        return self.dpm_device.address

    @property
    def name(self) -> str:
        return f"adapter-{self.dpm_address}"

    @property
    def requested_power_w(self) -> float:
        return self.requested_values.power_w if self.requested_values else 0.0

    @property
    def pilot_power_w(self) -> float:
        """Power reserved while this adapter is in PILOT mode (V_req * pilot_current_a)."""
        if self.state is AdapterState.PILOT:
            return self._set_voltage * self._set_current
        return 0.0

    @property
    def set_voltage_v(self) -> float:
        return self._set_voltage

    @property
    def set_current_a(self) -> float:
        return self._set_current

    @property
    def paused_from_charging(self) -> bool:
        """True if full charging was temporarily paused into PILOT mode (e.g. LOW_BATTERY or 0 W budget)."""
        return self._paused_from_charging and self.state is AdapterState.PILOT

    @property
    def in_connection_phase(self) -> bool:
        """True while a rover session is active on this adapter (docking, charging, or undocking)."""
        return (
            self.requested_values is not None
            and self.state in (
                AdapterState.PILOT,
                AdapterState.REQUESTING,
                AdapterState.SET_VALUES,
                AdapterState.CHARGING,
            )
        )

    @property
    def committed_power_w(self) -> float:
        if self.state is AdapterState.PILOT:
            return self.pilot_power_w
        if self.state in (AdapterState.SET_VALUES, AdapterState.CHARGING):
            return self.requested_power_w
        return 0.0

    # ------------------------------------------------------------------ blocking I/O helper

    async def _run_blocking(self, func: Callable[[], T], lock: asyncio.Lock) -> T:
        """Run blocking RS-485 bus I/O in a worker thread while holding the bus lock."""
        async with lock:
            task = asyncio.ensure_future(asyncio.to_thread(func))
            try:
                return await asyncio.shield(task)
            except asyncio.CancelledError:
                await asyncio.wait({task})
                if not task.cancelled():
                    task.exception()
                raise

    # ------------------------------------------------------------------ setup / shutdown

    async def setup_device(self, new_address: Optional[int] = None) -> bool:
        """Put the DPM into a safe default state (output OFF, 0 A)."""

        def _dpm_setup() -> None:
            with self.dpm_device.api as api:
                api.set_output(False)
                api.set_power_on_default(False)
                api.set_fast_discharge(False)
                api.set_voltage_and_current(0.0, 0.0)
                if not self._defaults_saved:
                    api.save_settings(SaveSlot.M0)
                    self._defaults_saved = True
                if new_address is not None:
                    api.set_slave_address(new_address)
                    self.dpm_device.config.address = new_address

        try:
            await self._run_blocking(_dpm_setup, self._dpm_lock)
        except Exception:
            logger.exception("%s: setup failed", self.name)
            self._enter_error()
            return False

        self.requested_values = None
        self._allocated_power_w = None
        self._paused_from_charging = False
        self._set_voltage = 0.0
        self._set_current = 0.0
        self._set_state(AdapterState.IDLE)
        logger.info("%s: initialised to safe default state", self.name)
        return True

    async def shutdown(self) -> None:
        """Switch the output off on program exit."""
        try:
            await self.set_output_state(False)
        except Exception:
            logger.critical("%s: could not disable output during shutdown!", self.name, exc_info=True)
        self.requested_values = None
        self._set_state(AdapterState.OFF)

    # ------------------------------------------------------------------ DPM access

    async def set_output_state(self, enabled: bool) -> None:
        """Switch the DPM output on/off. Raises on communication failure."""

        def _apply() -> None:
            with self.dpm_device.api as api:
                api.set_output(enabled)
                if not enabled:
                    api.set_voltage_and_current(0.0, 0.0)

        await self._run_blocking(_apply, self._dpm_lock)
        logger.info("%s: output %s", self.name, "ON" if enabled else "OFF")

    async def _apply_setpoints(self, voltage_v: float, current_a: float) -> None:
        """Program voltage and current limit after checking hardware limits."""
        if not 0 < voltage_v <= self.dpm_max_voltage:
            raise AdapterError(f"voltage {voltage_v:.2f} V exceeds limit {self.dpm_max_voltage} V")
        if not 0 < current_a <= self.dpm_max_current:
            raise AdapterError(f"current {current_a:.3f} A exceeds limit {self.dpm_max_current} A")

        def _apply() -> None:
            with self.dpm_device.api as api:
                api.set_voltage_and_current(voltage_v, current_a)

        await self._run_blocking(_apply, self._dpm_lock)
        logger.info(
            "%s: set-points %.2f V / %.3f A (%.1f W)",
            self.name,
            voltage_v,
            current_a,
            voltage_v * current_a,
        )

    async def read_dpm_state(self) -> bool:
        """Refresh ``dpm_device.state``. Returns False on failure."""
        try:
            await self._run_blocking(self.dpm_device.update_state, self._dpm_lock)
            return True
        except (DPM86XXError, OSError) as exc:
            logger.warning("%s: DPM read failed: %s", self.name, exc)
            return False

    # ------------------------------------------------------------------ checks on cached DPM state

    def _require_request(self) -> RequestedValues:
        if self.requested_values is None:
            raise AdapterError("no charging request available")
        return self.requested_values

    def _close(self, actual: Optional[float], expected: float, abs_tol: float) -> bool:
        return actual is not None and math.isclose(
            actual, expected, rel_tol=self.tolerance, abs_tol=abs_tol
        )

    def setpoints_match_request(self) -> bool:
        """True if the DPM reports the requested voltage / current limit."""
        state = self.dpm_device.state
        return (
            self._close(state.voltage_set, self._set_voltage, _V_RESOLUTION)
            and self._close(state.current_set, self._set_current, _I_RESOLUTION)
        )

    def output_within_limits(self) -> bool:
        """True if the measured output does not exceed the programmed limits."""
        s = self.dpm_device.state
        if None in (s.voltage_set, s.current_set, s.voltage_measured, s.current_measured):
            return False
        if s.voltage_measured < 0 or s.current_measured < -_I_RESOLUTION:
            return False
        return (
            s.voltage_measured <= s.voltage_set * (1 + self.limit_margin) + _V_RESOLUTION
            and s.current_measured <= s.current_set * (1 + self.limit_margin) + _I_RESOLUTION
        )

    def output_within_hardware_limits(self) -> bool:
        """True if the measured output does not exceed the adapter's hard hardware limits."""
        s = self.dpm_device.state
        if None in (s.voltage_measured, s.current_measured):
            return False
        if s.voltage_measured < 0 or s.current_measured < -_I_RESOLUTION:
            return False
        return (
            s.voltage_measured <= self.dpm_max_voltage * (1 + self.limit_margin) + _V_RESOLUTION
            and s.current_measured <= self.dpm_max_current * (1 + self.limit_margin) + _I_RESOLUTION
        )

    def _check_output_limits(self, mode: str) -> None:
        """Supervise measured output against hardware limits (immediate) and set-points (with settling time)."""
        s = self.dpm_device.state
        if not self.output_within_hardware_limits():
            raise AdapterError(
                f"measured {mode} output ({s.voltage_measured} V / {s.current_measured} A) exceeds hardware limits"
            )

        if self.output_within_limits():
            if self._limit_violation_since is not None:
                elapsed = time.monotonic() - self._limit_violation_since
                logger.info(
                    "%s: measured %s output settled back within limits (%.2f V / %.3f A) after %.1f s",
                    self.name,
                    mode,
                    s.voltage_measured,
                    s.current_measured,
                    elapsed,
                )
                self._limit_violation_since = None
            return

        if self.limit_settling_time_s <= 0:
            raise AdapterError(
                f"measured {mode} output ({s.voltage_measured} V / {s.current_measured} A) exceeds limits"
            )

        now = time.monotonic()
        if self._limit_violation_since is None:
            self._limit_violation_since = now
            logger.warning(
                "%s: measured %s output (%.2f V / %.3f A) exceeds set-points (%.2f V / %.3f A); "
                "allowing up to %.1f s settling time",
                self.name,
                mode,
                s.voltage_measured,
                s.current_measured,
                s.voltage_set,
                s.current_set,
                self.limit_settling_time_s,
            )
            return

        elapsed = now - self._limit_violation_since
        if elapsed < self.limit_settling_time_s:
            logger.debug(
                "%s: waiting for %s output to settle (%.2f V / %.3f A, %.1f/%.1f s)",
                self.name,
                mode,
                s.voltage_measured,
                s.current_measured,
                elapsed,
                self.limit_settling_time_s,
            )
            return

        raise AdapterError(
            f"measured {mode} output ({s.voltage_measured} V / {s.current_measured} A) "
            f"exceeded limits for {elapsed:.1f} s (settling time {self.limit_settling_time_s:.1f} s)"
        )

    # ------------------------------------------------------------------ Protocol Control API (for CommManager)

    async def _enter_pilot_locked(
        self,
        values: RequestedValues,
        pilot_a: Optional[float] = None,
        reason: Optional[str] = None,
    ) -> None:
        """Program target voltage and pilot_current_a and switch output ON (caller holds ``self._busy``)."""
        pilot_current = self.pilot_current_a if pilot_a is None else float(pilot_a)
        pilot_current = min(pilot_current, values.current_a, self.dpm_max_current)

        await self._apply_setpoints(values.voltage_v, pilot_current)
        await self.set_output_state(True)

        self._set_voltage = values.voltage_v
        self._set_current = pilot_current
        self._allocated_power_w = None
        self._pilot_since = time.monotonic()
        self._limit_violation_since = None
        if reason:
            logger.warning(
                "%s: switched to PILOT mode (%.2f V / %.3f A) - %s",
                self.name,
                values.voltage_v,
                pilot_current,
                reason,
            )
        self._set_state(AdapterState.PILOT)

    async def set_pilot_mode(
        self,
        values: RequestedValues,
        pilot_a: Optional[float] = None,
        source: str = "comm",
    ) -> None:
        """Set target voltage and small pilot current (defined in system.yaml) and turn output ON.

        Used in:
          * Phase 1 (RESERVED): probe voltage/current ready to detect docking without contact arcing.
          * Phase 3 (COMPLETE): throttle current down before the rover undocks.
        """
        async with self._busy:
            if self.state in (AdapterState.OFF, AdapterState.ERROR):
                raise AdapterError(f"cannot enter PILOT mode from state {self.state.name}")
            values.validate(self.dpm_max_voltage, self.dpm_max_current)

            self.requested_values = values
            self.request_source = source
            self._paused_from_charging = False

            try:
                await self._enter_pilot_locked(values, pilot_a=pilot_a)
            except Exception:
                await self._hard_fail_safe()
                raise

    def _sample_shows_contact(self, threshold: float) -> bool:
        """True iff cached DPM telemetry shows active output, settled voltage, and pilot current >= threshold."""
        s = self.dpm_device.state
        if s.current_measured is None or s.voltage_measured is None:
            return False
        if not s.output_enabled:
            return False
        v_ref = s.voltage_set if s.voltage_set is not None else self._set_voltage
        if v_ref <= 0:
            return False
        max_v = v_ref * (1 + self.limit_margin) + _V_RESOLUTION
        if not (0 <= s.voltage_measured <= max_v):
            return False
        return s.current_measured >= threshold

    async def check_rover_connected(self, current_threshold_a: Optional[float] = None) -> bool:
        """Verify physical electrical contact with the rover while in PILOT mode.

        Waits for the PILOT turn-on capacitor-charging transient to settle, then verifies
        across two consecutive samples that the output is enabled, measured voltage is
        within settled set-point bounds, and measured pilot current exceeds ``threshold``.
        """
        if self.state is not AdapterState.PILOT:
            logger.info("%s: contact check rejected (adapter state=%s, expected PILOT)", self.name, self.state.name)
            return False

        if self.pilot_settling_time_s > 0 and self._pilot_since > 0:
            remaining = self.pilot_settling_time_s - (time.monotonic() - self._pilot_since)
            if remaining > 0:
                await asyncio.sleep(remaining)

        async with self._busy:
            if self.state is not AdapterState.PILOT:
                return False
            if self.pilot_settling_time_s > 0 and self._pilot_since > 0:
                remaining = self.pilot_settling_time_s - (time.monotonic() - self._pilot_since)
                if remaining > 0:
                    await asyncio.sleep(remaining)

            threshold = (
                min(0.02, 0.2 * self.pilot_current_a)
                if current_threshold_a is None
                else float(current_threshold_a)
            )

            if not await self.read_dpm_state():
                return False
            first_ok = self._sample_shows_contact(threshold)
            s = self.dpm_device.state
            if not first_ok:
                logger.info(
                    "%s: contact check -> connected=False (V=%s V, I=%s A, threshold=%.3f A, out=%s, mode=%s)",
                    self.name,
                    f"{s.voltage_measured:.2f}" if s.voltage_measured is not None else "None",
                    f"{s.current_measured:.3f}" if s.current_measured is not None else "None",
                    threshold,
                    s.output_enabled,
                    s.regulation_mode.name if s.regulation_mode is not None else "None",
                )
                return False

            if self.contact_confirm_delay_s > 0:
                await asyncio.sleep(self.contact_confirm_delay_s)
                if self.state is not AdapterState.PILOT or not await self.read_dpm_state():
                    return False

            connected = self._sample_shows_contact(threshold)
            s = self.dpm_device.state
            logger.info(
                "%s: contact check -> connected=%s (V=%s V, I=%s A, threshold=%.3f A, out=%s, mode=%s)",
                self.name,
                connected,
                f"{s.voltage_measured:.2f}" if s.voltage_measured is not None else "None",
                f"{s.current_measured:.3f}" if s.current_measured is not None else "None",
                threshold,
                s.output_enabled,
                s.regulation_mode.name if s.regulation_mode is not None else "None",
            )
            return connected

    async def start_charging(self, source: str = "comm") -> None:
        """Transition from PILOT (or IDLE) into power-allocated CHARGING (Phase 2)."""
        async with self._busy:
            if self.requested_values is None:
                raise AdapterError("cannot start charging without requested_values")
            if self.state not in (AdapterState.PILOT, AdapterState.IDLE, AdapterState.REQUESTING):
                raise AdapterError(f"cannot start charging in state {self.state.name}")
            self.request_source = source
            self._allocated_power_w = None
            self._paused_from_charging = False
            self._attempts = 0
            logger.info("%s: ramping up to full charge (%s)\n%s", self.name, source, self.requested_values)
            self._set_state(AdapterState.REQUESTING)

    async def start_request(self, values: RequestedValues, source: str = "comm") -> None:
        """Start a full charge request directly from IDLE."""
        async with self._busy:
            if self.state is not AdapterState.IDLE:
                raise AdapterError(f"cannot start a request in state {self.state.name}")
            values.validate(self.dpm_max_voltage, self.dpm_max_current)
            self.requested_values = values
            self.request_source = source
            self._allocated_power_w = None
            self._paused_from_charging = False
            self._set_state(AdapterState.REQUESTING)

    async def stop_and_release(self) -> None:
        """Switch DPM output OFF (0 A) and return adapter to IDLE (Phase 4 / Session End)."""
        async with self._busy:
            self._paused_from_charging = False
            if self.state not in (AdapterState.OFF, AdapterState.ERROR):
                try:
                    await self.set_output_state(False)
                except Exception:
                    await self._hard_fail_safe()
                    raise
                self.requested_values = None
                self._allocated_power_w = None
                self.request_source = None
                self._set_voltage = 0.0
                self._set_current = 0.0
                self._set_state(AdapterState.IDLE)

    # Backwards-compatible alias
    release_request = stop_and_release

    # ------------------------------------------------------------------ state machine

    def _set_state(self, new_state: AdapterState) -> None:
        if new_state is not self.state:
            logger.info("%s: %s -> %s", self.name, self.state.name, new_state.name)
            self.state = new_state
            self._limit_violation_since = None

    def _enter_error(self, output_off: bool = False) -> None:
        self._error_since = time.monotonic()
        self._output_off_confirmed = output_off
        self._set_state(AdapterState.ERROR)

    async def _hard_fail_safe(self) -> None:
        """Unconditionally switch output OFF and enter ERROR (used outside connection phase or if PILOT fails)."""
        self.requested_values = None
        self._allocated_power_w = None
        self._paused_from_charging = False
        self._set_voltage = 0.0
        self._set_current = 0.0
        confirmed = False
        try:
            await self.set_output_state(False)
            confirmed = True
        except Exception:
            logger.critical("%s: FAILED to disable output - retrying every tick", self.name, exc_info=True)
        self._enter_error(output_off=confirmed)

    async def _fail_safe(self) -> None:
        """Emergency fallback on unexpected error.

        During a connection phase (unless PILOT mode itself faulted), drops into PILOT mode
        so the connected rover stays on safe pilot current. Otherwise switches output OFF.
        """
        if self.in_connection_phase and self.state is not AdapterState.PILOT and self.requested_values is not None:
            try:
                self._paused_from_charging = False
                await self._enter_pilot_locked(self.requested_values, reason="emergency fail-safe")
                return
            except Exception:
                logger.critical(
                    "%s: failed to enter PILOT mode during fail-safe - switching output OFF",
                    self.name,
                    exc_info=True,
                )
        await self._hard_fail_safe()

    async def emergency_off(self, reason: str = "emergency_off") -> None:
        """Emergency off: enters PILOT mode if in a connection phase, otherwise switches output OFF."""
        async with self._busy:
            self._paused_from_charging = False
            if self.in_connection_phase and self.requested_values is not None:
                try:
                    await self._enter_pilot_locked(self.requested_values, reason=f"emergency off: {reason}")
                    return
                except Exception:
                    logger.critical(
                        "%s: emergency_off PILOT fallback failed (%s) - switching output OFF",
                        self.name,
                        reason,
                        exc_info=True,
                    )
                    await self._hard_fail_safe()
                    raise
            await self.set_output_state(False)

    async def pause(self, reason: str) -> None:
        """Switch active charging ports into PILOT mode (e.g. LOW_BATTERY or 0 W budget)."""
        async with self._busy:
            await self._pause_locked(reason)

    async def resume_after_pause(self) -> None:
        """Resume full charging (-> REQUESTING) if this adapter was paused into PILOT mode."""
        async with self._busy:
            if self.state is AdapterState.PILOT and self._paused_from_charging and self.requested_values is not None:
                self._paused_from_charging = False
                self._allocated_power_w = None
                self._attempts = 0
                logger.info("%s: resuming charge from PILOT mode", self.name)
                self._set_state(AdapterState.REQUESTING)

    async def force_off(self, reason: str) -> None:
        """Emergency off alias: switches to PILOT mode during a connection phase, or output OFF otherwise."""
        await self.emergency_off(reason)

    async def _pause_locked(self, reason: str) -> None:
        if self.state not in (AdapterState.REQUESTING, AdapterState.SET_VALUES, AdapterState.CHARGING):
            return
        req = self.requested_values
        if req is None:
            try:
                await self.set_output_state(False)
            except Exception:
                await self._hard_fail_safe()
                return
            self._set_state(AdapterState.IDLE)
            return
        try:
            self._paused_from_charging = True
            await self._enter_pilot_locked(req, reason=f"paused ({reason})")
        except Exception:
            await self._hard_fail_safe()

    async def step(self, *, allow_start: bool = True) -> None:
        """Advance the state machine by one tick."""
        async with self._busy:
            await self._step_locked(allow_start)

    async def _step_locked(self, allow_start: bool) -> None:
        try:
            match self.state:
                case AdapterState.OFF:
                    pass
                case AdapterState.IDLE:
                    pass
                case AdapterState.PILOT:
                    await self._step_pilot()
                case AdapterState.REQUESTING:
                    await self._step_requesting(allow_start)
                case AdapterState.SET_VALUES:
                    await self._step_set_values()
                case AdapterState.CHARGING:
                    await self._step_charging()
                case AdapterState.ERROR:
                    await self._step_error()
        except asyncio.CancelledError:
            with contextlib.suppress(Exception):
                await asyncio.shield(self._fail_safe())
            raise
        except Exception:
            logger.exception("%s: error in state %s - failing safe", self.name, self.state.name)
            await self._fail_safe()

    async def _step_pilot(self) -> None:
        """Supervise output safety in PILOT mode without triggering CV cutoff."""
        read_ok = await self.read_dpm_state()
        s = self.dpm_device.state
        if not read_ok:
            if s.is_stale(self.stale_time):
                raise AdapterError(f"no fresh DPM data for more than {self.stale_time} s")
            return
        if None in (s.voltage_set, s.current_set, s.voltage_measured, s.current_measured):
            return
        self._check_output_limits("pilot")

    async def _step_requesting(self, allow_start: bool) -> None:
        req = self._require_request()
        if not allow_start or self._allocated_power_w == 0.0:
            return

        target_voltage = req.voltage_v
        target_current = min(req.current_a, self.dpm_max_current)
        if target_current < (_I_RESOLUTION / 2):
            self._allocated_power_w = 0.0
            return
        self._attempts = 0
        await self._apply_setpoints(target_voltage, target_current)
        self._set_voltage = target_voltage
        self._set_current = target_current
        self._attempts = 0
        self._set_state(AdapterState.SET_VALUES)

    async def _step_set_values(self) -> None:
        if not await self.read_dpm_state():
            if self.dpm_device.state.is_stale(self.stale_time):
                raise AdapterError(f"no fresh DPM data for more than {self.stale_time} s")
            return

        if self.setpoints_match_request():
            await self.set_output_state(True)
            self._set_state(AdapterState.CHARGING)
            return

        self._attempts += 1
        if self._attempts >= self.max_setpoint_attempts:
            raise AdapterError("DPM did not accept the allocated set-points")
        await self._apply_setpoints(self._set_voltage, self._set_current)

    async def reset_set_values(self, set_power: float) -> None:
        async with self._busy:
            await self._reset_set_values_locked(set_power)

    async def _reset_set_values_locked(self, set_power: float) -> None:
        # Never overwrite PILOT current with full-charge allocation!
        if self.state is AdapterState.PILOT:
            return
        req = self._require_request()
        if not math.isfinite(set_power) or set_power < 0:
            raise AdapterError(f"invalid power allocation: {set_power!r} W")

        allocated_power = min(float(set_power), req.power_w)
        target_voltage = req.voltage_v
        target_current = allocated_power / target_voltage
        target_current = min(target_current, req.current_a, self.dpm_max_current)

        target_current = math.floor(target_current / _I_RESOLUTION + 1e-12) * _I_RESOLUTION
        self._allocated_power_w = allocated_power

        if target_current < (_I_RESOLUTION / 2):
            self._allocated_power_w = 0.0
            if self.state in (AdapterState.SET_VALUES, AdapterState.CHARGING):
                await self._pause_locked("power allocation is zero or below DPM resolution")
            return

        same_target = (
            math.isclose(self._set_voltage, target_voltage, abs_tol=_V_RESOLUTION / 2)
            and math.isclose(self._set_current, target_current, abs_tol=_I_RESOLUTION / 2)
        )
        if same_target and self.state in (AdapterState.SET_VALUES, AdapterState.CHARGING):
            return

        if self.state is AdapterState.CHARGING:
            self._set_state(AdapterState.REQUESTING)

        await self._apply_setpoints(target_voltage, target_current)
        self._set_voltage = target_voltage
        self._set_current = target_current
        self._attempts = 0
        self._set_state(AdapterState.SET_VALUES)

    async def _step_charging(self) -> None:
        read_ok = await self.read_dpm_state()
        s = self.dpm_device.state
        if not read_ok:
            if s.is_stale(self.stale_time):
                raise AdapterError(f"no fresh DPM data for more than {self.stale_time} s")
            return
        if s.is_stale(self.stale_time):
            raise AdapterError(f"no fresh DPM data for more than {self.stale_time} s")
        if not s.output_enabled:
            raise AdapterError("DPM output switched off unexpectedly (protection tripped?)")
        if None in (s.voltage_set, s.current_set, s.voltage_measured, s.current_measured):
            raise AdapterError(
                f"measured charging output ({s.voltage_measured} V / {s.current_measured} A) is incomplete"
            )
        self._check_output_limits("charging")

    async def _step_error(self) -> None:
        if not self._output_off_confirmed:
            try:
                await self.set_output_state(False)
                self._output_off_confirmed = True
            except Exception as exc:
                logger.debug("%s: output-off retry failed: %s", self.name, exc)
                return
        if time.monotonic() - self._error_since >= self.error_retry_s:
            logger.info("%s: retrying setup", self.name)
            await self.setup_device()
