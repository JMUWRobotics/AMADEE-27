"""Session Bridge & Protocol Coordinator connecting CommInterfaces to EnergyManager & AdapterManagers.

Coordinates the 4-phase low-current docking/undocking protocol across WiFi (MQTT) and NFC:
  1. ``on_charge_request``       -> Checks station state & power budget, sets adapter to PILOT mode
                                    (target voltage + ``pilot_current_a`` from system.yaml), marks slot RESERVED,
                                    and returns slot assignment + ArUco poses.
  2. ``rover_docking_complete``  -> Verifies physical contact via ``adapter.check_rover_connected()``;
                                    if connected, calls ``adapter.start_charging()`` (EnergyManager ramps current)
                                    and marks slot CHARGING.
  3. ``initiate_charge_complete`` -> Drops adapter back to PILOT mode (``pilot_current_a``) for arc-free
                                    undocking, notifies attached interfaces, and marks slot COMPLETE.
  4. ``rover_undocking_complete`` -> Calls ``adapter.stop_and_release()`` (0 V / 0 A, IDLE) and frees slot
                                    back to UNDOCKED.
  5. ``on_cancel``               -> Throttles to PILOT if actively CHARGING, or releases slot immediately
                                    if still RESERVED / already COMPLETE.
"""

from __future__ import annotations

import asyncio
import contextlib
import logging
import math
import time
from dataclasses import dataclass, field, fields
from typing import Any, Callable, Dict, List, Mapping, Optional, Tuple

from raspcode.control.adapter_manager import (
    AdapterError,
    AdapterManager,
    AdapterState as HardwareAdapterState,
    RequestedValues,
    TagDataError,
)
from raspcode.control.energy_manager import EnergyManager, allocate_max_min, allocate_proportional
from raspcode.core.system_state import State
from raspcode.drivers.comm_interface import CommInterface, ProtocolHandler, SlotPhase
from raspcode.drivers.nfc_interface import NfcInterface
from raspcode.drivers.wifi_interface import WifiInterface

logger = logging.getLogger(__name__)

_REJECT_BY_STATE: Dict[State, Tuple[str, Optional[float]]] = {
    State.BOOT: ("station_booting", 10.0),
    State.FAULT: ("station_fault", None),
    State.DEBUG: ("station_debug", None),
    State.LOW_BATTERY: ("low_battery", None),
    State.LOW_SOLAR_IDLE: ("low_solar", None),
    State.LOW_SOLAR_CHARGING: ("low_solar", None),
}

_STOP_BY_STATE: Dict[State, str] = {
    State.FAULT: "station_fault",
    State.DEBUG: "station_debug",
}

_PHASE_STATUS_TEXT: Dict[SlotPhase, str] = {
    SlotPhase.UNDOCKED: "free",
    SlotPhase.RESERVED: "reserved",
    SlotPhase.CHARGING: "charging",
    SlotPhase.COMPLETE: "completed",
}


# --------------------------------------------------------------------------
# Configuration (section ``comm:`` in system.yaml)
# --------------------------------------------------------------------------
@dataclass
class CommConfig:
    enabled: bool = True
    # MQTT broker settings (Mosquitto on the station)
    host: str = "127.0.0.1"
    port: int = 1883
    username: str = ""
    password: str = ""
    prefix: str = "charging"
    keepalive_s: int = 10
    client_id: str = "charging_station"
    handler_timeout_s: float = 4.0
    publish_status: bool = True
    # Session & power policy
    connect_retry_after_s: float = 5.0
    reject_retry_after_s: float = 30.0
    reservation_timeout_s: float = 300.0
    reservation_warning_before_s: float = 60.0
    complete_timeout_s: float = 300.0
    min_charge_power_w: float = 20.0
    # NFC fallback settings
    nfc_fallback: bool = True
    nfc_poll_interval_s: float = 0.5
    nfc_docking_interval_s: float = 20.0
    nfc_undock_interval_s: float = 20.0
    default_cutoff_a: Optional[float] = None

    @classmethod
    def from_dict(cls, data: Optional[Mapping[str, Any]]) -> "CommConfig":
        data = dict(data or {})
        allowed = {f.name for f in fields(cls)}
        unknown = sorted(set(data) - allowed)
        if unknown:
            raise ValueError(f"unknown key(s) in 'comm' section: {unknown}; allowed: {sorted(allowed)}")
        cfg = cls(**data)
        cfg.validate()
        return cfg

    def validate(self) -> None:
        for name in ("enabled", "nfc_fallback", "publish_status"):
            if not isinstance(getattr(self, name), bool):
                raise ValueError(f"comm.{name} must be true/false, got {getattr(self, name)!r}")
        if not isinstance(self.host, str) or not self.host:
            raise ValueError(f"comm.host must be a non-empty string, got {self.host!r}")
        if isinstance(self.port, bool) or not isinstance(self.port, int) or not 0 <= self.port <= 65535:
            raise ValueError(f"comm.port must be an integer in 0..65535, got {self.port!r}")
        for name in ("username", "password", "client_id"):
            if not isinstance(getattr(self, name), str):
                raise ValueError(f"comm.{name} must be a string, got {getattr(self, name)!r}")
        if (
            not isinstance(self.prefix, str)
            or not self.prefix
            or any(c in self.prefix for c in "+#")
            or self.prefix.endswith("/")
        ):
            raise ValueError(f"comm.prefix {self.prefix!r} is not a valid MQTT topic prefix")
        if isinstance(self.keepalive_s, bool) or not isinstance(self.keepalive_s, int) or self.keepalive_s <= 0:
            raise ValueError(f"comm.keepalive_s must be a positive integer, got {self.keepalive_s!r}")

        for name in (
            "handler_timeout_s",
            "connect_retry_after_s",
            "reject_retry_after_s",
            "reservation_timeout_s",
            "reservation_warning_before_s",
            "complete_timeout_s",
        ):
            value = getattr(self, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value < 0
            ):
                raise ValueError(f"comm.{name} must be a finite number >= 0, got {value!r}")

        for name in (
            "min_charge_power_w",
            "nfc_poll_interval_s",
            "nfc_docking_interval_s",
            "nfc_undock_interval_s",
        ):
            value = getattr(self, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(f"comm.{name} must be a positive number, got {value!r}")

        if self.default_cutoff_a is not None:
            value = self.default_cutoff_a
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value < 0
            ):
                raise ValueError(f"comm.default_cutoff_a must be null or a number >= 0, got {value!r}")


# --------------------------------------------------------------------------
# Active Session Record
# --------------------------------------------------------------------------
@dataclass
class ActiveSession:
    rover_id: str
    slot_id: int
    adapter: AdapterManager
    values: RequestedValues
    state: SlotPhase = SlotPhase.RESERVED
    reserved_since: float = field(default_factory=time.monotonic)
    reservation_warning_sent: bool = False
    completed_since: Optional[float] = None
    complete_source: Optional[str] = None
    last_heartbeat: float = field(default_factory=time.monotonic)
    interfaces: Dict[str, CommInterface] = field(default_factory=dict)


# --------------------------------------------------------------------------
# CommManager
# --------------------------------------------------------------------------
class CommManager(ProtocolHandler):
    def __init__(
        self,
        energy: EnergyManager,
        config: Optional[CommConfig] = None,
        get_state: Optional[Callable[[], State]] = None,
        interfaces: Optional[List[CommInterface]] = None,
    ) -> None:
        self.energy = energy
        self.cfg = config or CommConfig()
        self._get_state = get_state or (lambda: State.IDLE)

        self.adapters: Dict[int, AdapterManager] = {a.dpm_address: a for a in energy.adapters}
        self.adapter_states: Dict[int, SlotPhase] = {
            a.dpm_address: SlotPhase.UNDOCKED for a in energy.adapters
        }
        self.by_rover: Dict[str, ActiveSession] = {}
        self.by_slot: Dict[int, ActiveSession] = {}

        if interfaces is not None:
            self.interfaces = list(interfaces)
        else:
            self.interfaces = [
                WifiInterface(
                    host=self.cfg.host,
                    port=self.cfg.port,
                    username=self.cfg.username,
                    password=self.cfg.password,
                    prefix=self.cfg.prefix,
                    keepalive_s=self.cfg.keepalive_s,
                    client_id=self.cfg.client_id,
                    handler_timeout_s=self.cfg.handler_timeout_s,
                    connect_retry_after_s=self.cfg.connect_retry_after_s,
                    default_cutoff_a=self.cfg.default_cutoff_a,
                    publish_status=self.cfg.publish_status,
                )
            ]
            if self.cfg.nfc_fallback and getattr(energy, "rfid_readers", None):
                self.interfaces.append(
                    NfcInterface(
                        readers=energy.rfid_readers,
                        poll_interval_s=self.cfg.nfc_poll_interval_s,
                        docking_interval_s=self.cfg.nfc_docking_interval_s,
                        undock_interval_s=self.cfg.nfc_undock_interval_s,
                    )
                )

        for iface in self.interfaces:
            iface.set_adapter_states(self.adapter_states)

    # ------------------------------------------------------------------ Lifecycle & Gate

    async def start(self) -> None:
        """Install fail-closed power gate on EnergyManager and start all CommInterfaces."""
        logger.info(
            "Starting CommManager (interfaces=%s, slots=%s)",
            [iface.name for iface in self.interfaces],
            list(self.adapters.keys()),
        )
        self.energy.adapter_gate = self.adapter_gate
        for iface in self.interfaces:
            await iface.start(handler=self)
        logger.info("CommManager started successfully.")

    async def stop(self) -> None:
        """Stop all CommInterfaces and release any active adapter outputs."""
        logger.info("Stopping CommManager (%d active session(s))...", len(self.by_slot))
        for iface in self.interfaces:
            await iface.stop()
        for session in list(self.by_slot.values()):
            await self._abort_session(session, reason="station_shutdown")
        logger.info("CommManager stopped.")

    def adapter_gate(self, adapter: AdapterManager) -> bool:
        """Allow an adapter to output power only while it belongs to an active session."""
        session = self.by_slot.get(adapter.dpm_address)
        return session is not None and session.state in (
            SlotPhase.RESERVED,
            SlotPhase.CHARGING,
            SlotPhase.COMPLETE,
        )

    # ------------------------------------------------------------------ Periodic Supervision

    async def step(self) -> None:
        """Called every control tick by StateMachine to sync hardware events back to sessions."""
        station_state = self._get_state()
        stop_reason = _STOP_BY_STATE.get(station_state)
        now = time.monotonic()

        for session in list(self.by_slot.values()):
            adp = session.adapter
            if stop_reason is not None:
                if session.state == SlotPhase.CHARGING:
                    # Rover is physically docked: drop to PILOT mode (COMPLETE) instead of hard-cutting 0 V
                    logger.warning(
                        "Station state %s during active charge on slot %d (rover %s) -> throttling to PILOT",
                        station_state.name,
                        session.slot_id,
                        session.rover_id,
                    )
                    first_iface = next(iter(session.interfaces.values()), None)
                    if first_iface is not None:
                        await self.initiate_charge_complete(
                            interface=first_iface,
                            rover_id=session.rover_id,
                            slot_id=session.slot_id,
                            reason=stop_reason,
                        )
                elif session.state == SlotPhase.RESERVED:
                    # Not docked yet: safe to shut port off and free slot immediately
                    await self._abort_session(session, reason=stop_reason)
                continue

            if adp.state is HardwareAdapterState.ERROR:
                await self._abort_session(session, reason="adapter_fault")
                continue

            if session.state == SlotPhase.RESERVED and self.cfg.reservation_timeout_s > 0:
                elapsed = now - session.reserved_since
                remaining = self.cfg.reservation_timeout_s - elapsed
                if remaining <= 0:
                    logger.warning(
                        "Reservation timed out after %.1f s with no connection in PILOT mode "
                        "for rover %s on slot %d -> disabling port and releasing slot",
                        self.cfg.reservation_timeout_s,
                        session.rover_id,
                        session.slot_id,
                    )
                    await self._abort_session(session, reason="reservation_timeout")
                elif self.cfg.reservation_warning_before_s > 0 and not session.reservation_warning_sent:
                    warning_lead = (
                        self.cfg.reservation_warning_before_s
                        if self.cfg.reservation_warning_before_s < self.cfg.reservation_timeout_s
                        else self.cfg.reservation_timeout_s * 0.5
                    )
                    if remaining <= warning_lead:
                        session.reservation_warning_sent = True
                        logger.warning(
                            "No connection detected in PILOT mode for %.0f s on slot %d (rover %s) - "
                            "charging station will disable the port in %.0f s if no connection is established",
                            elapsed,
                            session.slot_id,
                            session.rover_id,
                            remaining,
                        )
                        self._sync_external_status(
                            session.slot_id,
                            SlotPhase.RESERVED,
                            session.rover_id,
                            event=(
                                f"{session.rover_id}: warning - no connection in PILOT mode on slot {session.slot_id}; "
                                f"port will be disabled in {int(math.ceil(remaining))} s"
                            ),
                        )

            if (
                session.state == SlotPhase.COMPLETE
                and self.cfg.complete_timeout_s > 0
                and session.completed_since is not None
                and (now - session.completed_since) >= self.cfg.complete_timeout_s
            ):
                logger.warning(
                    "Undocking timed out after %.1f s in COMPLETE (PILOT) mode for rover %s on slot %d "
                    "-> disabling port and releasing slot",
                    self.cfg.complete_timeout_s,
                    session.rover_id,
                    session.slot_id,
                )
                first_iface = next(iter(session.interfaces.values()), None)
                if first_iface is not None:
                    await self.rover_undocking_complete(
                        interface=first_iface,
                        rover_id=session.rover_id,
                        slot_id=session.slot_id,
                        reason="complete_timeout",
                    )
                else:
                    await self._abort_session(session, reason="complete_timeout")

    async def _abort_session(self, session: ActiveSession, reason: str) -> None:
        logger.warning("Aborting session for rover %s on slot %d: %s", session.rover_id, session.slot_id, reason)
        try:
            await session.adapter.stop_and_release()
        except Exception:
            logger.critical("Failed to stop adapter %s during abort", session.adapter.name, exc_info=True)
        for iface in list(session.interfaces.values()):
            if iface.name != "nfc":
                await iface.throttle_power_undocking(session.rover_id, reason=reason)
        self.adapter_states[session.slot_id] = SlotPhase.UNDOCKED
        self.by_rover.pop(session.rover_id, None)
        self.by_slot.pop(session.slot_id, None)
        self._sync_external_status(
            session.slot_id,
            SlotPhase.UNDOCKED,
            None,
            event=f"{session.rover_id}: session aborted on slot {session.slot_id} ({reason})",
        )

    # ------------------------------------------------------------------ Helpers

    @staticmethod
    def _slot_port_info(adapter: AdapterManager) -> Dict[str, Any]:
        return {
            "aruco_ids": list(adapter.aruco_ids),
            "adapter_transforms": list(adapter.adapter_transforms),
        }

    def _sync_external_status(
        self,
        slot_id: int,
        phase: SlotPhase,
        rover_id: Optional[str],
        event: Optional[str] = None,
    ) -> None:
        status_text = _PHASE_STATUS_TEXT.get(phase, "free")
        for iface in self.interfaces:
            set_slot = getattr(iface, "set_slot_status", None)
            if callable(set_slot):
                set_slot(slot_id, status_text, rover_id)
            if event:
                set_event = getattr(iface, "set_last_event", None)
                if callable(set_event):
                    set_event(event)

    def _find_session(
        self,
        rover_id: Optional[str] = None,
        slot_id: Optional[int] = None,
        interface: Optional[CommInterface] = None,
    ) -> Optional[ActiveSession]:
        if interface is not None and interface.name == "wifi":
            if rover_id is None or str(rover_id) == "":
                return None
            session = self.by_rover.get(str(rover_id))
            if session is not None and slot_id is not None and slot_id >= 0 and session.slot_id != slot_id:
                logger.warning(
                    "[wifi] Rover %s requested slot %d, but owns session on slot %d",
                    rover_id,
                    slot_id,
                    session.slot_id,
                )
                return None
            return session

        if slot_id is not None and slot_id in self.by_slot:
            return self.by_slot[slot_id]
        if rover_id is not None and str(rover_id) != "":
            return self.by_rover.get(str(rover_id))
        return None

    def _pick_free_slot(self, values: RequestedValues) -> Optional[int]:
        free = [
            a
            for addr, a in self.adapters.items()
            if self.adapter_states.get(addr) == SlotPhase.UNDOCKED
            and addr not in self.by_slot
            and a.state is HardwareAdapterState.IDLE
            and values.voltage_v <= a.dpm_max_voltage
            and values.current_a <= a.dpm_max_current
        ]
        if not free:
            return None
        best = min(free, key=lambda a: (a.dpm_max_voltage, a.dpm_address))
        return best.dpm_address

    def _check_power(self, demand_w: float) -> Optional[str]:
        """Verify that available MPPT/PSU watts can serve an additional rover."""
        limit = self.energy.power_limit_reached()
        if limit is None:
            return None
        existing = [s.values.power_w for s in self.by_slot.values()]
        allocator = (
            allocate_proportional
            if self.energy.allocation_policies == "proportional"
            else allocate_max_min
        )
        allocation = allocator(existing + [demand_w], max(0.0, limit))
        share = allocation[-1]
        needed = min(self.cfg.min_charge_power_w, demand_w)
        if share + 1e-9 < needed:
            return "insufficient_power"
        return None

    # ------------------------------------------------------------------
    # Phase 1: CHARGE_REQUEST (from WiFi OR NFC) -> Pilot Current ON
    # ------------------------------------------------------------------
    async def on_charge_request(
        self,
        interface: CommInterface,
        rover_id: str,
        values: RequestedValues,
        slot_id: Optional[int] = None,
    ) -> bool:
        rover_id = str(rover_id)
        logger.info(
            "[%s] Charge request from rover %s (V=%.2f V, I=%.2f A, P=%.1f W, slot_hint=%s)",
            interface.name,
            rover_id,
            values.voltage_v,
            values.current_a,
            values.power_w,
            slot_id,
        )
        existing = self._find_session(rover_id=rover_id, slot_id=slot_id, interface=interface)

        if existing is not None:
            # SCENARIO 4 (NFC -> WiFi switch) & idempotent repeated WiFi CHARGE_REQUEST
            if interface.name == "wifi":
                logger.info(
                    "[wifi] Attaching WiFi interface to existing session for rover %s on slot %d (phase=%s)",
                    existing.rover_id,
                    existing.slot_id,
                    existing.state.value,
                )
                existing.interfaces["wifi"] = interface
                await interface.send_allocation(
                    rover_id=existing.rover_id,
                    slot_id=existing.slot_id,
                    success=True,
                    port_info=self._slot_port_info(existing.adapter),
                )
                return True

            # SCENARIO 3: Started with WiFi (already CHARGING) -> NFC tag tapped to initiate undock/stop!
            if interface.name == "nfc" and existing.state == SlotPhase.CHARGING:
                logger.warning(
                    "[nfc] NFC stop/kill triggered on active session for rover %s on slot %d",
                    existing.rover_id,
                    existing.slot_id,
                )
                return await self.initiate_charge_complete(
                    interface=interface,
                    rover_id=existing.rover_id,
                    slot_id=existing.slot_id,
                    reason="killed_via_nfc",
                )

        # Check overall station state (BOOT, FAULT, LOW_BATTERY, ...)
        station_state = self._get_state()
        if station_state in _REJECT_BY_STATE:
            reason, retry = _REJECT_BY_STATE[station_state]
            logger.info(
                "[%s] Rejecting request from rover %s: station in state %s (%s)",
                interface.name,
                rover_id,
                station_state.name,
                reason,
            )
            await interface.send_allocation(
                rover_id=rover_id,
                slot_id=slot_id if slot_id is not None else -1,
                success=False,
                reason=reason,
                retry_after_s=retry or self.cfg.reject_retry_after_s,
            )
            return False

        # Pick or verify target slot
        target_slot = slot_id if slot_id is not None else self._pick_free_slot(values)
        if (
            target_slot is None
            or target_slot not in self.adapters
            or self.adapter_states.get(target_slot) != SlotPhase.UNDOCKED
            or self.adapters[target_slot].state is not HardwareAdapterState.IDLE
        ):
            logger.info(
                "[%s] Rejecting request from rover %s: no free fitting slot available (slot_hint=%s)",
                interface.name,
                rover_id,
                slot_id,
            )
            await interface.send_allocation(
                rover_id=rover_id,
                slot_id=target_slot if target_slot is not None else -1,
                success=False,
                reason="no_free_slot",
                retry_after_s=self.cfg.reject_retry_after_s,
            )
            return False

        adapter = self.adapters[target_slot]
        try:
            values.validate(adapter.dpm_max_voltage, adapter.dpm_max_current)
        except (ValueError, TagDataError) as exc:
            logger.info("[%s] Charge request from %s invalid for %s: %s", interface.name, rover_id, adapter.name, exc)
            await interface.send_allocation(
                rover_id=rover_id,
                slot_id=target_slot,
                success=False,
                reason="invalid_target_values",
                retry_after_s=self.cfg.reject_retry_after_s,
            )
            return False

        # Check power budget
        power_reject = self._check_power(values.power_w)
        if power_reject is not None:
            logger.info(
                "[%s] Rejecting request from rover %s: %s (demand=%.1f W)",
                interface.name,
                rover_id,
                power_reject,
                values.power_w,
            )
            await interface.send_allocation(
                rover_id=rover_id,
                slot_id=target_slot,
                success=False,
                reason=power_reject,
                retry_after_s=self.cfg.reject_retry_after_s,
            )
            return False

        session = ActiveSession(
            rover_id=rover_id,
            slot_id=target_slot,
            adapter=adapter,
            values=values,
            state=SlotPhase.RESERVED,
            interfaces={interface.name: interface},
        )
        self.by_rover[rover_id] = session
        self.by_slot[target_slot] = session
        self.adapter_states[target_slot] = SlotPhase.RESERVED

        # Set target voltage and pilot_current_a (from system.yaml) on the DPM86xx
        try:
            await adapter.set_pilot_mode(values, source=interface.name)
        except asyncio.CancelledError:
            self.adapter_states[target_slot] = SlotPhase.UNDOCKED
            self.by_rover.pop(rover_id, None)
            self.by_slot.pop(target_slot, None)
            with contextlib.suppress(Exception):
                await asyncio.shield(adapter.stop_and_release())
            raise
        except (AdapterError, Exception) as exc:
            logger.error("Failed to enable pilot mode on %s: %s", adapter.name, exc, exc_info=True)
            self.adapter_states[target_slot] = SlotPhase.UNDOCKED
            self.by_rover.pop(rover_id, None)
            self.by_slot.pop(target_slot, None)
            await interface.send_allocation(
                rover_id=rover_id,
                slot_id=target_slot,
                success=False,
                reason="adapter_fault",
                retry_after_s=self.cfg.reject_retry_after_s,
            )
            return False

        logger.info(
            "[%s] Slot %d RESERVED for rover %s (pilot %.2f V / %.3f A)",
            interface.name,
            target_slot,
            rover_id,
            values.voltage_v,
            adapter.pilot_current_a,
        )
        self._sync_external_status(
            target_slot,
            SlotPhase.RESERVED,
            rover_id,
            event=f"{rover_id}: reserved slot {target_slot} ({interface.name})",
        )
        await interface.send_allocation(
            rover_id=rover_id,
            slot_id=target_slot,
            success=True,
            port_info=self._slot_port_info(adapter),
        )
        return True

    # ------------------------------------------------------------------
    # Phase 2: Docking Complete -> Check Contact & Ramp Up Current
    # ------------------------------------------------------------------
    async def rover_docking_complete(
        self,
        interface: CommInterface,
        rover_id: Optional[str] = None,
        slot_id: Optional[int] = None,
    ) -> bool:
        session = self._find_session(rover_id=rover_id, slot_id=slot_id, interface=interface)
        if session is None:
            logger.warning(
                "[%s] Docking complete ignored: no active session (rover_id=%s, slot_id=%s)",
                interface.name,
                rover_id,
                slot_id,
            )
            return False

        # Prevent NFC docking timers from hijacking or auto-docking a WiFi-reserved session
        if interface.name == "nfc" and "nfc" not in session.interfaces:
            logger.warning(
                "[nfc] Docking complete ignored on slot %d: session for rover %s is not NFC-managed (interfaces=%s)",
                session.slot_id,
                session.rover_id,
                list(session.interfaces.keys()),
            )
            return False

        # Never re-enable full charging once the session has entered COMPLETE (undocking)
        if session.state == SlotPhase.COMPLETE:
            logger.warning(
                "[%s] Docking complete ignored: session for rover %s on slot %d is already in COMPLETE",
                interface.name,
                session.rover_id,
                session.slot_id,
            )
            await interface.successful_connection(
                rover_id=session.rover_id,
                slot_id=session.slot_id,
                success=False,
            )
            return False

        session.interfaces[interface.name] = interface
        session.last_heartbeat = time.monotonic()

        # Already charging (e.g. repeated CONNECTED call) -> confirm OK
        if session.state == SlotPhase.CHARGING:
            logger.debug(
                "[%s] Connection already active for rover %s on slot %d (adapter=%s)",
                interface.name,
                session.rover_id,
                session.slot_id,
                session.adapter.state.name,
            )
            await interface.successful_connection(
                rover_id=session.rover_id,
                slot_id=session.slot_id,
                success=True,
                extra={"adapter_state": session.adapter.state.name},
            )
            return True

        # Check physical electrical contact using pilot current telemetry
        connection_ok = await session.adapter.check_rover_connected()
        if not connection_ok:
            logger.info(
                "[%s] Docking check on %s (rover %s): no electrical contact detected yet",
                interface.name,
                session.adapter.name,
                session.rover_id,
            )
            await interface.successful_connection(
                rover_id=session.rover_id,
                slot_id=session.slot_id,
                success=False,
            )
            return False

        # Contact confirmed -> transition adapter to REQUESTING so EnergyManager ramps up current
        try:
            await session.adapter.start_charging(source=interface.name)
        except Exception as exc:
            logger.error("Failed to start full charging on %s: %s", session.adapter.name, exc, exc_info=True)
            await self._abort_session(session, reason="port_enable_failed")
            return False

        session.state = SlotPhase.CHARGING
        self.adapter_states[session.slot_id] = SlotPhase.CHARGING
        logger.info(
            "[%s] Electrical contact confirmed on slot %d for rover %s -> CHARGING (target %.2f V / %.2f A)",
            interface.name,
            session.slot_id,
            session.rover_id,
            session.values.voltage_v,
            session.values.current_a,
        )
        self._sync_external_status(
            session.slot_id,
            SlotPhase.CHARGING,
            session.rover_id,
            event=f"{session.rover_id}: charging on slot {session.slot_id} ({interface.name})",
        )
        await interface.successful_connection(
            rover_id=session.rover_id,
            slot_id=session.slot_id,
            success=True,
            extra={"port": "activated"},
        )
        return True

    # ------------------------------------------------------------------
    # Phase 3: Initiate Charge Complete -> Throttle back to Pilot Current
    # ------------------------------------------------------------------
    async def initiate_charge_complete(
        self,
        interface: CommInterface,
        rover_id: Optional[str] = None,
        slot_id: Optional[int] = None,
        reason: str = "complete",
    ) -> bool:
        session = self._find_session(rover_id=rover_id, slot_id=slot_id, interface=interface)
        if session is None:
            logger.warning(
                "[%s] initiate_charge_complete ignored: no session (rover_id=%s, slot_id=%s)",
                interface.name,
                rover_id,
                slot_id,
            )
            return False

        logger.info(
            "[%s] Charge complete initiated for rover %s on slot %d (reason=%s) -> throttling to PILOT",
            interface.name,
            session.rover_id,
            session.slot_id,
            reason,
        )
        session.interfaces[interface.name] = interface
        if session.complete_source is None or interface.name == "nfc":
            session.complete_source = interface.name
        if session.completed_since is None:
            session.completed_since = time.monotonic()
        session.state = SlotPhase.COMPLETE
        self.adapter_states[session.slot_id] = SlotPhase.COMPLETE

        # Throttle DPM86xx down to pilot_current_a (from system.yaml) for arc-free undocking
        try:
            await session.adapter.set_pilot_mode(session.values, source=interface.name)
        except Exception as exc:
            logger.error("Failed to throttle %s to pilot mode; forcing off: %s", session.adapter.name, exc, exc_info=True)
            await self._abort_session(session, reason="throttle_failed")
            return False

        self._sync_external_status(
            session.slot_id,
            SlotPhase.COMPLETE,
            session.rover_id,
            event=f"{session.rover_id}: completed on slot {session.slot_id} ({reason})",
        )

        # Arm NFC 20 s undock timer ONLY when NFC explicitly stopped charging or no WiFi interface owns the session
        if interface.name == "nfc" or ("nfc" in session.interfaces and "wifi" not in session.interfaces):
            nfc_iface = session.interfaces.get("nfc")
            arm_fn = getattr(nfc_iface, "arm_undock_timer", None)
            if callable(arm_fn):
                arm_fn(session.slot_id, session.rover_id)

        for iface in list(session.interfaces.values()):
            await iface.throttle_power_undocking(session.rover_id, reason=reason)

        return True

    # ------------------------------------------------------------------
    # Phase 4: Rover Undocking Complete -> Port Off & End Session
    # ------------------------------------------------------------------
    async def rover_undocking_complete(
        self,
        interface: CommInterface,
        rover_id: Optional[str] = None,
        slot_id: Optional[int] = None,
        reason: str = "stop",
    ) -> bool:
        logger.debug(
            "[%s] Undocking complete received for rover %s on slot %s (reason=%s)",
            interface.name,
            rover_id,
            slot_id,
            reason,
        )
        session = self._find_session(rover_id=rover_id, slot_id=slot_id, interface=interface)
        if session is None:
            logger.debug(
                "[%s] rover_undocking_complete ignored: no session (rover_id=%s, slot_id=%s)",
                interface.name,
                rover_id,
                slot_id,
            )
            return False

        if (
            interface.name == "nfc"
            and reason == "nfc_complete_timeout"
            and session.complete_source != "nfc"
            and "wifi" in session.interfaces
        ):
            logger.warning(
                "[nfc] Ignoring nfc_complete_timeout on slot %d: session for rover %s is WiFi-managed (complete_source=%s)",
                session.slot_id,
                session.rover_id,
                session.complete_source,
            )
            return False

        try:
            await session.adapter.stop_and_release()
        except Exception:
            logger.critical("Failed to switch off %s after undocking!", session.adapter.name, exc_info=True)

        self.adapter_states[session.slot_id] = SlotPhase.UNDOCKED
        self.by_rover.pop(session.rover_id, None)
        self.by_slot.pop(session.slot_id, None)
        self._sync_external_status(
            session.slot_id,
            SlotPhase.UNDOCKED,
            None,
            event=f"{session.rover_id}: undocked from slot {session.slot_id} ({reason})",
        )
        logger.info(
            "[%s] Undocking complete for rover %s on slot %d -> port OFF & slot UNDOCKED (%s)",
            interface.name,
            session.rover_id,
            session.slot_id,
            reason,
        )
        return True

    # ------------------------------------------------------------------
    # Phase 5: Cancel Session -> Throttle if under load, else release slot
    # ------------------------------------------------------------------
    async def on_cancel(
        self,
        interface: CommInterface,
        rover_id: Optional[str] = None,
        slot_id: Optional[int] = None,
        reason: str = "cancel",
    ) -> bool:
        logger.debug(
            "[%s] Cancel received for rover %s on slot %s",
            interface.name,
            rover_id,
            slot_id,
        )
        session = self._find_session(rover_id=rover_id, slot_id=slot_id, interface=interface)
        if session is None:
            logger.warning(
                "[%s] Cancel ignored: no matching active session (rover_id=%s, slot_id=%s)",
                interface.name,
                rover_id,
                slot_id,
            )
            return False

        if session.state == SlotPhase.CHARGING:
            # Physically connected at full charge current -> drop to PILOT (0.1 A) for safe undocking
            logger.info(
                "[%s] Cancel received during active charge for rover %s on slot %d -> throttling to PILOT",
                interface.name,
                session.rover_id,
                session.slot_id,
            )
            return await self.initiate_charge_complete(
                interface=interface,
                rover_id=session.rover_id,
                slot_id=session.slot_id,
                reason=f"{interface.name}_cancel",
            )

        logger.info(
            "[%s] Cancel received in %s for rover %s on slot %d -> releasing slot",
            interface.name,
            session.state.value,
            session.rover_id,
            session.slot_id,
        )
        return await self.rover_undocking_complete(
            interface=interface,
            rover_id=session.rover_id,
            slot_id=session.slot_id,
            reason=f"{interface.name}_cancel",
        )
