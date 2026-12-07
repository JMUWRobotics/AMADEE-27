"""System-level supervision: power-source selector, MPPT, RFID readers, and all charging adapters."""
from __future__ import annotations

import asyncio
import contextlib
import logging
import math
from typing import Callable, Dict, Optional, Sequence

import RPi.GPIO as GPIO

from raspcode.control.adapter_manager import AdapterManager, AdapterState
from raspcode.control.gpio_manager import PowerSelectorState
from raspcode.control.rfid_manager import RFID_manager
from raspcode.control.vedirect_manager import (
    MpptError,
    MpptOperationState,
    MpptTrackerOperationState,
    VedirectManager,
)
from raspcode.drivers.dpm86xx import BaudRate

logger = logging.getLogger(__name__)


# =============================================================================
# FAIR POWER DIVISION (pure functions)
# =============================================================================

def allocate_max_min(demands: Sequence[float], budget: float) -> list[float]:
    """Max-min fair ("water-filling") division."""
    if not math.isfinite(float(budget)) or any(not math.isfinite(float(d)) or d < 0 for d in demands):
        raise ValueError("power budget and demands must be finite; demands must be non-negative")
    alloc = [0.0] * len(demands)
    pending = [i for i, d in enumerate(demands) if d > 0]
    remaining = max(0.0, budget)
    while pending and remaining > 1e-9:
        share = remaining / len(pending)
        satisfied = [i for i in pending if demands[i] <= share]
        if not satisfied:
            for i in pending:
                alloc[i] = share
            break
        for i in satisfied:
            alloc[i] = demands[i]
            remaining -= demands[i]
        pending = [i for i in pending if i not in satisfied]
    return alloc


def allocate_proportional(demands: Sequence[float], budget: float) -> list[float]:
    """Everybody is scaled by the same factor."""
    if not math.isfinite(float(budget)) or any(not math.isfinite(float(d)) or d < 0 for d in demands):
        raise ValueError("power budget and demands must be finite; demands must be non-negative")
    total = sum(d for d in demands if d > 0)
    if total <= budget:
        return [max(0.0, d) for d in demands]
    return [max(0.0, d) * budget / total for d in demands]


def load_system_config(
    config: dict, enable_switches: Dict[int, bool]
) -> tuple[list[AdapterManager], list[RFID_manager], VedirectManager, float]:
    """Build all adapters, RFID readers, and the MPPT reader from parsed ``system.yaml``."""
    dpm_config = config["adapter"]
    devices = dpm_config["devices"]

    addresses = [d["dpm_address"] for d in devices]
    chip_selects = [d["mfrc_chip_select"] for d in devices]
    if len(set(addresses)) != len(addresses):
        raise ValueError(f"duplicate dpm_address in config: {addresses}")
    if len(set(chip_selects)) != len(chip_selects):
        raise ValueError(f"duplicate mfrc_chip_select in config: {chip_selects}")

    pilot_current_a = float(dpm_config.get("pilot_current_a", 0.1))
    dpm_settling_time = float(dpm_config.get("dpm_settling_time", 5.0))
    nfc_enabled = bool(config.get("comm", {}).get("nfc_fallback", True))

    # One lock per physical bus, shared by all devices on it
    dpm_lock = asyncio.Lock()
    mfrc_lock = asyncio.Lock()

    adapters: list[AdapterManager] = []
    rfid_readers: list[RFID_manager] = []
    for dev in devices:
        if not enable_switches.get(dev["dpm_address"], False):
            logger.info("Adapter %d is disabled via GPIO switch; skipping", dev["dpm_address"])
            continue
        adapters.append(
            AdapterManager(
                dpm_tty_port=dpm_config["dpm_tty_port"],
                dpm_baud_rate=BaudRate(dpm_config["dpm_baudrate"]),
                dpm_address=dev["dpm_address"],
                dpm_stale_time=dpm_config["dpm_stale_time"],
                dpm_max_voltage=dev.get("dpm_max_voltage", dpm_config["dpm_max_voltage"]),
                dpm_max_current=dev.get("dpm_max_current", dpm_config["dpm_max_current"]),
                pilot_current_a=float(dev.get("pilot_current_a", pilot_current_a)),
                limit_settling_time_s=float(dev.get("dpm_settling_time", dpm_settling_time)),
                aruco_ids=dev.get("aruco_ids"),
                adapter_transforms=dev.get("adapter_transforms"),
                dpm_lock=dpm_lock,
            )
        )
        if nfc_enabled:
            rfid_readers.append(
                RFID_manager(
                    mfrc_spi_bus=dpm_config["mfrc_spi_bus"],
                    mfrc_chip_select=dev["mfrc_chip_select"],
                    mfrc_baud_rate=dpm_config["mfrc_baudrate"],
                    mfrc_pin_rst=dpm_config["mfrc_pin_rst"],
                    mfrc_pin_mode=GPIO.BCM,
                    mfrc_lock=mfrc_lock,
                    rfid_address=dev["dpm_address"],
                )
            )

    mppt_config = config["mppt"]
    ve_device = VedirectManager(
        tty_port=mppt_config["tty_port"],
        timeout=mppt_config["timeout"],
        serial_test=mppt_config["serial_test"],
    )
    return adapters, rfid_readers, ve_device, pilot_current_a


class EnergyManager:
    def __init__(
        self,
        config: dict,
        power_selector_state: PowerSelectorState,
        enable_switches: Dict[int, bool],
    ) -> None:
        self.power_supply_pin: int = config["power_supply_pin"]
        self.mppt_pin: int = config["mppt_pin"]
        self.max_total_power_supply_w: Optional[float] = config["max_total_power_supply_w"]
        self.poll_interval_s: float = float(config.get("poll_interval_s", 0.5))

        if not any(enable_switches.values()):
            raise RuntimeError("No charging adapters are enabled via GPIO switches. At least one must be enabled.")
        self.adapters, self.rfid_readers, self.mppt, self.pilot_current_a = load_system_config(
            config, enable_switches
        )
        self.power_selector_state = power_selector_state
        self.power_margin = float(config.get("power_margin", 0.10))
        self.allocation_policies = config.get("allocation_policies", "min_max")

        self.low_battery_voltage_v = float(config.get("low_battery_voltage_v", 51.0))
        self.low_battery_hysteresis_v = float(config.get("low_battery_hysteresis_v", 0.5))
        self.mppt_max_age_s = float(config.get("mppt_max_age_s", max(2.0, 3.0 * self.poll_interval_s)))
        self.mppt_startup_timeout_s = float(config.get("mppt_startup_timeout_s", 30.0))
        self._low_battery_latched = False
        self.is_low_battery = False
        self._last_mppt_issue: Optional[str] = None
        self._gpio_ready = False

        # Authorisation hook set by CommManager: returns True iff adapter owns an active session.
        self.adapter_gate: Optional[Callable[[AdapterManager], bool]] = None
        logger.info(
            "EnergyManager configured: source=%s, adapters=%s, pilot=%.3f A, policy=%s, margin=%.0f%%",
            self.power_selector_state.name,
            [a.dpm_address for a in self.adapters],
            self.pilot_current_a,
            self.allocation_policies,
            self.power_margin * 100.0,
        )

    # ------------------------------------------------------------------ setup / shutdown

    async def setup_system(self) -> bool:
        """Initialise all adapters, RFID readers, and the MPPT if selected."""
        logger.info(
            "Setting up station hardware (%d adapter(s), %d RFID reader(s), mppt=%s)...",
            len(self.adapters),
            len(self.rfid_readers),
            self.power_selector_state == PowerSelectorState.MPPT,
        )
        if self.power_selector_state == PowerSelectorState.MPPT:
            self.mppt.start()

        jobs = {adp.name: adp.setup_device() for adp in self.adapters}
        for rfid in self.rfid_readers:
            jobs[rfid.name] = rfid.setup_device()
        if self.power_selector_state == PowerSelectorState.MPPT:
            jobs["mppt"] = self.mppt.startup()
        results = await asyncio.gather(*jobs.values(), return_exceptions=True)

        ok = True
        for label, result in zip(jobs, results):
            if isinstance(result, BaseException):
                logger.error("Setup of %s failed: %r", label, result)
                ok = False
            elif result is False:
                logger.error("Setup of %s reported failure", label)
                ok = False
        if ok:
            logger.info("All station hardware initialised successfully.")
        return ok

    async def shutdown(self, cleanup_gpio: bool = True) -> None:
        """Switch every output off and release all hardware."""
        await asyncio.gather(
            *(adp.shutdown() for adp in self.adapters),
            *(rfid.shutdown() for rfid in self.rfid_readers),
            return_exceptions=True,
        )
        if self.power_selector_state == PowerSelectorState.MPPT:
            self.mppt.stop()
        if cleanup_gpio:
            with contextlib.suppress(Exception):
                GPIO.cleanup()
        logger.info("Shutdown complete")

    # ------------------------------------------------------------------ control loop

    def _log_mppt_issue_once(self, level: int, issue: str) -> None:
        if issue != self._last_mppt_issue:
            logger.log(level, "%s", issue)
            self._last_mppt_issue = issue

    def power_limit_reached(self) -> Optional[float]:
        """Return available charging watts, or None for an explicitly uncapped supply."""
        if self.power_selector_state is PowerSelectorState.POWER_SUPPLY:
            return self.max_total_power_supply_w
        state = self.mppt.get_fresh_state(self.mppt_max_age_s)
        if state is None:
            self._log_mppt_issue_once(logging.WARNING, "MPPT telemetry is missing/stale; charging budget set to 0 W")
            return 0.0
        if state.state_of_operation in (
            MpptOperationState.FAULT,
            MpptOperationState.UNKNOWN,
            MpptOperationState.OFF,
            MpptOperationState.STARTING_UP,
        ):
            self._log_mppt_issue_once(
                logging.ERROR,
                f"MPPT is not in a usable state ({state.state_of_operation.name}); charging budget set to 0 W",
            )
            return 0.0
        if state.tracker_operation_mode == MpptTrackerOperationState.VOLTAGE_OR_CURRENT_LIMITED:
            self._last_mppt_issue = None
            logger.debug("MPP not reached; adapter requests are not software-capped")
            return None
        if state.tracker_operation_mode is MpptTrackerOperationState.OFF:
            self._log_mppt_issue_once(logging.INFO, "MPPT tracker is OFF (no solar input); charging budget is 0 W")
            return 0.0
        if state.tracker_operation_mode is MpptTrackerOperationState.UNKNOWN:
            self._log_mppt_issue_once(logging.ERROR, "MPPT tracker mode is unknown; charging budget set to 0 W")
            return 0.0
        if state.error_code not in (MpptError.NO_ERROR,):
            self._log_mppt_issue_once(logging.ERROR, f"MPPT reports error: {state.error_code.name}")
            return 0.0
        self._last_mppt_issue = None
        measured_bus_power = state.voltage_bus * state.current_bus
        return max(0.0, measured_bus_power * (1 - self.power_margin))

    def _adp_in_state(self, state: AdapterState) -> list[AdapterManager]:
        return [adp for adp in self.adapters if adp.state is state]

    def _gate_open(self, adp: AdapterManager) -> bool:
        return self.adapter_gate is None or bool(self.adapter_gate(adp))

    def _adapters_needing_power(self) -> list[AdapterManager]:
        """Adapters actively requesting or drawing scaled full-charge power (PILOT is handled separately)."""
        active_states = (AdapterState.REQUESTING, AdapterState.SET_VALUES, AdapterState.CHARGING)
        return [adp for adp in self.adapters if adp.state in active_states and self._gate_open(adp)]

    async def _enforce_gate(self) -> None:
        """Backstop: any adapter active without session authorisation is stopped and released to IDLE."""
        if self.adapter_gate is None:
            return
        unauthorized = [
            adp
            for adp in self.adapters
            if adp.state in (
                AdapterState.PILOT,
                AdapterState.REQUESTING,
                AdapterState.SET_VALUES,
                AdapterState.CHARGING,
            )
            and not self._gate_open(adp)
        ]
        if unauthorized:
            logger.warning(
                "Stopping %d unauthorized adapter(s): %s",
                len(unauthorized),
                [a.name for a in unauthorized],
            )
            await asyncio.gather(
                *(adp.stop_and_release() for adp in unauthorized),
                return_exceptions=True,
            )

    async def emergency_off(self, reason: str) -> None:
        """Emergency off across all adapters (switches connected ports to PILOT, idle ports OFF)."""
        results = await asyncio.gather(
            *(adp.emergency_off(reason) for adp in self.adapters),
            return_exceptions=True,
        )
        for adp, result in zip(self.adapters, results):
            if isinstance(result, BaseException):
                logger.critical("%s: emergency_off failed (%s): %r", adp.name, reason, result)

    async def _allocate_power(self, power_limit: Optional[float] = None) -> bool:
        """Subtract fixed PILOT watts first, then split remaining budget across full-charge adapters."""
        if power_limit is None:
            paused = [adp for adp in self.adapters if adp.paused_from_charging and self._gate_open(adp)]
            if paused:
                await asyncio.gather(*(adp.resume_after_pause() for adp in paused), return_exceptions=True)
            adapters = self._adapters_needing_power()
            results = await asyncio.gather(
                *(adp.reset_set_values(adp.requested_power_w) for adp in adapters),
                return_exceptions=True,
            )
            for adp, result in zip(adapters, results):
                if isinstance(result, BaseException):
                    logger.error("%s: could not restore full request on uncapped supply: %r", adp.name, result)
                    await adp.pause("failed to restore set-points on supply change")
            return True

        pilot_power_w = sum(
            adp.pilot_power_w
            for adp in self.adapters
            if adp.state is AdapterState.PILOT and not adp.paused_from_charging and self._gate_open(adp)
        )
        remaining_budget = max(0.0, power_limit - pilot_power_w)

        if remaining_budget > 0.0 and not self.is_low_battery:
            paused = [adp for adp in self.adapters if adp.paused_from_charging and self._gate_open(adp)]
            if paused:
                await asyncio.gather(*(adp.resume_after_pause() for adp in paused), return_exceptions=True)

        adapters = self._adapters_needing_power()

        demands = [adp.requested_power_w for adp in adapters]
        allocator = allocate_proportional if self.allocation_policies == "proportional" else allocate_max_min
        allocations = allocator(demands, remaining_budget)
        results = await asyncio.gather(
            *(adp.reset_set_values(power_w) for adp, power_w in zip(adapters, allocations)),
            return_exceptions=True,
        )
        for adp, result, allocated in zip(adapters, results, allocations):
            if isinstance(result, BaseException):
                logger.error("%s: failed to apply %.2f W allocation: %r", adp.name, allocated, result)
                await adp.pause("power budget reallocation failed")
            else:
                logger.debug("%s: allocated %.2f W of %.2f W requested", adp.name, allocated, adp.requested_power_w)
        return remaining_budget > 0.0

    async def _trigger_steps(self, allow_start: bool) -> None:
        results = await asyncio.gather(
            *[adp.step(allow_start=allow_start and self._gate_open(adp)) for adp in self.adapters],
            return_exceptions=True,
        )
        for adp, result in zip(self.adapters, results):
            if isinstance(result, BaseException):
                logger.error("%s: unhandled error in step(): %r", adp.name, result)

    async def step_idle(self) -> dict[int, AdapterState]:
        await self._enforce_gate()
        await self._trigger_steps(allow_start=False)
        return {adp.dpm_address: adp.state for adp in self.adapters}

    async def step_charging(self) -> dict[int, AdapterState]:
        await self._enforce_gate()
        power_limit = self.power_limit_reached()
        allow_start = await self._allocate_power(power_limit)
        await self._trigger_steps(allow_start=allow_start)
        return {adp.dpm_address: adp.state for adp in self.adapters}

    async def low_battery(self) -> bool:
        """Switch connected ports to PILOT mode on a low MPPT bus; resume when bus recovers."""
        if self.power_selector_state is not PowerSelectorState.MPPT:
            if self.is_low_battery:
                logger.info("Power source is %s; clearing LOW_BATTERY and resuming paused ports.", self.power_selector_state.name)
                self.is_low_battery = False
                await asyncio.gather(
                    *(adp.resume_after_pause() for adp in self.adapters if self._gate_open(adp)),
                    return_exceptions=True,
                )
            self._low_battery_latched = False
            return False

        state = self.mppt.get_fresh_state(self.mppt_max_age_s)
        if state is None:
            if not self.is_low_battery:
                logger.warning("MPPT telemetry missing/stale (>%.1fs) -> holding active ports in PILOT mode", self.mppt_max_age_s)
            self.is_low_battery = True
            await asyncio.gather(
                *(adp.pause("MPPT telemetry missing or stale") for adp in self.adapters),
                return_exceptions=True,
            )
            return True

        if self._low_battery_latched:
            self._low_battery_latched = state.voltage_bus < (
                self.low_battery_voltage_v + self.low_battery_hysteresis_v
            )
        else:
            self._low_battery_latched = state.voltage_bus <= self.low_battery_voltage_v

        if self._low_battery_latched:
            if not self.is_low_battery:
                logger.warning(
                    "MPPT bus voltage low (%.2f V <= %.2f V) -> switching active ports to PILOT mode",
                    state.voltage_bus,
                    self.low_battery_voltage_v,
                )
            self.is_low_battery = True
            await asyncio.gather(
                *(adp.pause(f"MPPT bus voltage low ({state.voltage_bus:.2f} V)") for adp in self.adapters),
                return_exceptions=True,
            )
            return True

        if self.is_low_battery:
            logger.info(
                "MPPT bus voltage recovered (%.2f V >= %.2f V) -> resuming paused charging ports",
                state.voltage_bus,
                self.low_battery_voltage_v + self.low_battery_hysteresis_v,
            )
            self.is_low_battery = False
            await asyncio.gather(
                *(adp.resume_after_pause() for adp in self.adapters if self._gate_open(adp)),
                return_exceptions=True,
            )
        return False
