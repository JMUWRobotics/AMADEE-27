import asyncio
import logging
import select
import sys
from pathlib import Path
from typing import Optional

import yaml

from raspcode.control.adapter_manager import AdapterState
from raspcode.control.comm_manager import CommConfig, CommManager
from raspcode.control.debug_manager import DebugManager
from raspcode.control.energy_manager import EnergyManager
from raspcode.control.gpio_manager import GPIOManager
from raspcode.core.system_state import State

logger = logging.getLogger(__name__)


class StateMachine:
    def __init__(self, config_file: Path) -> None:
        self.config_file = config_file
        self.config: Optional[dict] = None
        self.energy_manager: Optional[EnergyManager] = None
        self.debug_manager: Optional[DebugManager] = None
        self.gpio_manager: Optional[GPIOManager] = None
        self.comm: Optional[CommManager] = None
        self.state = State.BOOT
        self.poll_interval_s = 1.0
        self._running = True
        self._fault_logged = False

    def _set_state(self, new_state: State, reason: str = "") -> None:
        """Transition station state and log once per transition instead of every tick."""
        if new_state is not self.state:
            suffix = f" ({reason})" if reason else ""
            if new_state is State.FAULT:
                logger.error("Station state: %s -> %s%s", self.state.name, new_state.name, suffix)
            elif new_state in (State.LOW_BATTERY, State.LOW_SOLAR_IDLE, State.LOW_SOLAR_CHARGING):
                logger.warning("Station state: %s -> %s%s", self.state.name, new_state.name, suffix)
            else:
                logger.info("Station state: %s -> %s%s", self.state.name, new_state.name, suffix)
            self.state = new_state
            if new_state is not State.FAULT:
                self._fault_logged = False

    async def run(self) -> None:
        """Main non-blocking async loop executing state handlers and transitions."""
        logger.info("Starting StateMachine (initial_state=%s, poll_interval=%.2fs)", self.state.name, self.poll_interval_s)
        try:
            if self.state == State.BOOT:
                await self._handle_boot()
            while self._running:
                if self.gpio_manager is not None:
                    self.gpio_manager.watchdog_heartbeat()
                await asyncio.sleep(self.poll_interval_s)
                if self.gpio_manager is not None:
                    self.gpio_manager.watchdog_heartbeat()
                    self.gpio_manager.set_light(self.state)
                try:
                    if self.energy_manager is not None:
                        low_battery = await self.energy_manager.low_battery()
                        if low_battery and self.state is not State.FAULT:
                            self._set_state(State.LOW_BATTERY, "MPPT bus voltage low or telemetry stale")
                    if self.comm is not None:
                        await self.comm.step()
                    match self.state:
                        case State.IDLE:
                            await self._handle_idle()
                        case State.FAULT:
                            await self._handle_fault()
                        case State.LOW_BATTERY:
                            await self._handle_low_battery()
                        case State.LOW_SOLAR_IDLE:
                            await self._handle_low_solar_idle()
                        case State.LOW_SOLAR_CHARGING:
                            await self._handle_low_solar_charging()
                        case State.CHARGING:
                            await self._handle_charging()
                        case State.DEBUG:
                            await self._handle_debug()

                except asyncio.CancelledError:
                    logger.info("StateMachine loop cancelled; shutting down...")
                    self._running = False
                    break
                except Exception as exc:
                    logger.error("Unexpected error in StateMachine loop: %s", exc, exc_info=True)
                    self._set_state(State.FAULT, f"unhandled exception: {exc}")
        finally:
            await self.shutdown()

    async def shutdown(self) -> None:
        """Close the charging protocol first, then shut down the hardware."""
        logger.info("Executing station shutdown sequence...")
        self._running = False
        if self.gpio_manager is not None:
            self.gpio_manager.watchdog_heartbeat()
        if self.comm is not None:
            try:
                await self.comm.stop()
            except Exception:
                logger.critical("Could not stop the charging protocol cleanly", exc_info=True)
        if self.energy_manager is not None:
            try:
                await self.energy_manager.shutdown(cleanup_gpio=self.gpio_manager is None)
            except Exception:
                logger.critical("Could not shut down the energy manager cleanly", exc_info=True)
        if self.gpio_manager is not None:
            try:
                self.gpio_manager.cleanup()
            except Exception:
                logger.critical("Could not stop the hardware watchdog cleanly", exc_info=True)
        logger.info("Station shutdown sequence finished.")

    async def _handle_boot(self) -> None:
        logger.info("Executing BOOT sequence (config=%s)...", self.config_file)
        try:
            with open(self.config_file, "r", encoding="utf-8") as f:
                self.config = yaml.safe_load(f)

            if self.config and "poll_interval_s" in self.config:
                self.poll_interval_s = float(self.config["poll_interval_s"])

            self.gpio_manager = GPIOManager(config=self.config)
            power_selector_state = self.gpio_manager.read_power_selector_state()
            enable_switches = self.gpio_manager.read_switches()
            self.energy_manager = EnergyManager(
                config=self.config,
                power_selector_state=power_selector_state,
                enable_switches=enable_switches,
            )
            station_ready = await self.energy_manager.setup_system()

            if station_ready:
                await self._start_comm()
                self._set_state(State.IDLE, "boot sequence completed")
            else:
                self._set_state(State.FAULT, "hardware setup failed during boot")

        except Exception as exc:
            logger.error("Boot failure: %s", exc, exc_info=True)
            self._set_state(State.FAULT, f"boot exception: {exc}")

        if self.gpio_manager is not None:
            try:
                self.gpio_manager.start_watchdog()
            except Exception as exc:
                logger.error("Failed to start hardware watchdog: %s", exc, exc_info=True)
                self._set_state(State.FAULT, f"watchdog start exception: {exc}")

    async def _start_comm(self) -> None:
        """Start the charging protocol. Fail closed: once configured, no charge without it."""
        section = self.config.get("comm") if self.config else None
        if section is None:
            logger.warning("No 'comm' section in system.yaml - charging protocol is DISABLED.")
            return
        comm_config = CommConfig.from_dict(section)
        if not comm_config.enabled:
            logger.warning("comm.enabled is false - charging protocol is DISABLED.")
            return
        assert self.energy_manager is not None
        self.comm = CommManager(self.energy_manager, comm_config, lambda: self.state)
        await self.comm.start()

    async def _handle_idle(self) -> None:
        assert self.energy_manager is not None
        adp_states = await self.energy_manager.step_idle()
        for addr, state in adp_states.items():
            if state in (
                AdapterState.PILOT,
                AdapterState.REQUESTING,
                AdapterState.SET_VALUES,
                AdapterState.CHARGING,
            ):
                self._set_state(State.CHARGING, f"adapter-{addr} active in {state.name}")
                break

    async def _handle_charging(self) -> None:
        assert self.energy_manager is not None
        adp_states = await self.energy_manager.step_charging()
        active_present = False
        for addr, state in adp_states.items():
            if state == AdapterState.ERROR:
                self._set_state(State.FAULT, f"adapter-{addr} entered ERROR state")
                return
            if state in (
                AdapterState.PILOT,
                AdapterState.REQUESTING,
                AdapterState.SET_VALUES,
                AdapterState.CHARGING,
            ):
                active_present = True
        if not active_present:
            self._set_state(State.IDLE, "all adapters returned to IDLE")

    async def _handle_low_battery(self) -> None:
        assert self.energy_manager is not None
        await self.energy_manager.step_idle()
        if not self.energy_manager.is_low_battery:
            self._set_state(State.IDLE, "MPPT battery voltage recovered")

    async def _handle_fault(self) -> None:
        if not self._fault_logged:
            logger.error("System in FAULT state: enforcing safety emergency_off on all adapters.")
            self._fault_logged = True
        else:
            logger.debug("System remains in FAULT state; re-asserting emergency_off.")
        if self.energy_manager is not None:
            await self.energy_manager.emergency_off("station FAULT")
        await asyncio.sleep(5.0)

    async def _handle_low_solar_idle(self) -> None:
        logger.debug("System in LOW_SOLAR_IDLE state.")
        await asyncio.sleep(5.0)

    async def _handle_low_solar_charging(self) -> None:
        logger.debug("System in LOW_SOLAR_CHARGING state.")
        await asyncio.sleep(5.0)

    async def _handle_debug(self) -> None:
        logger.info("Entering interactive DEBUG CLI session...")
        if self.debug_manager:
            await self.debug_manager.run_cli_session()
        self._set_state(State.IDLE, "exited DEBUG mode")

    def start_debug_mode(self) -> bool:
        if select.select([sys.stdin], [], [], 0.0)[0]:
            user_cmd = sys.stdin.readline().strip().lower()
            if user_cmd in ("d", "debug"):
                self._set_state(State.DEBUG, "triggered via stdin")
                return True
        return False
