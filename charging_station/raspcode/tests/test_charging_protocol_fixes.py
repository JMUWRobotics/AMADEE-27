"""Regression and unit tests for charging station WiFi/NFC session isolation and contact verification."""

from __future__ import annotations

import asyncio
import time
import unittest
from pathlib import Path
from typing import Any, List, Optional, Tuple
from unittest.mock import MagicMock

import yaml

from raspcode.control.adapter_manager import AdapterManager, AdapterState, RequestedValues
from raspcode.control.comm_manager import CommConfig, CommManager
from raspcode.core.system_state import State
from raspcode.drivers import station_protocol as proto
from raspcode.drivers.comm_interface import SlotPhase
from raspcode.drivers.dpm86xx import BaudRate, DPM86XXState, RegulationMode
from raspcode.drivers.nfc_interface import NfcInterface
from raspcode.drivers.wifi_interface import WifiInterface


class FakeDpmApi:
    """In-memory mock of DPM86XX serial context manager recording exact command order."""

    def __init__(self) -> None:
        self.calls: List[Tuple[Any, ...]] = []
        self.output_enabled: bool = False
        self.voltage_set: float = 0.0
        self.current_set: float = 0.0
        # Simulated physical measurements
        self.voltage_measured: float = 0.0
        self.current_measured: float = 0.0
        self.regulation_mode: RegulationMode = RegulationMode.CV
        self.read_queue: List[DPM86XXState] = []

    def __enter__(self) -> "FakeDpmApi":
        return self

    def __exit__(self, *_: Any) -> None:
        return None

    def set_output(self, enabled: bool) -> None:
        self.calls.append(("set_output", bool(enabled)))
        self.output_enabled = bool(enabled)

    def set_power_on_default(self, output_on: bool) -> None:
        self.calls.append(("set_power_on_default", bool(output_on)))

    def set_fast_discharge(self, enabled: bool) -> None:
        self.calls.append(("set_fast_discharge", bool(enabled)))

    def set_voltage_and_current(self, volts: float, amps: float) -> None:
        self.calls.append(("set_voltage_and_current", float(volts), float(amps)))
        self.voltage_set = float(volts)
        self.current_set = float(amps)

    def save_settings(self, slot: Any) -> None:
        self.calls.append(("save_settings", int(slot)))

    def set_slave_address(self, addr: int) -> None:
        self.calls.append(("set_slave_address", int(addr)))

    def snapshot_state(self) -> DPM86XXState:
        if self.read_queue:
            snap = self.read_queue.pop(0)
            snap.timestamp = time.time()
            return snap
        return DPM86XXState(
            voltage_set=self.voltage_set,
            current_set=self.current_set,
            output_enabled=self.output_enabled,
            voltage_measured=self.voltage_measured,
            current_measured=self.current_measured,
            power_measured=round(self.voltage_measured * self.current_measured, 4),
            regulation_mode=self.regulation_mode,
            temperature=30,
            max_voltage=60.0,
            max_current=24.0,
            timestamp=time.time(),
        )


class FakeRfidReader:
    """Controllable mock RFID reader for NfcInterface polling tests."""

    def __init__(self, rfid_address: int = 10) -> None:
        self.rfid_address = rfid_address
        self.current_tag: Optional[RequestedValues] = None

    async def read_rfid(self) -> Optional[RequestedValues]:
        return self.current_tag


def make_test_adapter(
    address: int = 10,
    pilot_settling_time_s: float = 0.02,
    contact_confirm_delay_s: float = 0.01,
) -> Tuple[AdapterManager, FakeDpmApi]:
    adapter = AdapterManager(
        dpm_tty_port="/dev/null",
        dpm_baud_rate=BaudRate.B9600,
        dpm_address=address,
        dpm_stale_time=1.0,
        dpm_max_voltage=60.0,
        dpm_max_current=24.0,
        dpm_lock=asyncio.Lock(),
        pilot_current_a=0.1,
        aruco_ids=[address],
        adapter_transforms=[(0.0, 0.0, 0.35, 0.0, 0.0, 0.0, 1.0)],
        pilot_settling_time_s=pilot_settling_time_s,
        contact_confirm_delay_s=contact_confirm_delay_s,
    )
    fake_api = FakeDpmApi()
    adapter.dpm_device.api = fake_api  # type: ignore[assignment]

    def _fake_update_state() -> DPM86XXState:
        adapter.dpm_device.state = fake_api.snapshot_state()
        return adapter.dpm_device.state

    adapter.dpm_device.update_state = _fake_update_state  # type: ignore[method-assign]
    return adapter, fake_api


class FakeEnergyManager:
    def __init__(self, adapters: List[AdapterManager], rfid_readers: List[Any]) -> None:
        self.adapters = adapters
        self.rfid_readers = rfid_readers
        self.allocation_policies = "min_max"
        self.adapter_gate = None

    def power_limit_reached(self) -> Optional[float]:
        return 1000.0


class ChargingProtocolFixesTest(unittest.IsolatedAsyncioTestCase):
    async def test_set_output_state_false_turns_off_before_zeroing_setpoints(self) -> None:
        adapter, fake_api = make_test_adapter()
        ok = await adapter.setup_device()
        self.assertTrue(ok)
        self.assertEqual(adapter.state, AdapterState.IDLE)

        # In setup_device: output OFF first, then (0.0, 0.0) — never 60.0 V!
        self.assertEqual(fake_api.calls[0], ("set_output", False))
        self.assertIn(("set_voltage_and_current", 0.0, 0.0), fake_api.calls)
        for call in fake_api.calls:
            if call[0] == "set_voltage_and_current":
                self.assertEqual(call[1], 0.0)

        values = RequestedValues(robot_id="Kevin", tag_id=0, voltage_v=16.0, current_a=5.0)
        await adapter.set_pilot_mode(values, source="wifi")
        self.assertEqual(adapter.state, AdapterState.PILOT)

        fake_api.calls.clear()
        await adapter.stop_and_release()
        self.assertEqual(adapter.state, AdapterState.IDLE)
        self.assertEqual(
            fake_api.calls,
            [
                ("set_output", False),
                ("set_voltage_and_current", 0.0, 0.0),
            ],
        )

    async def test_check_rover_connected_rejects_false_positives_and_confirms_real_contact(self) -> None:
        adapter, fake_api = make_test_adapter(
            pilot_settling_time_s=0.05,
            contact_confirm_delay_s=0.02,
        )
        await adapter.setup_device()

        # Not in PILOT -> False
        self.assertFalse(await adapter.check_rover_connected())

        values = RequestedValues(robot_id="Kevin", tag_id=0, voltage_v=16.0, current_a=5.0)
        await adapter.set_pilot_mode(values, source="wifi")

        # 1) Exact false-positive state from raspcode_2026-12-07_15-57-49.log (17.06 V / 0.002 A, CC)
        fake_api.voltage_measured = 17.06
        fake_api.current_measured = 0.002
        fake_api.regulation_mode = RegulationMode.CC
        t0 = time.monotonic()
        self.assertFalse(await adapter.check_rover_connected())
        # Also verifies turn-on settling guard waited at least ~pilot_settling_time_s
        self.assertGreaterEqual(time.monotonic() - t0, 0.04)

        # 2) Settled voltage (16.00 V) but open-circuit current (0.002 A) even if DPM reports CC -> False
        fake_api.voltage_measured = 16.00
        fake_api.current_measured = 0.002
        fake_api.regulation_mode = RegulationMode.CC
        self.assertFalse(await adapter.check_rover_connected())

        # 3) Single-sample current spike (0.095 A on sample 1, 0.002 A on sample 2) -> False
        fake_api.read_queue = [
            DPM86XXState(
                voltage_set=16.0,
                current_set=0.1,
                output_enabled=True,
                voltage_measured=15.3,
                current_measured=0.095,
                regulation_mode=RegulationMode.CC,
            ),
            DPM86XXState(
                voltage_set=16.0,
                current_set=0.1,
                output_enabled=True,
                voltage_measured=16.0,
                current_measured=0.002,
                regulation_mode=RegulationMode.CV,
            ),
        ]
        self.assertFalse(await adapter.check_rover_connected())

        # 4) Output disabled -> False
        fake_api.read_queue = [
            DPM86XXState(
                voltage_set=16.0,
                current_set=0.1,
                output_enabled=False,
                voltage_measured=15.3,
                current_measured=0.095,
                regulation_mode=RegulationMode.CC,
            ),
        ]
        self.assertFalse(await adapter.check_rover_connected())

        # 5) Sustained physical rover contact across confirmation samples -> True
        fake_api.voltage_measured = 15.25
        fake_api.current_measured = 0.098
        fake_api.regulation_mode = RegulationMode.CC
        self.assertTrue(await adapter.check_rover_connected())

    async def test_wifi_complete_does_not_switch_to_idle_before_wifi_undocked(self) -> None:
        """Error 1 regression: NFC undock timer must NOT force a WiFi COMPLETE session to IDLE."""
        adapter, fake_api = make_test_adapter()
        await adapter.setup_device()
        reader = FakeRfidReader(10)
        energy = FakeEnergyManager([adapter], [reader])

        wifi = WifiInterface(publish_status=False)
        nfc = NfcInterface(
            readers=[reader],  # type: ignore[list-item]
            poll_interval_s=0.02,
            docking_interval_s=0.06,
            undock_interval_s=0.06,
        )
        cfg = CommConfig(
            publish_status=False,
            nfc_poll_interval_s=0.02,
            nfc_docking_interval_s=0.06,
            nfc_undock_interval_s=0.06,
            complete_timeout_s=300.0,
        )
        comm = CommManager(energy=energy, config=cfg, interfaces=[wifi, nfc])  # type: ignore[arg-type]
        wifi._handler = comm
        await nfc.start(comm)
        try:
            # 1. WiFi CHARGE_REQUEST -> RESERVED (PILOT)
            r1 = await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=1, kind=proto.CHARGE_REQUEST, voltage=16.0, current=5.0),
            )
            self.assertEqual(r1.status, proto.OK)
            self.assertEqual(comm.adapter_states[10], SlotPhase.RESERVED)
            self.assertEqual(adapter.state, AdapterState.PILOT)

            # 2. Rover docks physically -> WiFi CONNECTED -> CHARGING
            fake_api.voltage_measured = 15.2
            fake_api.current_measured = 0.099
            fake_api.regulation_mode = RegulationMode.CC
            r2 = await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=2, kind=proto.CONNECTED, slot_id=10),
            )
            self.assertEqual(r2.status, proto.OK)
            self.assertEqual(comm.adapter_states[10], SlotPhase.CHARGING)

            # 3. Rover finishes charging -> WiFi COMPLETE -> PILOT / COMPLETE
            r3 = await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=3, kind=proto.COMPLETE, slot_id=10),
            )
            self.assertEqual(r3.status, proto.OK)
            self.assertEqual(comm.adapter_states[10], SlotPhase.COMPLETE)
            self.assertEqual(adapter.state, AdapterState.PILOT)

            # Wait > 3x nfc_undock_interval_s without calling WiFi UNDOCKED
            await asyncio.sleep(0.22)
            await comm.step()

            # Port MUST remain in COMPLETE / PILOT (not prematurely turned OFF to IDLE!)
            self.assertEqual(comm.adapter_states[10], SlotPhase.COMPLETE)
            self.assertEqual(adapter.state, AdapterState.PILOT)
            self.assertTrue(fake_api.output_enabled)

            # 4. Now rover calls WiFi UNDOCKED -> port OFF & IDLE
            r4 = await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=4, kind=proto.UNDOCKED, slot_id=10),
            )
            self.assertEqual(r4.status, proto.OK)
            self.assertEqual(comm.adapter_states[10], SlotPhase.UNDOCKED)
            self.assertEqual(adapter.state, AdapterState.IDLE)
            self.assertFalse(fake_api.output_enabled)
        finally:
            await nfc.stop()

    async def test_second_wifi_request_after_fast_undock_does_not_auto_charge(self) -> None:
        """Error 2 regression: Run 1 fast undock + Run 2 CHARGE_REQUEST must stay in PILOT until verified."""
        adapter, fake_api = make_test_adapter()
        await adapter.setup_device()
        reader = FakeRfidReader(10)
        energy = FakeEnergyManager([adapter], [reader])

        wifi = WifiInterface(publish_status=False)
        nfc = NfcInterface(
            readers=[reader],  # type: ignore[list-item]
            poll_interval_s=0.02,
            docking_interval_s=0.08,
            undock_interval_s=0.10,
        )
        cfg = CommConfig(
            publish_status=False,
            nfc_poll_interval_s=0.02,
            nfc_docking_interval_s=0.08,
            nfc_undock_interval_s=0.10,
        )
        comm = CommManager(energy=energy, config=cfg, interfaces=[wifi, nfc])  # type: ignore[arg-type]
        wifi._handler = comm
        await nfc.start(comm)
        try:
            # --- Run 1 ---
            await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=1, kind=proto.CHARGE_REQUEST, voltage=16.0, current=5.0),
            )
            fake_api.voltage_measured = 15.1
            fake_api.current_measured = 0.098
            fake_api.regulation_mode = RegulationMode.CC
            await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=2, kind=proto.CONNECTED, slot_id=10),
            )
            await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=3, kind=proto.COMPLETE, slot_id=10),
            )
            # Let NFC poll during COMPLETE, then undock via WiFi BEFORE nfc_undock_interval_s elapses
            await asyncio.sleep(0.05)
            await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=4, kind=proto.UNDOCKED, slot_id=10),
            )
            self.assertEqual(comm.adapter_states[10], SlotPhase.UNDOCKED)
            self.assertEqual(adapter.state, AdapterState.IDLE)

            # Wait past the original 0.10s window, then start Run 2 with NO rover connected
            # (simulating the exact 17.06 V / 0.002 A / CC state from the log!)
            await asyncio.sleep(0.08)
            fake_api.voltage_measured = 17.06
            fake_api.current_measured = 0.002
            fake_api.regulation_mode = RegulationMode.CC

            # --- Run 2 ---
            r_req2 = await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=5, kind=proto.CHARGE_REQUEST, voltage=16.0, current=5.0),
            )
            self.assertEqual(r_req2.status, proto.OK)
            self.assertEqual(comm.adapter_states[10], SlotPhase.RESERVED)
            self.assertEqual(adapter.state, AdapterState.PILOT)

            # Let NFC poll several docking intervals — it MUST NOT touch the WiFi reservation!
            await asyncio.sleep(0.20)
            self.assertEqual(comm.adapter_states[10], SlotPhase.RESERVED)
            self.assertEqual(adapter.state, AdapterState.PILOT)
            self.assertAlmostEqual(adapter.set_current_a, 0.1)
            self.assertNotIn("nfc", comm.by_slot[10].interfaces)

            # Premature WiFi CONNECTED before physical contact -> REJECTED ("Connection nicht vorhanden")
            r_bad_conn = await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=6, kind=proto.CONNECTED, slot_id=10),
            )
            self.assertEqual(r_bad_conn.status, proto.REJECTED)
            self.assertEqual(comm.adapter_states[10], SlotPhase.RESERVED)
            self.assertEqual(adapter.state, AdapterState.PILOT)

            # Physical contact established -> WiFi CONNECTED succeeds and starts full charging
            fake_api.voltage_measured = 15.3
            fake_api.current_measured = 0.097
            fake_api.regulation_mode = RegulationMode.CC
            r_good_conn = await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=7, kind=proto.CONNECTED, slot_id=10),
            )
            self.assertEqual(r_good_conn.status, proto.OK)
            self.assertEqual(comm.adapter_states[10], SlotPhase.CHARGING)
            self.assertEqual(adapter.state, AdapterState.REQUESTING)
        finally:
            await nfc.stop()

    async def test_pure_nfc_fallback_and_hybrid_nfc_emergency_stop(self) -> None:
        """Ensure pure-NFC sessions and physical NFC emergency-stop of WiFi sessions still auto-complete."""
        adapter, fake_api = make_test_adapter()
        await adapter.setup_device()
        reader = FakeRfidReader(10)
        energy = FakeEnergyManager([adapter], [reader])

        station_state = State.IDLE
        wifi = WifiInterface(publish_status=False)
        nfc = NfcInterface(
            readers=[reader],  # type: ignore[list-item]
            poll_interval_s=0.02,
            docking_interval_s=0.06,
            undock_interval_s=0.06,
        )
        cfg = CommConfig(
            publish_status=False,
            nfc_poll_interval_s=0.02,
            nfc_docking_interval_s=0.06,
            nfc_undock_interval_s=0.06,
        )
        comm = CommManager(
            energy=energy,  # type: ignore[arg-type]
            config=cfg,
            get_state=lambda: station_state,
            interfaces=[wifi, nfc],
        )
        wifi._handler = comm
        await nfc.start(comm)
        try:
            # --- Part A: Pure NFC start -> dock check -> charge -> tag tap stop -> auto undock ---
            tag = RequestedValues(robot_id="1", tag_id=1, voltage_v=16.0, current_a=4.0)
            reader.current_tag = tag
            await asyncio.sleep(0.05)
            reader.current_tag = None  # remove tag from field
            self.assertEqual(comm.adapter_states[10], SlotPhase.RESERVED)
            self.assertEqual(adapter.state, AdapterState.PILOT)

            # Simulate physical docking before docking_interval_s elapses
            fake_api.voltage_measured = 15.0
            fake_api.current_measured = 0.095
            fake_api.regulation_mode = RegulationMode.CC
            await asyncio.sleep(0.12)
            self.assertEqual(comm.adapter_states[10], SlotPhase.CHARGING)
            self.assertEqual(adapter.state, AdapterState.REQUESTING)

            # Tap tag again to stop charging -> COMPLETE -> auto-undock to IDLE after undock_interval_s
            reader.current_tag = tag
            await asyncio.sleep(0.05)
            reader.current_tag = None
            self.assertEqual(comm.adapter_states[10], SlotPhase.COMPLETE)
            self.assertEqual(adapter.state, AdapterState.PILOT)

            await asyncio.sleep(0.12)
            self.assertEqual(comm.adapter_states[10], SlotPhase.UNDOCKED)
            self.assertEqual(adapter.state, AdapterState.IDLE)

            # --- Part B: Hybrid Scenario 3 (WiFi CHARGING stopped by NFC tag tap, then WiFi UNDOCKED early) ---
            await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=10, kind=proto.CHARGE_REQUEST, voltage=16.0, current=5.0),
            )
            fake_api.voltage_measured = 15.2
            fake_api.current_measured = 0.096
            await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=11, kind=proto.CONNECTED, slot_id=10),
            )
            self.assertEqual(comm.adapter_states[10], SlotPhase.CHARGING)

            # Physical NFC tag tap stops WiFi charge -> COMPLETE + arms NFC undock timer
            reader.current_tag = tag
            await asyncio.sleep(0.05)
            reader.current_tag = None
            self.assertEqual(comm.adapter_states[10], SlotPhase.COMPLETE)
            self.assertIn(10, nfc._undock_waiting)

            # WiFi UNDOCKED arrives before NFC timeout -> must immediately clear NFC timer!
            await wifi.handle_request(
                "Kevin",
                proto.Request(request_id=12, kind=proto.UNDOCKED, slot_id=10),
            )
            self.assertEqual(comm.adapter_states[10], SlotPhase.UNDOCKED)
            self.assertNotIn(10, nfc._undock_waiting)
            self.assertNotIn(10, nfc._dock_waiting)
        finally:
            await nfc.stop()

    async def test_complete_timeout_failsafe_and_late_connected_guard(self) -> None:
        """Verify late CONNECTED in COMPLETE is rejected and complete_timeout_s safely releases abandoned ports."""
        adapter, fake_api = make_test_adapter()
        await adapter.setup_device()
        energy = FakeEnergyManager([adapter], [])

        wifi = WifiInterface(publish_status=False)
        cfg = CommConfig(publish_status=False, nfc_fallback=False, complete_timeout_s=0.08)
        comm = CommManager(energy=energy, config=cfg, interfaces=[wifi])  # type: ignore[arg-type]
        wifi._handler = comm

        await wifi.handle_request(
            "Kevin",
            proto.Request(request_id=1, kind=proto.CHARGE_REQUEST, voltage=16.0, current=5.0),
        )
        fake_api.voltage_measured = 15.2
        fake_api.current_measured = 0.095
        await wifi.handle_request(
            "Kevin",
            proto.Request(request_id=2, kind=proto.CONNECTED, slot_id=10),
        )
        await wifi.handle_request(
            "Kevin",
            proto.Request(request_id=3, kind=proto.COMPLETE, slot_id=10),
        )
        self.assertEqual(comm.adapter_states[10], SlotPhase.COMPLETE)
        self.assertEqual(adapter.state, AdapterState.PILOT)

        # Late/retried CONNECTED while already in COMPLETE must be rejected (never restart charging!)
        r_late = await wifi.handle_request(
            "Kevin",
            proto.Request(request_id=4, kind=proto.CONNECTED, slot_id=10),
        )
        self.assertEqual(r_late.status, proto.REJECTED)
        self.assertEqual(comm.adapter_states[10], SlotPhase.COMPLETE)
        self.assertEqual(adapter.state, AdapterState.PILOT)

        # After complete_timeout_s without UNDOCKED, CommManager.step() safely shuts port off
        await asyncio.sleep(0.10)
        await comm.step()
        self.assertEqual(comm.adapter_states[10], SlotPhase.UNDOCKED)
        self.assertEqual(adapter.state, AdapterState.IDLE)
        self.assertFalse(fake_api.output_enabled)

        # Even if rover wakes up later and sends UNDOCKED, WifiInterface answers OK idempotently
        r_undock = await wifi.handle_request(
            "Kevin",
            proto.Request(request_id=5, kind=proto.UNDOCKED, slot_id=10),
        )
        self.assertEqual(r_undock.status, proto.OK)

    async def test_pure_nfc_fault_throttles_then_auto_undocks(self) -> None:
        """Pure-NFC session throttled by station FAULT still arms NFC undock timer to turn port OFF."""
        adapter, fake_api = make_test_adapter()
        await adapter.setup_device()
        reader = FakeRfidReader(10)
        energy = FakeEnergyManager([adapter], [reader])

        station_state = State.IDLE
        nfc = NfcInterface(
            readers=[reader],  # type: ignore[list-item]
            poll_interval_s=0.02,
            docking_interval_s=0.05,
            undock_interval_s=0.06,
        )
        cfg = CommConfig(
            publish_status=False,
            nfc_poll_interval_s=0.02,
            nfc_docking_interval_s=0.05,
            nfc_undock_interval_s=0.06,
        )
        comm = CommManager(
            energy=energy,  # type: ignore[arg-type]
            config=cfg,
            get_state=lambda: station_state,
            interfaces=[nfc],
        )
        await nfc.start(comm)
        try:
            reader.current_tag = RequestedValues(robot_id="1", tag_id=1, voltage_v=16.0, current_a=4.0)
            await asyncio.sleep(0.04)
            reader.current_tag = None

            fake_api.voltage_measured = 15.1
            fake_api.current_measured = 0.095
            await asyncio.sleep(0.10)
            self.assertEqual(comm.adapter_states[10], SlotPhase.CHARGING)

            # Station enters FAULT -> CommManager.step() throttles to PILOT (COMPLETE) & arms NFC undock
            station_state = State.FAULT
            await comm.step()
            self.assertEqual(comm.adapter_states[10], SlotPhase.COMPLETE)
            self.assertEqual(adapter.state, AdapterState.PILOT)

            await asyncio.sleep(0.12)
            self.assertEqual(comm.adapter_states[10], SlotPhase.UNDOCKED)
            self.assertEqual(adapter.state, AdapterState.IDLE)
        finally:
            await nfc.stop()

    async def test_shutdown_stops_watchdog_before_gpio_cleanup(self) -> None:
        """Ensure StateMachine.shutdown stops the watchdog thread before GPIO.cleanup()."""
        from unittest.mock import patch
        from raspcode.core.state_machine import StateMachine

        events: List[str] = []
        sm = StateMachine(Path("/dev/null"))

        class DummyEnergy:
            async def shutdown(self, cleanup_gpio: bool = True) -> None:
                events.append(f"energy_shutdown(cleanup_gpio={cleanup_gpio})")

        class DummyGpio:
            def watchdog_heartbeat(self) -> None:
                events.append("heartbeat")

            def cleanup(self) -> None:
                events.append("stop_watchdog_then_gpio_cleanup")

        sm.energy_manager = DummyEnergy()  # type: ignore[assignment]
        sm.gpio_manager = DummyGpio()  # type: ignore[assignment]
        with patch("raspcode.control.gpio_manager.GPIO.cleanup", side_effect=lambda: events.append("gpio_cleanup")):
            await sm.shutdown()

        self.assertEqual(
            events,
            [
                "heartbeat",
                "energy_shutdown(cleanup_gpio=False)",
                "stop_watchdog_then_gpio_cleanup",
            ],
        )

    def test_system_yaml_comm_config_validates(self) -> None:
        cfg_path = Path(__file__).resolve().parents[1] / "config" / "system.yaml"
        with open(cfg_path, "r", encoding="utf-8") as fh:
            raw = yaml.safe_load(fh)
        comm_cfg = CommConfig.from_dict(raw["comm"])
        self.assertEqual(comm_cfg.complete_timeout_s, 300.0)
        self.assertEqual(comm_cfg.reservation_timeout_s, 300.0)


if __name__ == "__main__":
    unittest.main()
