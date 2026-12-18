"""Unit tests for VedirectManager symlink resolution and worker startup."""

from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

from vedirect_m8.serconnect import SerialConnection

from raspcode.control.vedirect_manager import VedirectManager


class VedirectManagerTest(unittest.TestCase):
    def test_resolve_serial_conf_resolves_udev_symlink(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            target = Path(tmpdir) / "ttyUSB0"
            target.touch()
            symlink = Path(tmpdir) / "ve_direct"
            symlink.symlink_to(target)

            manager = VedirectManager(
                tty_port=str(symlink),
                timeout=60,
                serial_test={"PID_test": {"typeTest": "value", "key": "PID", "value": "0xA058"}},
            )
            conf = manager._resolve_serial_conf()

            self.assertEqual(conf, {"serial_port": os.path.realpath(str(target)), "timeout": 60})

    def test_resolve_serial_conf_returns_none_when_missing(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            missing = Path(tmpdir) / "ve_direct"
            manager = VedirectManager(
                tty_port=str(missing),
                timeout=60,
                serial_test={"PID_test": {"typeTest": "value", "key": "PID", "value": "0xA058"}},
            )
            self.assertIsNone(manager._resolve_serial_conf())

    def test_run_worker_passes_resolved_dev_port_to_controller(self) -> None:
        manager = VedirectManager(
            tty_port="/dev/ve_direct",
            timeout=60,
            serial_test={"PID_test": {"typeTest": "value", "key": "PID", "value": "0xA058"}},
            reconnect_delay_s=0.01,
        )

        mock_controller = MagicMock()

        def stop_after_read(_cb: object) -> None:
            manager.stop()

        mock_controller.read_data_callback.side_effect = stop_after_read

        with (
            patch("raspcode.control.vedirect_manager.os.path.realpath", return_value="/dev/ttyUSB0"),
            patch("raspcode.control.vedirect_manager.os.path.exists", return_value=True),
            patch("raspcode.control.vedirect_manager.VedirectController", return_value=mock_controller) as cls_mock,
        ):
            manager._run_worker()

        cls_mock.assert_called_once_with(
            serial_conf={"serial_port": "/dev/ttyUSB0", "timeout": 60},
            serial_test={"PID_test": {"typeTest": "value", "key": "PID", "value": "0xA058"}},
        )
        self.assertTrue(SerialConnection.is_serial_port("/dev/ttyUSB0"))
        self.assertFalse(SerialConnection.is_serial_port("/dev/ve_direct"))

    def test_run_worker_waits_when_port_missing(self) -> None:
        manager = VedirectManager(
            tty_port="/dev/ve_direct",
            timeout=60,
            serial_test={"PID_test": {"typeTest": "value", "key": "PID", "value": "0xA058"}},
            reconnect_delay_s=0.01,
        )

        calls = 0

        def fake_wait(_timeout: float) -> bool:
            nonlocal calls
            calls += 1
            manager.stop()
            return True

        with (
            patch("raspcode.control.vedirect_manager.os.path.realpath", return_value="/dev/ve_direct"),
            patch("raspcode.control.vedirect_manager.os.path.exists", return_value=False),
            patch("raspcode.control.vedirect_manager.VedirectController") as cls_mock,
            patch.object(manager._stop, "wait", side_effect=fake_wait),
        ):
            manager._run_worker()

        self.assertEqual(calls, 1)
        cls_mock.assert_not_called()


if __name__ == "__main__":
    unittest.main()
