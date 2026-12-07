#!/usr/bin/env python3
"""Externen Hardware-Watchdog füttern - Pins und Ablauf wie in GPIOManager.

- RPi.GPIO, BCM-Nummerierung
- WATCHDOG_ENABLE_PIN: einmal kurz HIGH -> Watchdog aktivieren
- WATCHDOG_PING_PIN:   regelmäßiger Impuls -> Watchdog füttern
Bleibt der Impuls aus, löst der Watchdog nach seinem Timeout (~110 ms) den Reset aus.

Für die Integration in die StateMachine stellt ``HardwareWatchdog`` einen
dedizierten Feeder-Thread bereit, der den Hardware-Pin zuverlässig alle
``PING_INTERVAL`` Sekunden (Default 40 ms) pulst, solange der Hauptloop
regelmäßig ``heartbeat()`` aufruft. Bleibt der Heartbeat länger als
``heartbeat_timeout_s`` aus, stellt der Thread das Pulsen ein, sodass der
externe Hardware-Watchdog das System zurücksetzt.
"""
from __future__ import annotations

import logging
import signal
import threading
import time
from typing import Optional

import RPi.GPIO as GPIO

logger = logging.getLogger(__name__)

WATCHDOG_ENABLE_PIN = 18          # Default wie in GPIOManager ("watchdog_enable_pin")
WATCHDOG_PING_PIN = 27            # Default wie in GPIOManager ("watchdog_ping")
PING_INTERVAL = 0.04              # s zwischen den Impulsen (deutlich unter ~110 ms HW-Timeout)
PULSE_WIDTH = 0.01                # s, Impulsbreite für WATCHDOG_PING_PIN
ENABLE_PULSE_WIDTH = 0.01         # s, Impulsbreite für WATCHDOG_ENABLE_PIN
DEFAULT_HEARTBEAT_TIMEOUT_S = 15.0  # s, max. Alter des StateMachine-Heartbeats


class HardwareWatchdog:
    """Two-stage supervised feeder for an external fast-timeout hardware watchdog.

    A dedicated daemon thread drives ``ping_pin`` every ``ping_interval_s`` so
    short hardware timeouts (~110 ms) are never missed by slower asyncio ticks,
    while gating those pulses on periodic ``heartbeat()`` calls from the
    application's main loop.
    """

    def __init__(
        self,
        enable_pin: int = WATCHDOG_ENABLE_PIN,
        ping_pin: int = WATCHDOG_PING_PIN,
        ping_interval_s: float = PING_INTERVAL,
        pulse_width_s: float = PULSE_WIDTH,
        enable_pulse_width_s: float = ENABLE_PULSE_WIDTH,
        heartbeat_timeout_s: float = DEFAULT_HEARTBEAT_TIMEOUT_S,
        setup_pins: bool = False,
    ) -> None:
        if pulse_width_s <= 0:
            raise ValueError("pulse_width_s must be > 0")
        if enable_pulse_width_s <= 0:
            raise ValueError("enable_pulse_width_s must be > 0")
        if ping_interval_s <= pulse_width_s:
            raise ValueError("ping_interval_s must be greater than pulse_width_s")
        if heartbeat_timeout_s <= 0:
            raise ValueError("heartbeat_timeout_s must be > 0")

        self.enable_pin = int(enable_pin)
        self.ping_pin = int(ping_pin)
        self.ping_interval_s = float(ping_interval_s)
        self.pulse_width_s = float(pulse_width_s)
        self.enable_pulse_width_s = float(enable_pulse_width_s)
        self.heartbeat_timeout_s = float(heartbeat_timeout_s)
        self._setup_pins = bool(setup_pins)

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._armed_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._last_heartbeat: float = 0.0
        self._start_error: Optional[BaseException] = None
        self._timed_out: bool = False

    @property
    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    @property
    def timed_out(self) -> bool:
        return self._timed_out

    def _configure_pins(self) -> None:
        if GPIO.getmode() is None:
            GPIO.setmode(GPIO.BCM)
        elif GPIO.getmode() != GPIO.BCM:
            raise RuntimeError("GPIO already configured with a numbering other than BCM")
        GPIO.setup(self.enable_pin, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(self.ping_pin, GPIO.OUT, initial=GPIO.LOW)

    def start(self) -> None:
        """Arm the external hardware watchdog and start the supervised ping thread."""
        with self._lock:
            if self.is_running:
                logger.debug("HardwareWatchdog already running; ignoring duplicate start()")
                return

            if self._setup_pins:
                self._configure_pins()

            self._stop_event.clear()
            self._armed_event.clear()
            self._start_error = None
            self._timed_out = False
            self._last_heartbeat = time.monotonic()

            self._thread = threading.Thread(
                target=self._run,
                name="hardware-watchdog",
                daemon=True,
            )
            self._thread.start()

        wait_timeout = max(2.0, self.enable_pulse_width_s + self.pulse_width_s + 1.0)
        if not self._armed_event.wait(timeout=wait_timeout):
            self.stop()
            raise RuntimeError("HardwareWatchdog thread failed to arm within timeout")
        if self._start_error is not None:
            self.stop()
            raise self._start_error

        logger.info(
            "HardwareWatchdog started (enable_pin=%d, ping_pin=%d, ping_interval=%.3fs, "
            "pulse_width=%.3fs, heartbeat_timeout=%.1fs)",
            self.enable_pin,
            self.ping_pin,
            self.ping_interval_s,
            self.pulse_width_s,
            self.heartbeat_timeout_s,
        )

    def heartbeat(self) -> None:
        """Refresh the software liveness timestamp from the supervised main loop."""
        self._last_heartbeat = time.monotonic()

    def stop(self, timeout: float = 1.0) -> None:
        """Stop the hardware ping thread."""
        with self._lock:
            thread = self._thread
            if thread is None:
                return
            self._stop_event.set()

        if thread is not threading.current_thread():
            thread.join(timeout=timeout)
        with self._lock:
            if self._thread is thread and not thread.is_alive():
                self._thread = None
        logger.info("HardwareWatchdog stopped.")

    def _emit_ping(self) -> bool:
        """Emit one HIGH->LOW pulse on ``ping_pin``. Returns False if interrupted by stop."""
        GPIO.output(self.ping_pin, GPIO.HIGH)
        stopped = self._stop_event.wait(timeout=self.pulse_width_s)
        GPIO.output(self.ping_pin, GPIO.LOW)
        return not stopped

    def _run(self) -> None:
        try:
            # Arm external hardware watchdog via enable pulse, then immediately start pinging
            # so there is no startup gap before the first ping.
            GPIO.output(self.enable_pin, GPIO.HIGH)
            time.sleep(self.enable_pulse_width_s)
            GPIO.output(self.enable_pin, GPIO.LOW)

            pulse_start = time.monotonic()
            if not self._emit_ping():
                self._armed_event.set()
                return
            next_ping = pulse_start + self.ping_interval_s
            self._armed_event.set()
        except BaseException as exc:
            self._start_error = exc
            self._armed_event.set()
            return

        try:
            while not self._stop_event.is_set():
                wait_s = next_ping - time.monotonic()
                if wait_s > 0 and self._stop_event.wait(timeout=wait_s):
                    break

                age = time.monotonic() - self._last_heartbeat
                if age > self.heartbeat_timeout_s:
                    self._timed_out = True
                    logger.critical(
                        "HardwareWatchdog heartbeat expired (%.2fs > %.2fs); "
                        "stopping GPIO %d pings so external watchdog can reset the system!",
                        age,
                        self.heartbeat_timeout_s,
                        self.ping_pin,
                    )
                    break

                pulse_start = time.monotonic()
                if not self._emit_ping():
                    break
                next_ping = pulse_start + self.ping_interval_s
        except Exception:
            logger.critical("HardwareWatchdog feeder thread crashed", exc_info=True)
        finally:
            try:
                GPIO.output(self.ping_pin, GPIO.LOW)
                GPIO.output(self.enable_pin, GPIO.LOW)
            except Exception:
                pass


# ---------------------------------------------------------------------------
# Standalone helper functions & CLI entrypoint (for manual hardware testing)
# ---------------------------------------------------------------------------

def setup_gpio() -> None:
    if GPIO.getmode() is None:
        GPIO.setmode(GPIO.BCM)
    elif GPIO.getmode() != GPIO.BCM:
        raise RuntimeError("GPIO already configured with a numbering other than BCM")
    GPIO.setup(WATCHDOG_ENABLE_PIN, GPIO.OUT, initial=GPIO.LOW)
    GPIO.setup(WATCHDOG_PING_PIN, GPIO.OUT, initial=GPIO.LOW)


def enable_watchdog() -> None:
    """Watchdog aktivieren: Enable-Pin kurz auf HIGH."""
    GPIO.output(WATCHDOG_ENABLE_PIN, GPIO.HIGH)
    time.sleep(ENABLE_PULSE_WIDTH)
    GPIO.output(WATCHDOG_ENABLE_PIN, GPIO.LOW)


def ping_watchdog() -> None:
    """Einen Impuls (steigende + fallende Flanke) an den Watchdog senden."""
    GPIO.output(WATCHDOG_PING_PIN, GPIO.HIGH)
    time.sleep(PULSE_WIDTH)
    GPIO.output(WATCHDOG_PING_PIN, GPIO.LOW)


def system_ok() -> bool:
    """Eigene Gesundheitsprüfung für Standalone-Tests."""
    return True


def run() -> None:
    stop_event = threading.Event()

    def _handle_signal(signum, _frame) -> None:
        logger.info("Signal %s empfangen; beende Watchdog-Test...", signum)
        stop_event.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(sig, _handle_signal)
        except ValueError:
            pass

    watchdog = HardwareWatchdog(setup_pins=True)
    watchdog.start()
    try:
        while not stop_event.wait(timeout=0.5):
            if system_ok():
                watchdog.heartbeat()
    finally:
        watchdog.stop()
        GPIO.cleanup([watchdog.enable_pin, watchdog.ping_pin])


def main() -> None:
    logging.basicConfig(level=logging.INFO)
    run()


if __name__ == "__main__":
    main()
