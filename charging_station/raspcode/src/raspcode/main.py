import asyncio
from collections import deque
from datetime import datetime
import io
import logging
from logging.handlers import RotatingFileHandler
import os
import signal
import sys
import time
from pathlib import Path

from raspcode.core.state_machine import StateMachine

logger = logging.getLogger(__name__)

_ANSI_RESET = "\033[0m"
_ANSI_DIM = "\033[90m"
_ANSI_CYAN = "\033[36m"
_ANSI_BOLD_CYAN = "\033[1;36m"
_LEVEL_STYLE: dict[int, tuple[str, str, str]] = {
    logging.DEBUG: ("D", _ANSI_DIM, _ANSI_DIM),
    logging.INFO: ("I", "\033[32m", ""),
    logging.WARNING: ("W", "\033[33m", "\033[33m"),
    logging.ERROR: ("E", "\033[31m", "\033[31m"),
    logging.CRITICAL: ("C", "\033[1;31m", "\033[1;31m"),
}


class _CompactDisplayFormatter(logging.Formatter):
    """Compact ANSI-colored formatter tailored for the 3.5" TFT console (tty1)."""

    def format(self, record: logging.LogRecord) -> str:
        ts = self.formatTime(record, "%H:%M:%S")
        tag, tag_color, msg_color = _LEVEL_STYLE.get(
            record.levelno, (record.levelname[:1], "", "")
        )
        short_name = "main" if record.name == "__main__" else record.name.rsplit(".", 1)[-1]
        message = record.getMessage()

        line = (
            f"{ts} "
            f"{tag_color}[{tag}]{_ANSI_RESET} "
            f"{_ANSI_CYAN}{short_name}{_ANSI_RESET}: "
            f"{msg_color}{message}{_ANSI_RESET if msg_color else ''}"
        )
        if record.exc_info:
            exc_text = self.formatException(record.exc_info)
            line = f"{line}\n{msg_color}{exc_text}{_ANSI_RESET}"
        return line


class _TtyDisplayHandler(logging.StreamHandler):
    """Logging handler that writes compact colored logs to a framebuffer TTY (e.g. /dev/tty1).

    If the TTY is not writable yet at boot (e.g. before udev/autologin sets permissions),
    recent formatted lines are buffered and replayed once the device becomes writable.
    """

    def __init__(
        self,
        tty_path: str,
        clear_on_start: bool = True,
        retry_interval_s: float = 2.0,
        buffer_lines: int = 30,
    ) -> None:
        super().__init__()
        self.stream = None
        self._tty_path = tty_path
        self._clear_on_start = clear_on_start
        self._retry_interval_s = retry_interval_s
        self._last_open_attempt = 0.0
        self._buffer: deque[str] = deque(maxlen=buffer_lines)
        self._owns_stream = False
        self.last_error: OSError | None = None
        self._try_open(force=True)

    def _try_open(self, force: bool = False) -> bool:
        now = time.monotonic()
        if not force and (now - self._last_open_attempt) < self._retry_interval_s:
            return False
        self._last_open_attempt = now
        try:
            stream = open(self._tty_path, "w", encoding="utf-8", errors="replace", buffering=1)
        except OSError as exc:
            self.last_error = exc
            return False

        self.stream = stream
        self._owns_stream = True
        self.last_error = None
        try:
            if self._clear_on_start:
                # Disable console blanking, hide cursor, clear screen, move cursor home
                stream.write("\033[9;0]\033[?25l\033[2J\033[H")
                stream.write(f"{_ANSI_BOLD_CYAN}=== AMADEE-27 Charging Station ==={_ANSI_RESET}\n")
            while self._buffer:
                stream.write(self._buffer.popleft() + self.terminator)
            stream.flush()
        except OSError as exc:
            self.last_error = exc
            self._close_stream()
            return False
        return True

    def _close_stream(self, restore_cursor: bool = False) -> None:
        stream = self.stream
        if stream is not None and self._owns_stream:
            if restore_cursor:
                try:
                    stream.write("\033[?25h")
                    stream.flush()
                except OSError:
                    pass
            try:
                stream.close()
            except OSError:
                pass
        self.stream = None
        self._owns_stream = False

    def emit(self, record: logging.LogRecord) -> None:
        try:
            msg = self.format(record)
            if self.stream is None and not self._try_open():
                self._buffer.append(msg)
                return
            try:
                assert self.stream is not None
                self.stream.write(msg + self.terminator)
                self.flush()
            except OSError as exc:
                self.last_error = exc
                self._close_stream()
                self._buffer.append(msg)
        except Exception:
            # Never allow display TTY errors to disrupt station operation
            pass

    def close(self) -> None:
        self.acquire()
        try:
            self._close_stream(restore_cursor=True)
        finally:
            self.release()
        super().close()


def _is_same_as_stdout(path: str) -> bool:
    """Return True if ``path`` refers to the same open file/device as ``sys.stdout``."""
    try:
        return os.path.samefile(sys.stdout.fileno(), path)
    except (OSError, ValueError, io.UnsupportedOperation):
        return False


def _next_log_file(log_dir: Path, prefix: str = "raspcode") -> Path:
    """Return a fresh, timestamped log file path for this application run."""
    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    candidate = log_dir / f"{prefix}_{timestamp}.log"
    counter = 1
    while candidate.exists():
        candidate = log_dir / f"{prefix}_{timestamp}_{counter}.log"
        counter += 1
    return candidate


def _prune_old_logs(log_dir: Path, max_runs: int, prefix: str = "raspcode") -> None:
    """Keep at most ``max_runs - 1`` previous run logs so restarts cannot fill the disk."""
    if max_runs <= 0:
        return
    run_logs = sorted(
        log_dir.glob(f"{prefix}_*.log"),
        key=lambda p: (p.stat().st_mtime_ns, p.name),
    )
    excess = len(run_logs) - max(max_runs - 1, 0)
    for old_log in run_logs[: max(excess, 0)]:
        for path in [old_log, *log_dir.glob(f"{old_log.name}.*")]:
            try:
                path.unlink()
            except OSError:
                pass


def setup_logging(
    log_dir: Path = Path("log"),
    console_level: int = logging.INFO,
    file_level: int = logging.DEBUG,
    max_run_logs: int = 20,
    display_tty: str | None = "/dev/tty1",
    display_level: int | None = None,
) -> Path:
    """Configure centralized logging for console, TFT display TTY, and a per-run rotating log file.

    * Console defaults to ``INFO`` (or ``RASPCODE_LOG_LEVEL`` env override) so
      operators see clean state & session transitions without 0.5 s tick noise.
    * TFT display defaults to ``/dev/tty1`` at ``INFO`` (override via
      ``RASPCODE_DISPLAY_TTY`` / ``RASPCODE_DISPLAY_LOG_LEVEL``; set
      ``RASPCODE_DISPLAY_TTY=off`` to disable).
    * Each restart writes to a new timestamped file
      ``log/raspcode_YYYY-MM-DD_HH-MM-SS.log`` capturing full ``DEBUG`` detail
      (rotating at 5 MB, keeping up to ``max_run_logs`` runs).
    """
    env_level = os.environ.get("RASPCODE_LOG_LEVEL", "").strip().upper()
    if env_level and hasattr(logging, env_level):
        console_level = getattr(logging, env_level)

    if "RASPCODE_DISPLAY_TTY" in os.environ:
        env_tty = os.environ["RASPCODE_DISPLAY_TTY"].strip()
        if env_tty.lower() in {"", "0", "false", "no", "none", "off"}:
            display_tty = None
        else:
            display_tty = env_tty

    effective_display_level = console_level if display_level is None else display_level
    env_display_level = os.environ.get("RASPCODE_DISPLAY_LOG_LEVEL", "").strip().upper()
    if env_display_level and hasattr(logging, env_display_level):
        effective_display_level = getattr(logging, env_display_level)

    log_dir.mkdir(parents=True, exist_ok=True)
    log_file = _next_log_file(log_dir)
    _prune_old_logs(log_dir, max_runs=max_run_logs)

    root_logger = logging.getLogger()
    root_logger.setLevel(min(console_level, file_level, effective_display_level))

    if root_logger.hasHandlers():
        for handler in list(root_logger.handlers):
            root_logger.removeHandler(handler)
            handler.close()

    formatter = logging.Formatter(
        "%(asctime)s.%(msecs)03d [%(levelname)-8s] %(name)s: %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
    )

    console_handler = logging.StreamHandler(sys.stdout)
    console_handler.setLevel(console_level)
    console_handler.setFormatter(formatter)
    root_logger.addHandler(console_handler)

    file_handler = RotatingFileHandler(
        log_file,
        maxBytes=5 * 1024 * 1024,
        backupCount=5,
        encoding="utf-8",
    )
    file_handler.setLevel(file_level)
    file_handler.setFormatter(formatter)
    root_logger.addHandler(file_handler)

    if display_tty and not _is_same_as_stdout(display_tty):
        display_handler = _TtyDisplayHandler(display_tty)
        display_handler.setLevel(effective_display_level)
        display_handler.setFormatter(_CompactDisplayFormatter())
        if display_handler.stream is None and display_handler.last_error is not None:
            if isinstance(display_handler.last_error, PermissionError):
                logger.warning(
                    "Display TTY %s not writable yet (%s); will retry automatically.",
                    display_tty,
                    display_handler.last_error,
                )
            else:
                logger.debug(
                    "Display TTY logging unavailable (%s): %s",
                    display_tty,
                    display_handler.last_error,
                )
        root_logger.addHandler(display_handler)

    # Reduce verbosity of chatty third-party libraries
    logging.getLogger("yaml").setLevel(logging.WARNING)
    logging.getLogger("asyncio").setLevel(logging.INFO)
    return log_file


async def main() -> None:
    """Application entry point."""
    project_root = Path(__file__).resolve().parents[2]
    log_file = setup_logging(log_dir=project_root / "log")

    config_path = project_root / "config" / "system.yaml"
    logger.info("Initializing RaspCode application (config=%s, log=%s)", config_path, log_file)

    sm = StateMachine(config_file=config_path)

    loop = asyncio.get_running_loop()
    task = asyncio.current_task()

    for sig in (signal.SIGTERM, signal.SIGINT):
        try:
            loop.add_signal_handler(
                sig,
                lambda s=sig: (
                    logger.info("Received signal %s; requesting graceful shutdown...", s.name),
                    task.cancel() if task else None,
                ),
            )
        except (NotImplementedError, RuntimeError):
            pass

    try:
        await sm.run()
    except asyncio.CancelledError:
        logger.info("Application execution cancelled cleanly.")
    except Exception:
        logger.critical("Unhandled critical exception in main loop", exc_info=True)
        raise


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        logger.info("Program terminated manually via KeyboardInterrupt.")
