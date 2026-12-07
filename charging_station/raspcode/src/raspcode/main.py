import asyncio
from datetime import datetime
import logging
from logging.handlers import RotatingFileHandler
import os
import signal
import sys
from pathlib import Path

from raspcode.core.state_machine import StateMachine

logger = logging.getLogger(__name__)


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
) -> Path:
    """Configure centralized logging for console and a per-run rotating log file.

    * Console defaults to ``INFO`` (or ``RASPCODE_LOG_LEVEL`` env override) so
      operators see clean state & session transitions without 0.5 s tick noise.
    * Each restart writes to a new timestamped file
      ``log/raspcode_YYYY-MM-DD_HH-MM-SS.log`` capturing full ``DEBUG`` detail
      (rotating at 5 MB, keeping up to ``max_run_logs`` runs).
    """
    env_level = os.environ.get("RASPCODE_LOG_LEVEL", "").strip().upper()
    if env_level and hasattr(logging, env_level):
        console_level = getattr(logging, env_level)

    log_dir.mkdir(parents=True, exist_ok=True)
    log_file = _next_log_file(log_dir)
    _prune_old_logs(log_dir, max_runs=max_run_logs)

    root_logger = logging.getLogger()
    root_logger.setLevel(min(console_level, file_level))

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
