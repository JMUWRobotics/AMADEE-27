import asyncio
import logging
from logging.handlers import RotatingFileHandler
import os
import signal
import sys
from pathlib import Path

from raspcode.core.state_machine import StateMachine

logger = logging.getLogger(__name__)


def setup_logging(
    log_dir: Path = Path("log"),
    console_level: int = logging.INFO,
    file_level: int = logging.DEBUG,
) -> None:
    """Configure centralized logging for console and a rotating file.

    * Console defaults to ``INFO`` (or ``RASPCODE_LOG_LEVEL`` env override) so
      operators see clean state & session transitions without 0.5 s tick noise.
    * Rotating file ``log/raspcode.log`` captures full ``DEBUG`` detail (up to ~30 MB).
    """
    env_level = os.environ.get("RASPCODE_LOG_LEVEL", "").strip().upper()
    if env_level and hasattr(logging, env_level):
        console_level = getattr(logging, env_level)

    log_dir.mkdir(parents=True, exist_ok=True)
    log_file = log_dir / "raspcode.log"

    root_logger = logging.getLogger()
    root_logger.setLevel(min(console_level, file_level))

    if root_logger.hasHandlers():
        root_logger.handlers.clear()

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


async def main() -> None:
    """Application entry point."""
    project_root = Path(__file__).resolve().parents[2]
    setup_logging(log_dir=project_root / "log")

    config_path = project_root / "config" / "system.yaml"
    logger.info("Initializing RaspCode application (config=%s)", config_path)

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
