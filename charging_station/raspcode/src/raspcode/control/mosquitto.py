import asyncio
import contextlib
from asyncio.subprocess import Process

from raspcode.control.comm_manager import CommConfig
from raspcode.control.test import ChargingStationTestApp


async def start_mosquitto_process(port: int = 1884) -> Process:
    proc = await asyncio.create_subprocess_exec(
        "mosquitto",
        "-p",
        str(port),
        "-v",
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.STDOUT,
    )
    # Kurz warten, bis der Port offen ist (für Tests meist ausreichend)
    await asyncio.sleep(0.3)
    if proc.returncode is not None:
        out = await proc.stdout.read() if proc.stdout else b""
        raise RuntimeError(f"Mosquitto exited early ({proc.returncode}): {out.decode()}")
    return proc


async def stop_mosquitto_process(proc: Process) -> None:
    if proc.returncode is None:
        proc.terminate()
        with contextlib.suppress(asyncio.TimeoutError):
            await asyncio.wait_for(proc.wait(), timeout=3.0)
        if proc.returncode is None:
            proc.kill()
            await proc.wait()


async def _run_with_embedded_broker() -> None:
    broker_port = 1884
    broker = await start_mosquitto_process(port=broker_port)
    try:
        cfg = CommConfig(host="127.0.0.1", port=broker_port, handler_timeout_s=2.0)
        app = ChargingStationTestApp(cfg)
        await app.start()
        try:
            # Hier echte MQTT-Tests gegen 127.0.0.1:1884 ausführen
            await asyncio.sleep(0.5)
        finally:
            await app.stop()
    finally:
        await stop_mosquitto_process(broker)


if __name__ == "__main__":
    asyncio.run(_run_with_embedded_broker())