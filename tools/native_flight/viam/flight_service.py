"""Run only the bundled native Isaac mission, using the simulation's installed runtime."""
import asyncio
import base64
import hashlib
import json
import os
import sys
import tempfile
from pathlib import Path

from viam.module.module import Module
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.services.generic import Generic

ROOT = Path(__file__).resolve().parent
ISAAC_PYTHON = Path("/opt/isaac-sim-venv/bin/python")
WORKER = ROOT / "tools/native_flight/isaac_backend.py"


class NativeFlight(Generic, EasyResource):
    MODEL = Model(ModelFamily("hackathons", "hydrodrone-native-flight"), "experiment")

    @classmethod
    def new(cls, config, dependencies):
        item = super().new(config, dependencies)
        item.reconfigure(config, dependencies)
        return item

    def reconfigure(self, config, dependencies):
        if not hasattr(self, "worker_task"):
            self.worker_task = None
            self.run_key = None
            self.run_folder = None
            self.failure = None

    async def _run(self, folder, smoke, dt_s):
        try:
            with (folder / "engine.log").open("wb") as log:
                process = await asyncio.create_subprocess_exec(
                    str(ISAAC_PYTHON), str(WORKER), "--profile", str(folder / "profile.json"),
                    "--out", str(folder / "result.json"), "--dt", str(dt_s),
                    *(["--smoke"] if smoke else []),
                    "--usd", str(folder / "flight.usda"), cwd=str(ROOT),
                    stdout=log, stderr=asyncio.subprocess.STDOUT)
                try:
                    await asyncio.wait_for(process.wait(), timeout=1800)
                except (asyncio.CancelledError, asyncio.TimeoutError):
                    if process.returncode is None:
                        process.terminate()
                        try:
                            await asyncio.wait_for(process.wait(), 10)
                        except asyncio.TimeoutError:
                            process.kill()
                            await process.wait()
                    raise
                if process.returncode or not (folder / "result.json").is_file():
                    self.failure = f"Engine exited {process.returncode} without a usable result"
        except asyncio.TimeoutError:
            self.failure = "Native flight exceeded the 30 minute wall-time cap"
        except Exception as exc:
            self.failure = str(exc)

    def status(self):
        status = "ready"
        if self.worker_task:
            status = "running" if not self.worker_task.done() else "failed" if self.failure else "complete"
        return {"status": status, "run_key": self.run_key or "", "error": self.failure or "",
                "isaac_python_available": ISAAC_PYTHON.is_file() and os.access(ISAAC_PYTHON, os.X_OK),
                "bundled_engine": WORKER.is_file()}

    async def do_command(self, command, *, timeout=None, **kwargs):
        action = command.get("command", "status")
        if action == "status":
            return self.status()
        if action == "run":
            if not self.status()["isaac_python_available"] or not WORKER.is_file():
                raise ValueError("The installed Isaac runtime or the bundled mission is unavailable")
            profile = command.get("profile")
            if profile is None:
                profile = json.loads((ROOT / "default-profile.json").read_text())
            if not isinstance(profile, dict) or len(profile) > 50:
                raise ValueError("Expected one full-tank profile")
            encoded = json.dumps(profile, sort_keys=True, allow_nan=False)
            if len(encoded) > 12000:
                raise ValueError("Profile exceeds the mission schema")
            smoke = command.get("smoke", False)
            if not isinstance(smoke, bool):
                raise ValueError("smoke must be a boolean")
            dt_s = command.get("dt_s", 1 / 30)
            if dt_s not in (1 / 60, 1 / 30, 0.05):
                raise ValueError("Supported physics rates are 60, 30 or 20 Hz")
            key = hashlib.sha256((str(smoke) + str(dt_s) + encoded).encode()).hexdigest()
            if self.worker_task and not self.worker_task.done():
                if key != self.run_key:
                    raise ValueError("Another flight is in progress")
                return self.status()
            if self.run_key == key and self.status()["status"] == "complete":
                return self.status()
            folder = Path(tempfile.mkdtemp(prefix="hydrodrone-native-",
                                          dir=os.environ.get("VIAM_MODULE_DATA") or None))
            (folder / "profile.json").write_text(encoded)
            self.run_key, self.run_folder, self.failure = key, folder, None
            self.worker_task = asyncio.create_task(self._run(folder, smoke, dt_s))
            return self.status()
        if action == "result" and self.status()["status"] == "complete":
            return {"result_json": (self.run_folder / "result.json").read_text()}
        if action == "stage" and self.status()["status"] == "complete":
            asset = self.run_folder / "flight.usda"
            offset = int(command.get("offset", 0))
            size = asset.stat().st_size
            if not 0 <= offset <= size:
                raise ValueError("Invalid stage offset")
            with asset.open("rb") as stream:
                stream.seek(offset)
                block = stream.read(45000)
            return {"stage_size": size, "offset": offset,
                    "data": base64.b64encode(block).decode()}
        if action == "diagnostics" and self.run_folder:
            path = self.run_folder / "engine.log"
            if path.exists():
                with path.open("rb") as log:
                    log.seek(max(0, path.stat().st_size - 4000))
                    return {"engine_output": log.read().decode(errors="replace")}
        raise ValueError("Unknown flight command or result unavailable")

    async def close(self):
        if self.worker_task and not self.worker_task.done():
            self.worker_task.cancel()
            await asyncio.gather(self.worker_task, return_exceptions=True)


if __name__ == "__main__":
    asyncio.run(Module.run_from_registry())
