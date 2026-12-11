"""Viam Sim Jam service. All recorded poses and RGB images come from its machine."""

import asyncio
import base64
from io import BytesIO
import math
from uuid import uuid4

from PIL import Image
from viam.components.camera import Camera
from viam.components.generic import Generic as World
from viam.media.video import CameraMimeType
from viam.resource.easy_resource import EasyResource
from viam.services.generic import Generic
from viam.utils import struct_to_dict

from src.energy import compare_equal_mass, week_checkpoints
from src.mission import CASES, HOME, reset_scene, run_mission


class MachineScene:
    def __init__(self, world, camera):
        self.world = world
        self.camera = camera

    async def _place(self, prop, position):
        await self.world.do_command({
            "command": "set_prop_pose", "prop": prop, "position": list(position),
            "orientation_wxyz": [1, 0, 0, 0],
        }, timeout=10)

    async def reset(self, hidden=False):
        await self.world.do_command({"command": "reset"}, timeout=20)
        target = (3.0, 1.8, 0.07) if hidden else (0.6, 0.19, 0.07)
        await self._place("marker", target)
        await self.move(HOME)
        measured = await self._read_pose("marker")
        if math.dist(measured[:2], target[:2]) > 0.05:
            raise RuntimeError("Gauge position did not reset to the requested location")

    async def move(self, position):
        await self._place("drone", position)
        # The plan uses scripted transfers between supported resting poses.
        # Wait for physics and rendering before the mission reads the actual pose.
        await asyncio.sleep(0.25)

    async def _read_pose(self, prop):
        reply = await self.world.do_command({"command": "get_prop_pose", "prop": prop}, timeout=10)
        point = tuple(float(x) for x in reply["pose"]["position"])
        if len(point) != 3 or not all(map(math.isfinite, point)):
            raise ValueError(f"Invalid measured pose for {prop}")
        return point

    async def pose(self):
        return await self._read_pose("drone")

    async def capture(self):
        # Discard the first cached render after a scene change, then request a new frame.
        _, previous = await self.camera.get_images(timeout=12)
        stamp = previous.captured_at if previous and previous.HasField("captured_at") else None
        for _ in range(8):
            await asyncio.sleep(0.15)
            images, metadata = await self.camera.get_images(timeout=12)
            if stamp is not None and metadata and metadata.HasField("captured_at") and metadata.captured_at == stamp:
                continue
            for image in images:
                if image.mime_type == CameraMimeType.JPEG:
                    return image.data
                if image.mime_type == CameraMimeType.PNG:
                    with Image.open(BytesIO(image.data)) as original:
                        jpeg = BytesIO()
                        original.convert("RGB").save(jpeg, format="JPEG", quality=95)
                        return jpeg.getvalue()
            raise RuntimeError("scene-cam returned no JPEG or PNG color image")
        raise RuntimeError("scene-cam returned the same capture timestamp after the scene changed")


class SimJamTest(Generic, EasyResource):
    MODEL = "hackathons:field-drone-mujoco:simjam-test"

    @classmethod
    def validate_config(cls, config):
        attrs = struct_to_dict(config.attributes)
        if attrs.get("backend") not in ("mujoco", "isaac"):
            raise ValueError("backend must identify the configured world: mujoco or isaac")
        if attrs.get("lighting", "default") not in ("default", "shadow"):
            raise ValueError("lighting must be default or shadow")
        return [attrs.get("world", "sim-world"), attrs.get("camera", "scene-cam")], []

    @classmethod
    def new(cls, config, dependencies):
        resource = super().new(config, dependencies)
        resource.lock = asyncio.Lock()
        resource.reconfigure(config, dependencies)
        return resource

    def reconfigure(self, config, dependencies):
        names, _ = self.validate_config(config)
        attrs = struct_to_dict(config.attributes)
        self.scene = MachineScene(
            dependencies[World.get_resource_name(names[0])],
            dependencies[Camera.get_resource_name(names[1])],
        )
        self.backend = attrs["backend"]
        self.lighting = attrs.get("lighting", "default")
        self.selected = "go"
        self.ready = False
        self.frames = {}
        self.last_result = None

    async def do_command(self, command, *, timeout=None, **kwargs):
        async with self.lock:
            action = command.get("command")
            if action == "week":
                return {"backend": self.backend, "lighting": self.lighting,
                        "sunless_checkpoints": week_checkpoints(),
                        "equal_mass_comparison": compare_equal_mass()}
            if action == "status":
                return self.last_result or {"passed": None, "summary": "No run since reset.", "metrics": {}}
            if action == "evidence":
                phase = command.get("phase", "site")
                if not self.last_result or command.get("run_id") != self.last_result["run_id"]:
                    raise ValueError("Evidence requires the matching most recent run_id")
                if phase not in self.frames:
                    raise ValueError("No recorded image for that phase")
                return {"run_id": self.last_result["run_id"], "phase": phase, "mime_type": "image/jpeg",
                        "data": base64.b64encode(self.frames[phase]).decode("ascii")}
            if action not in ("reset", "run"):
                raise ValueError("Use reset, run, status, evidence or week")
            case = command.get("case", "go" if action == "reset" else self.selected)
            if case not in CASES:
                raise ValueError(f"Unknown case. Choose one of {', '.join(CASES)}")
            must_reset = action == "reset" or case != self.selected or not self.ready
            self.ready = False
            self.last_result = None
            self.frames = {}
            if must_reset:
                reset_metrics = await reset_scene(self.scene, case)
            self.selected = case
            if action == "reset":
                self.ready = True
                return {"reset": True, "metrics": reset_metrics}
            run_id = uuid4().hex
            try:
                result = await run_mission(self.scene, case, on_frame=self.frames.__setitem__)
            except Exception as exc:
                result = {"passed": False, "summary": f"Scene I/O failed ({type(exc).__name__}): {exc}",
                          "metrics": {}, "case": case, "infrastructure_error": True}
            result.update(run_id=run_id, backend=self.backend, lighting=self.lighting)
            self.last_result = result
            return result
